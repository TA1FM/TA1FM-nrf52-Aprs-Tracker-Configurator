/*
  TA1FM nrf52 Tracker - V1.3.2 BETA5.1 (automatic SX1262/SX1268 + OLED detection) + battery factor add
*/

// Central firmware identity. Change these two lines for future versions.
#define FW_VERSION "1.3.2"
#define FW_CHANNEL "BETA5.1"
#define FW_NAME "TA1FM nrf52 Tracker"
#define FW_VERSION_FULL "V" FW_VERSION " " FW_CHANNEL
#define FW_VERSION_BLE "V" FW_VERSION "_" FW_CHANNEL

#include <Adafruit_TinyUSB.h>
#include <bluefruit.h>
// Adafruit nRF52 core: enter bootloader BLE OTA mode (GPREGRET 0xA8).
extern "C" void enterOTADfu(void);
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#include <Adafruit_SSD1306.h>
#include <TinyGPSPlus.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BME280.h>
// Adafruit nRF52 cekirdegindeki dusuk seviye flash_nrf5x surucusu,
// InternalFileSystem kutuphanesinin icindedir. Bu baslik, Arduino IDE'nin
// kutuphaneyi derlemeye eklemesini saglar. LittleFS ACILMAZ/KULLANILMAZ;
// kodda InternalFS.begin() veya format() cagrisi bulunmaz.
#include <InternalFileSystem.h>
extern "C" {
#include <flash/flash_nrf5x.h>
}
#include <math.h>
#include <string.h>
#include <stddef.h>
#include <ctype.h>
#include <RadioLib.h>

// BLE Nordic UART Service (NUS); settings writes require physical unlock.
class TrackerUart : public BLEUart {
public:
  size_t tryWrite(const uint8_t* bytes,uint16_t len){
    ble_gatts_hvx_params_t p={};
    p.handle=_txd.handles().value_handle;
    p.type=BLE_GATT_HVX_NOTIFICATION;
    p.p_len=&len;p.p_data=bytes;
    return sd_ble_gatts_hvx(Bluefruit.connHandle(),&p)==NRF_SUCCESS ? len : 0;
  }
};
TrackerUart ta1fmBleUart;
static bool nativeBle=false;
static bool logBle=false, nativeUsb=false, remoteCommand=false, usbCommand=false;
static bool cfgUsb=false, presetUsb=false, oledBle=false, usbGate=false;
static bool cmdApproved=false;
static uint32_t draftAt=0,usbArm=0;
static char logPending[168]={};
static uint32_t logDropped=0;
bool bleQueueLine(const char*);
class TrackerConsole : public Print {
  char text[320]={}; size_t used=0; bool clipped=false;
public:
  using Print::write;
  size_t write(uint8_t c) override {
    if (c=='\r') return 1;
    if (c!='\n') {
      if(used<sizeof(text)-1) text[used++]=(c>=32 && c!=127)?c:' ';
      else clipped=true;
      return 1;
    }
    text[used]=0;
    if(clipped && used>3)memcpy(text+used-3,"...",3);
    if(remoteCommand){
      if(!strncmp(text,"MSG|",4))bleQueueLine(text);
      else {
        char reply[332];snprintf(reply,sizeof(reply),"RSP|%s",text);
        bleQueueLine(reply);
      }
    } else {
      bool event=!strncmp(text,"MSG|",4);
      bool log=!usbCommand && !nativeUsb && !event;
      if(log)Serial.print("LOG|");
      Serial.println(text);
      if(log && logBle && !nativeBle && used && strncmp(text,"[BLE",4) && strncmp(text,"[APRS MSG",9)){
        if(logPending[0])logDropped++;
        else snprintf(logPending,sizeof(logPending),"LOG|%.160s",text);
      }
    }
    used=0;clipped=false;return 1;
  }
  void finish(){if(used)write('\n');}
};
static TrackerConsole consoleOut;


// Defined before the first sketch function so Arduino auto-prototypes
// can resolve DirectRecord references (directSnapshot/directValid).
struct DirectRecord {
  uint32_t magic;
  uint32_t schema;
  uint32_t seq;
  char callsign[12];
  uint8_t display;
  int8_t utc;
  uint8_t sleepMode;
  int8_t power;
  uint8_t autoMode, wxMin, parkMin;
  char symbolTable, symbol;
  uint8_t positionMode, fixedMin, statusMin, commentMin;
  uint16_t intervals[6];
  uint8_t firstMotion, battery;
  char comment[63];
  char status[63];
  uint8_t reserved[3];
  uint32_t crc;  // v1 CRC at unchanged offset; required for backward compatible reads
  // V0.9.23 schema 2 extension; old schema 1 A/B records remain readable.
  uint8_t bleEnabled;  // 0=off, 1=on, default 1
  uint8_t stationMode; // 0=TRACKER, 1=FIXED DIGI
  uint8_t digiBeaconMin; // 10/15/30/60, default 15
  uint8_t digiPath;    // 1=WIDE1-1 only, 2=also WIDE2-1/2
  int32_t digiLatE5;   // fixed latitude x100000
  int32_t digiLonE5;   // fixed longitude x100000
  uint32_t extCrc;     // CRC over full v2 record (excluding extCrc)
};

// V1.1.7: add-on record AFTER untouched DirectRecord v2 layout.
// Existing CRC offsets, schema=2 and flash A/B addresses remain unchanged.
// Older firmware can still read its own settings. It may erase this add-on
// when it saves old settings: quick messages are optional, never config-critical.
struct Ta1fmPresetRecord {
  uint32_t magic;
  uint32_t seq;           // must match DirectRecord seq in the same A/B slot
  char to[12];           // one preset recipient, blank until user configures
  char list[201];        // ASCII preset texts joined with '|', <=200 bytes
  // V1.1.8: protected notification settings (compatible with v1.1.7 zero bytes).
  // 0: GPIO+1 (0=none), 1: bit0 buzzer ON, bit1 OLED wake ON,
  // 2: OLED notification seconds (15/30/60).
  uint8_t reserved[3];
  uint32_t crc;
};

// V1.3.1: optional battery ADC divider/calibration factor. Kept after the
// preset add-on so the legacy DirectRecord and preset offsets stay unchanged.
struct Ta1fmBatteryRecord {
  uint32_t magic;
  uint32_t seq;
  float factor;
  uint32_t crc;
};
static const uint32_t TA1FM_BATTERY_MAGIC = 0x31425454UL; // TTB1
static float batteryFactor = 1.73f; // legacy/default calibration
static const uint32_t TA1FM_PRESET_MAGIC = 0x31525054UL; // TPR1
static const uint8_t TA1FM_PRESET_MAX_ITEMS = 6;
static char ta1fmPresetTo[12] = {};
static char ta1fmPresetText[201] = {};
static uint8_t ta1fmPresetCount=0;
static uint8_t ta1fmPresetIndex=0;
static char ta1fmPresetDraftTo[12] = {};
static char ta1fmPresetDraftText[201] = {};
static bool ta1fmPresetDraftActive=false;
static uint32_t ta1fmPresetDraftSeq=0;
static uint16_t ta1fmPresetDraftExpected=0;
static uint16_t ta1fmPresetDraftLength=0;
static uint8_t ta1fmPresetDraftPart=0;

// V1.1.8: these two settings share the optional existing A/B preset add-on.
// No additional flash pages. The pin must be one of the documented free
// MiniMesh P0.06/P0.08 (Arduino 6/8), plus existing P1.01/P1.02/P1.07 (33/34/39).
static int8_t ta1fmBuzzerGPIO=-1;
static bool ta1fmBuzzerEnabled=false;
static bool ta1fmOledMessageWake=true;
static uint8_t ta1fmOledMessageSeconds=30;
static bool ta1fmOledNoticeActive=false;
static bool ta1fmOledNoticeWasSleeping=false;
static uint32_t ta1fmOledNoticeUntil=0;
static bool ta1fmBuzzerGPIOAllowed(int pin) {
  return pin==6 || pin==8 || pin==33 || pin==34 || pin==39;
}
void ta1fmOledNotifyIncoming();
void ta1fmOledNoticePoll(uint32_t now);
void ta1fmBuzzerInit();

bool ta1fmPresetCommand(const char* cmd,bool overBle);
bool ta1fmPresetGet(uint8_t index,char* out,size_t outSize);
bool ta1fmPresetQueue(uint8_t index);

// Last three addressed APRS messages live in RAM only. No message flash storage.
static const uint8_t TA1FM_MSG_CAPACITY = 3;
struct Ta1fmMessage {
  char from[12], to[12], text[68], id[6];
  uint32_t at;
  bool simulated;
};

void ta1fmBuzzerNewMessage();
void ta1fmBuzzerPoll();
void ta1fmBuzzerInit();
void ta1fmTelemComment(char*,size_t);
void ta1fmTelemPollDefinitions();
bool ta1fmAddonCommand(const char*,bool);

static const uint8_t OLED_ADDR_DEFAULT = 0x3C;
static const uint8_t OLED_W = 128;
static const uint8_t OLED_H = 64;
static const uint8_t BTN_PIN = 32;       // P1.00
static const uint8_t GPS_PWR_PIN = 24;   // P0.24 GPS_EN
static const uint8_t VBAT_PIN = 31;      // P0.31
static const uint8_t GPS_PWR_ACTIVE_LEVEL = HIGH;  // V0.2'de calisan seviye
static const uint32_t GPS_BAUD = 9600;
static const uint32_t LONG_PRESS_MS = 1200;
static const uint32_t BOOT_RECOVERY_MS = 3000;
static const uint32_t OLED_CONFIRM_MS = 10000;
static const uint32_t DEBOUNCE_MS = 35;
static const uint32_t MENU_TIMEOUT_MS = 30000;
// Ortak TX korumasi: Tum RF paketleri arasinda en az 10 saniye.
static const uint32_t POS_TX_GAP_MS = 10000UL;
static const uint32_t AUX_TX_GAP_MS = 10000UL;

// Meshtastic nrf52_promicro_diy_tcxo and tested MiniMesh variant.
static const int LORA_CS_PIN = 45;     // P1.13
static const int LORA_DIO1_PIN = 10;   // P0.10
static const int LORA_RST_PIN = 9;     // P0.09
static const int LORA_BUSY_PIN = 29;   // P0.29
static const int LORA_RXEN_PIN = 17;   // P0.17
// SPI map from variant: SCK=43, MISO=2, MOSI=47.
static const float LORA_FREQ_MHZ = 433.775f;
static const float LORA_BW_KHZ = 125.0f;
static const uint8_t LORA_SF = 12;
static const uint8_t LORA_CR = 5;    // 4/5
static const uint8_t LORA_SYNC = 0x12;
static const uint8_t APRS_HEADER[3] = {0x3C, 0xFF, 0x01};
int8_t loraTxPowerDbm = 10; // V0.9.4: saved TX level; SX1268 requested TX level 10..22 dBm
uint32_t lastTxAt = 0;
bool everTransmitted = false;
uint32_t txSuccesses = 0;
uint32_t wxSuccesses = 0;
int16_t txLastCode = 0;
char stationCall[12] = "NOCALL";
bool callsignValid = false;

// RF AUTO SETTINGS - stored separately from older V0.4 / V0.6 records.
// 0=OFF, 1=PARKED WX, 2=ALWAYS WX
uint8_t autoWxMode = 0;   // TX opt-in: OFF on first install
uint8_t wxIntervalMin = 60; // first-install default; saved preferences win
uint8_t parkWaitMin = 3;
uint8_t positionSymbolTable = '/';
char positionSymbol = '>'; // car
uint8_t parkedSymbolTable = '\\'; // APRS parked default \\P
char parkedSymbol = 'P';
bool autoSettingsStorageOK = false;
uint32_t autoEnabledAt = 0;
uint32_t lastAutoAttemptAt = 0;
uint32_t lastAutoPosAt = 0;
uint32_t lastAutoWxAt = 0;
uint32_t lastMotionSeenAt = 0;
uint32_t lastMotionSampleAt = 0;
uint8_t movingSamples = 0;
bool movingConfirmed = false;
bool parkedConfirmed = false;
static const uint32_t AUTO_POS_INTERVAL_MS = 180000UL;
// V0.9: 0-5 km/h durma adayi; 5-8 arasi belirsiz, durum ve sayac korunur.
// Hareket ancak 8+ km/h uc ARDISIK gecerli GPS hiz ornegiyle dogrulanir.
static const float MOVE_SPEED_KMH = 8.0f;
static const float STOP_SPEED_KMH = 5.0f;


// Tek firmware'de iki farkli RadyoLib surucusu bulunur.
// Ayni pinler kullanilir; secilen tek surucu etkinlestirilir.
static const uint8_t CHIP_SX1262 = 2;
static const uint8_t CHIP_SX1268 = 8;
uint8_t loraChip = CHIP_SX1268; // Eski V0.9.14 Direct Flash kayitlari icin uyumlu varsayilan
SX1262 sx1262Radio = new Module(LORA_CS_PIN, LORA_DIO1_PIN, LORA_RST_PIN, LORA_BUSY_PIN);
SX1268 sx1268Radio = new Module(LORA_CS_PIN, LORA_DIO1_PIN, LORA_RST_PIN, LORA_BUSY_PIN);
SX126x* radio = nullptr;
const char* loraChipName() { return loraChip == CHIP_SX1262 ? "SX1262" : "SX1268"; }
volatile bool loraRxFlag = false;
bool loraReady = false;
bool loraInitialized = false; // Basarili begin/CRC/OCP sonrasinda RX yeniden deneme izni.
bool loraRecoverySuppressed = false; // BLE chip degisikligi: restart edilene kadar RF kapali.
int16_t loraError = 0;
uint32_t loraPackets = 0;
uint32_t loraAprsPackets = 0;
float lastRssi = 0;
float lastSnr = 0;
uint32_t lastLoraRxAt = 0;
char lastHeardCall[12] = "---";
void onLoraRx() { loraRxFlag = true; }

// BETA5.1: common RF diagnostics; RAM only, no configuration writes.
static uint32_t rfTxOk=0, rfTxErr=0, rfTxStreak=0, rfRxAttempts=0;
static uint32_t rfReinitAttempts=0, rfReinitOk=0, rfNextRecovery=0;
static uint8_t rfRxFailures=0, rfReinitFailures=0;
static int16_t rfLastTxError=0;
static bool rfRecoveryArmed=false, rfForceReinit=false;
static uint32_t rfBootAt=0;

static int16_t trackedRadioTransmit(uint8_t* frame, size_t len) {
  int16_t rc=radio->standby();
  if(rc==RADIOLIB_ERR_NONE) rc=radio->transmit(frame,len);
  if(rc==RADIOLIB_ERR_NONE){++rfTxOk;rfTxStreak=0;rfReinitFailures=0;}
  else {
    ++rfTxErr; ++rfTxStreak; rfLastTxError=rc;
    if(rfTxStreak>=3) rfForceReinit=true;
    consoleOut.print("[RF RECOVERY] TX/standby error=");consoleOut.println(rc);
  }
  return rc;
}


// RF TEST 2: Set 140 mA OCP for SX1262 AND SX1268 after begin().
// Semtech SX1262 allows 140 mA OCP; the earlier SX1268-only RF TEST 1
// restored RF output on a tested MiniMesh SX1268 board.
// RF output can increase substantially: measure into rated 50-ohm load first.
// Keep existing DIO2 and RXEN RF switch routing unchanged.
static const float TA1FM_RF_TEST_OCP_MA = 140.0f;
static const int16_t TA1FM_RF_TEST_OCP_ERROR = -32000;

bool ta1fmRfTestApplyOcp(const char* phase) {
  if (!radio) return false;
  if (loraChip != CHIP_SX1262 && loraChip != CHIP_SX1268) {
    consoleOut.println("[RF TEST 2] Unsupported LoRa chip: OCP not changed");
    return false;
  }
  const float before = radio->getCurrentLimit();
  const int16_t rc = radio->setCurrentLimit(TA1FM_RF_TEST_OCP_MA);
  const float after = radio->getCurrentLimit();
  consoleOut.print("[RF TEST 2] "); consoleOut.print(loraChipName());
  consoleOut.print(" OCP "); consoleOut.print(phase);
  consoleOut.print(" before="); consoleOut.print(before, 1);
  consoleOut.print(" mA requested="); consoleOut.print(TA1FM_RF_TEST_OCP_MA, 1);
  consoleOut.print(" mA readback="); consoleOut.print(after, 1);
  consoleOut.print(" mA rc="); consoleOut.println(rc);
  return rc == RADIOLIB_ERR_NONE &&
         after >= TA1FM_RF_TEST_OCP_MA - 1.25f &&
         after <= TA1FM_RF_TEST_OCP_MA + 1.25f;
}

// RadioLib setOutputPower() may update PA configuration. Always reapply
// OCP afterwards, including changes from the OLED, USB and BLE panel.
int16_t ta1fmRfTestSetOutputPower(int8_t level) {
  const int16_t rc = radio->setOutputPower(level);
  if (rc != RADIOLIB_ERR_NONE) return rc;
  if (!ta1fmRfTestApplyOcp("after-power")) return TA1FM_RF_TEST_OCP_ERROR;
  return RADIOLIB_ERR_NONE;
}
// V0.9.23: DIGI and BLE runtime configuration must be declared before
// digiOnReceived/pollDigi/pollFixedDigiBeacon. Arduino auto-prototypes
// cover functions, but not global variables declared later in the sketch.
// Runtime settings: never clear previously saved tracker configuration.
bool bleEnabled=true;
uint8_t stationMode=0; // 0=TRACKER, 1=SABIT DIGI
uint8_t digiBeaconMin=15;
uint8_t digiPath=1;
int32_t digiLatE5=0, digiLonE5=0;
static bool directActive = false;

// DIGI declarations; implementation below RX handler.
bool validateCall(const char *input);
bool manualAprsTx();
// APRS directed message RX/TX with positive ACK / bounded retry.
void ta1fmMessageRX(const uint8_t* frame, size_t length, bool simulated);
void ta1fmOnAckFrame(const char* from, const char* ackText, bool simulated);
void ta1fmQueueAutoAck(const char* source, const char* messageId);
void bleMessageNotifyRx(); // optional BLE notification, RAM only
bool ta1fmMessageUsb(const char* command);
void digiOnReceived(const uint8_t* data, size_t len);
void pollDigi();
void pollFixedDigiBeacon();
void bleApplyRadioState();

// Tries exactly one RadioLib driver using the existing RF configuration.
// RadioLib distinguishes SX1268 from the SX1261/2-reported family during begin().
static int16_t ta1fmBeginLoRaDriver(uint8_t chip) {
  loraChip = chip;
  if (chip == CHIP_SX1262) {
    radio = &sx1262Radio;
    return sx1262Radio.begin(LORA_FREQ_MHZ, LORA_BW_KHZ, LORA_SF, LORA_CR,
                             LORA_SYNC, loraTxPowerDbm, 8, 1.8f);
  }
  radio = &sx1268Radio;
  return sx1268Radio.begin(LORA_FREQ_MHZ, LORA_BW_KHZ, LORA_SF, LORA_CR,
                           LORA_SYNC, loraTxPowerDbm, 8, 1.8f);
}

void initLora() {
  loraReady = false;
  loraInitialized = false;
  loraRecoverySuppressed = false;
  const uint8_t preferredChip = (loraChip == CHIP_SX1262) ? CHIP_SX1262 : CHIP_SX1268;
  consoleOut.print("[LORA AUTO] Preferred: "); consoleOut.print(preferredChip == CHIP_SX1262 ? "SX1262" : "SX1268");
  consoleOut.print(" TX target: "); consoleOut.print(loraTxPowerDbm); consoleOut.println(" dBm");
  SPI.begin();
  // First try the saved selection. If RadioLib rejects that chip type, try
  // the other supported driver. Modem parameters and RF routing stay unchanged.
  loraError = ta1fmBeginLoRaDriver(preferredChip);
  if (loraError != RADIOLIB_ERR_NONE) {
    const int16_t preferredError = loraError;
    const uint8_t alternateChip = (preferredChip == CHIP_SX1262) ? CHIP_SX1268 : CHIP_SX1262;
    consoleOut.print("[LORA AUTO] "); consoleOut.print(preferredChip == CHIP_SX1262 ? "SX1262" : "SX1268");
    consoleOut.print(" begin ERR="); consoleOut.print(preferredError);
    consoleOut.print("; trying "); consoleOut.println(alternateChip == CHIP_SX1262 ? "SX1262" : "SX1268");
    loraError = ta1fmBeginLoRaDriver(alternateChip);
    if (loraError != RADIOLIB_ERR_NONE) {
      const int16_t alternateError = loraError;
      loraChip = preferredChip;
      radio = (preferredChip == CHIP_SX1262) ? (SX126x*)&sx1262Radio : (SX126x*)&sx1268Radio;
      consoleOut.print("[LORA AUTO] Both drivers failed. preferred ERR=");
      consoleOut.print(preferredError); consoleOut.print(" alternate ERR=");
      consoleOut.println(alternateError);
      return;
    }
  }
  consoleOut.print("[LORA AUTO] Detected/selected: "); consoleOut.println(loraChipName());
  // These settings were confirmed in the running Meshtastic startup log.
  int16_t sw = radio->setDio2AsRfSwitch();
  radio->setRfSwitchPins(LORA_RXEN_PIN, RADIOLIB_NC);
  int16_t crc = radio->setCRC(2);
  const bool ocpOk = ta1fmRfTestApplyOcp("init");
  consoleOut.print("[LORA] DIO2 switch="); consoleOut.print(sw);
  consoleOut.print(" CRC="); consoleOut.println(crc);
  if (sw != RADIOLIB_ERR_NONE || crc != RADIOLIB_ERR_NONE || !ocpOk) {
    loraError = (sw != RADIOLIB_ERR_NONE) ? sw :
                (crc != RADIOLIB_ERR_NONE ? crc : TA1FM_RF_TEST_OCP_ERROR);
    consoleOut.println("[RF TEST 2] Radio TX disabled: init check failed");
    return;
  }
  radio->setDio1Action(onLoraRx);
  loraInitialized = true;
  rfRecoveryArmed = true;
  loraError = radio->startReceive();
  loraReady = (loraError == RADIOLIB_ERR_NONE);
  consoleOut.print("[LORA] RX ");
  consoleOut.println(loraReady ? "OK 433.775 SF12 BW125 CR4/5" : "START FAILED");
  if (!loraReady) { consoleOut.print("[LORA] code="); consoleOut.println(loraError); }
}

void pollLora() {
  if (!loraReady || !loraRxFlag) return;
  loraRxFlag = false;
  size_t packetLen = radio->getPacketLength();
  if (packetLen > 255) packetLen = 255;
  uint8_t data[256] = {};
  int16_t state = radio->readData(data, packetLen);
  if (state == RADIOLIB_ERR_NONE) {
    loraPackets++;
    lastLoraRxAt = millis();
    lastRssi = radio->getRSSI();
    lastSnr = radio->getSNR();
    const bool aprs = packetLen >= 3 && memcmp(data, APRS_HEADER, 3) == 0;
    if (aprs) {
      loraAprsPackets++;
      digiOnReceived(data, packetLen);
      ta1fmMessageRX(data, packetLen, false);
      // Only the source field before '>' is shown. Reject corrupted frames.
      char call[12] = {};
      size_t j = 0;
      for (size_t i = 3; i < packetLen && j < sizeof(call) - 1; ++i) {
        char c = (char)data[i];
        if (c == '>') break;
        if (c < 33 || c > 126) { j = 0; break; }
        call[j++] = (char)toupper((unsigned char)c);
      }
      // Do not display arbitrary RF noise as an APRS callsign.
      size_t base = 0;
      bool ok = (j >= 3 && j <= 9 && 3+j < packetLen && data[3+j] == '>');
      while (base < j && call[base] != '-') {
        if (!((call[base] >= 'A' && call[base] <= 'Z') ||
              (call[base] >= '0' && call[base] <= '9'))) ok = false;
        ++base;
      }
      if (base < 3 || base > 6) ok = false;
      if (base < j) {
        size_t digits = j - base - 1;
        if (digits < 1 || digits > 2) ok = false;
        for (size_t k = base + 1; k < j; ++k)
          if (call[k] < '0' || call[k] > '9') ok = false;
        if (ok && atoi(call + base + 1) > 15) ok = false;
      }
      if (ok) { strncpy(lastHeardCall, call, sizeof(lastHeardCall) - 1); }
    }
    consoleOut.print("[LORA RX] bytes="); consoleOut.print(packetLen);
    consoleOut.print(" RSSI="); consoleOut.print(lastRssi, 1);
    consoleOut.print(" SNR="); consoleOut.print(lastSnr, 1);
    consoleOut.print(aprs ? " APRS: " : " OTHER: ");
    size_t start = aprs ? 3 : 0;
    for (size_t i = start; i < packetLen; ++i) {
      char ch = (char)data[i];
      consoleOut.write((ch >= 32 && ch <= 126) ? ch : '.');
    }
    consoleOut.println();
  } else {
    consoleOut.print("[LORA RX] read error="); consoleOut.println(state);
  }
  loraError = radio->startReceive();
  if (loraError != RADIOLIB_ERR_NONE) {
    loraReady = false;
    consoleOut.print("[LORA] RX restart ERR="); consoleOut.println(loraError);
  }
}


// APRS digipeater V0.9.24: bounded queue and 30-sec source+payload
// duplicate suppression. Same WIDE parser, RF gap and saved settings.
static const uint8_t DIGI_QUEUE_MAX=4;
static const uint32_t DIGI_DUPLICATE_WINDOW_MS=30000UL; // Once TX OK sonrasi; kuyruktaki ayni icerik zaten engellenir.
struct DigiPending { uint8_t frame[256]; uint16_t size; uint32_t readyAt, addedAt; uint32_t hash; bool used; };
DigiPending digiQueue[DIGI_QUEUE_MAX]={};
struct DigiSeen { uint32_t hash, at; };
DigiSeen digiSeen[16]={};
uint8_t digiSeenNext=0;
uint32_t digiRxEligible=0, digiTxOk=0, digiTxErrors=0;
uint32_t digiDupes=0, digiRejected=0, digiQueueFull=0, digiExpired=0;
uint32_t digiRxRecoverOk=0, digiRxRecoverErrors=0;
uint32_t digiRxRetryAt=0;
uint32_t digiNextBeacon=0;

static uint32_t digiHash(const char* src, size_t slen, const char* info, size_t ilen) {
  uint32_t hash=2166136261UL;
  for(size_t i=0;i<slen;i++){hash^=(uint8_t)toupper((unsigned char)src[i]);hash*=16777619UL;}
  hash^=0x3A; hash*=16777619UL;
  for(size_t i=0;i<ilen;i++){hash^=(uint8_t)info[i];hash*=16777619UL;}
  return hash;
}
void digiOnReceived(const uint8_t* frame, size_t len) {
  if (stationMode!=1 || !callsignValid || !directActive || !loraReady ||
      len<16 || len>252 || memcmp(frame,APRS_HEADER,3)!=0) return;
  char packet[253]={};
  size_t n=len-3;
  for(size_t i=0;i<n;i++){
    if(frame[i+3]<32 || frame[i+3]>126) { digiRejected++; return; }
    packet[i]=(char)frame[i+3];
  }
  const char* colon=strchr(packet,':');
  const char* greater=strchr(packet,'>');
  if (!colon || !greater || greater==packet || greater>colon ||
      (greater-packet)>11 || colon==packet+n-1) { digiRejected++; return; }
  // Do not relay own packets or malformed frame paths.
  char source[12]={}; memcpy(source,packet,(size_t)(greater-packet));
  if (!validateCall(source) || strcmp(source,stationCall)==0) {digiRejected++;return;}
  const size_t ilen=strlen(colon+1);
  uint32_t hash=digiHash(packet,(size_t)(greater-packet),colon+1,ilen);
  const uint32_t now=millis();
  for(const DigiSeen &e:digiSeen) if(e.hash==hash && (uint32_t)(now-e.at)<DIGI_DUPLICATE_WINDOW_MS) {digiDupes++;return;}
  for(const DigiPending &e:digiQueue) if(e.used && e.hash==hash) {digiDupes++;return;}
  // Parse routing path. Reject hops already marked via * and non-matching WIDE aliases.
  // Source>Destination[,path...] : data ; match first available WIDEn-N only.
  const char* destStart=greater+1;
  const char* comma=strchr(destStart,',');
  size_t destLen=(size_t)((comma && comma<colon ? comma:colon)-destStart);
  if(destLen<3 || destLen>9) {digiRejected++;return;}
  char pathOut[130]={}; size_t used=0; bool repeated=false;
  const char* cursor=destStart+destLen;
  while(cursor<colon && *cursor==',') {
    cursor++;
    const char* end=cursor;
    while(end<colon && *end!=',')end++;
    size_t tlen=(size_t)(end-cursor);
    if(!tlen || tlen>20) {digiRejected++;return;}
    char token[22]={}; memcpy(token,cursor,tlen);
    if(strncmp(token,stationCall,strlen(stationCall))==0 && (token[strlen(stationCall)]=='*' || token[strlen(stationCall)]=='\0')) {digiRejected++;return;}
    if(!strcmp(token,"TCPIP*")||!strcmp(token,"TCPXX*")||!strcmp(token,"NOGATE")||!strcmp(token,"RFONLY")){digiRejected++;return;}
    // Only WIDE1-1, WIDE2-1, WIDE2-2 are repeated, with at most one hop consumed.
    bool acceptable=(!strcmp(token,"WIDE1-1") ||
       (digiPath==2 && (!strcmp(token,"WIDE2-1") || !strcmp(token,"WIDE2-2"))));
    char replacement[40]={};
    if(!repeated && acceptable) {
      if(!strcmp(token,"WIDE2-2"))snprintf(replacement,sizeof(replacement),"%s*,WIDE2-1",stationCall);
      else snprintf(replacement,sizeof(replacement),"%s*",stationCall);
      repeated=true;
    } else {
      strncpy(replacement,token,sizeof(replacement)-1);
    }
    size_t rl=strlen(replacement);
    if(used+rl+1>=sizeof(pathOut)){digiRejected++;return;}
    pathOut[used++]=',';memcpy(pathOut+used,replacement,rl);used+=rl;
    cursor=end;
  }
  if(!repeated){digiRejected++;return;}
  char newPacket[253]={};
  int pktLen=snprintf(newPacket,sizeof(newPacket),"%.*s>%.*s%s:%s",
       (int)(greater-packet),packet,(int)destLen,destStart,pathOut,colon+1);
  if(pktLen<=0 || pktLen>249){digiRejected++;return;}
  for(DigiPending &q:digiQueue)if(!q.used){
    memset(&q,0,sizeof(q));
    memcpy(q.frame,APRS_HEADER,3);memcpy(q.frame+3,newPacket,(size_t)pktLen);
    q.size=(uint16_t)pktLen+3;q.readyAt=now+400UL+(hash%500UL);
    q.addedAt=now;q.hash=hash;q.used=true;digiRxEligible++;
    consoleOut.print("[DIGI QUEUE] ");consoleOut.println(newPacket);
    return;
  }
  digiQueueFull++; consoleOut.println("[DIGI] QUEUE FULL - dropped");
}
void pollDigi(){
  if(stationMode!=1 || !loraReady || !radio || !callsignValid)return;
  const uint32_t now=millis();
  // Oldest eligible queued packet has priority over our fixed beacon.
  for(DigiPending &q:digiQueue){
    if(!q.used)continue;
    if((uint32_t)(now-q.addedAt)>45000UL){
      q.used=false; ++digiExpired;
      consoleOut.println("[DIGI] QUEUE EXPIRED (TX not attempted)");
      continue;
    }
    if((int32_t)(now-q.readyAt)<0)continue;
    if(everTransmitted && (uint32_t)(now-lastTxAt)<POS_TX_GAP_MS) return;
    const uint32_t hash=q.hash;
    // Basarili paket kaydi ancak radio->transmit() olumlu dondukten sonra yazilir.
    // RadioLib OK, yalnizca yerel RF TX sonucudur; iGate alimini garanti etmez.
    loraRxFlag=false;
    lastTxAt=now;everTransmitted=true;
    int16_t rc=trackedRadioTransmit(q.frame,q.size);
    if(rc==RADIOLIB_ERR_NONE){
      ++digiTxOk;
      digiSeen[digiSeenNext].hash=hash;digiSeen[digiSeenNext].at=millis();
      digiSeenNext=(digiSeenNext+1)%16;
      consoleOut.print("[DIGI TX OK] "); consoleOut.write(q.frame+3,q.size-3);consoleOut.println();
    }else {
      ++digiTxErrors;
      consoleOut.print("[DIGI TX ERROR] code=");consoleOut.println(rc);
    }
    q.used=false;
    loraRxFlag=false;loraError=radio->startReceive();loraReady=loraError==RADIOLIB_ERR_NONE;
    if(!loraReady){consoleOut.print("[DIGI RX] RX restart error=");consoleOut.println(loraError);}
    return;
  }
}

// Shared Tracker/Digi recovery, executed outside packet TX handlers.
// Reset is allowed only after a successful TX this boot and >=10 min uptime.
// This prevents a dead radio at startup from causing a rapid reset loop.
void pollRadioRecovery(bool allowSystemReset){
  if(loraRecoverySuppressed || !rfRecoveryArmed || !radio) return;
  if(loraReady && !rfForceReinit){rfRxFailures=0;return;}
  const uint32_t now=millis();
  if((int32_t)(now-rfNextRecovery)<0) {if(rfForceReinit)loraReady=false;return;}
  rfNextRecovery=now+3000UL;
  if(!rfForceReinit && loraInitialized && rfRxFailures<3){
    ++rfRxAttempts;
    loraRxFlag=false;
    loraError=radio->startReceive();
    if(loraError==RADIOLIB_ERR_NONE){
      loraReady=true;rfRxFailures=0;
      if(stationMode==1)++digiRxRecoverOk;
      consoleOut.println("[RF RECOVERY] RX restored");return;
    }
    ++rfRxFailures;
    if(stationMode==1)++digiRxRecoverErrors;
    consoleOut.print("[RF RECOVERY] RX retry error=");consoleOut.println(loraError);
    return;
  }
  if(rfReinitFailures>=2 && allowSystemReset && rfTxOk>0 &&
      (uint32_t)(now-rfBootAt)>=600000UL){
    consoleOut.println("[RF RECOVERY] System reset: radio recovery failed");
    consoleOut.finish();
    NVIC_SystemReset();return;
  }
  ++rfReinitAttempts;
  loraRxFlag=false;
  initLora();
  if(loraReady){
    ++rfReinitOk;rfForceReinit=false;rfRxFailures=0;rfTxStreak=0;
    // Do not clear failed-recovery history until an actual TX succeeds.
    if(rfReinitFailures<255)++rfReinitFailures;
    consoleOut.println("[RF RECOVERY] Radio initialized; awaiting successful TX");
  }else{
    if(rfReinitFailures<255)++rfReinitFailures;
    rfForceReinit=true;
    consoleOut.print("[RF RECOVERY] Radio init error=");consoleOut.println(loraError);
  }
  rfNextRecovery=millis()+15000UL;
}

void printDigiCounters(){
  consoleOut.print("[DIGI] Eligible=");consoleOut.print(digiRxEligible);
  consoleOut.print(" TX=");consoleOut.print(digiTxOk);
  consoleOut.print(" TX_ERR=");consoleOut.print(digiTxErrors);
  consoleOut.print(" DUP=");consoleOut.print(digiDupes);
  consoleOut.print(" REJECT=");consoleOut.println(digiRejected);
  consoleOut.print("[DIGI] QUEUE_FULL=");consoleOut.print(digiQueueFull);
  consoleOut.print(" EXPIRED=");consoleOut.print(digiExpired);
  consoleOut.print(" RX_RECOVER=");consoleOut.print(digiRxRecoverOk);
  consoleOut.print(" RX_RECOVER_ERR=");consoleOut.println(digiRxRecoverErrors);
}

// Fixed DIGI always uses a stored position and a separate 10/15/30/60 min
// beacon timer. Previous tracker SMART/FIXED preferences remain untouched.
void pollFixedDigiBeacon(){
  if(stationMode!=1 || !callsignValid || !loraReady || !directActive ||
      digiLatE5==0 || digiLonE5==0)return;
  uint32_t now=millis();
  if(!digiNextBeacon) digiNextBeacon=now+5000UL;
  if((int32_t)(now-digiNextBeacon)<0)return;
  for(const DigiPending& q:digiQueue)if(q.used)return;
  if(everTransmitted && (uint32_t)(now-lastTxAt)<POS_TX_GAP_MS)return;
  if(manualAprsTx()){
    digiNextBeacon=now+(uint32_t)digiBeaconMin*60000UL;
    consoleOut.println("[DIGI] Own fixed beacon sent");
  }
}


Adafruit_SH1106G sh(OLED_W, OLED_H, &Wire, -1);
Adafruit_SSD1306 ss(OLED_W, OLED_H, &Wire, -1);
Adafruit_GFX *gfx = nullptr;
Adafruit_BME280 bme;
TinyGPSPlus gps;


uint8_t oledType = 1; // 1: SH1106, 2: SSD1306
uint8_t oledAddress = OLED_ADDR_DEFAULT;
bool oledReady = false;
// Consumed only by the first boot init; manual previews/recovery stay manual.
bool oledAutoDetectOnNextInit = false;
int8_t utcOffset = 3; // Menu: UTC veya UTC+3
float batteryV = 0.0f;

bool bmeReady = false;
uint8_t bmeAddress = 0;
float tempC = NAN, humidity = NAN, pressureHPa = NAN;
bool bmeValuesOK = false;
// Last valid BME280 reading; declared before APRS WX functions.
uint32_t lastBmeGoodAt = 0;

// PAGE_MAIN / PAGE_MENU / PAGE_BME / PAGE_CLOCK / PAGE_BLE / PAGE_OLED
// Saat ve ekran secimi alt sayfalarda kisa basla degisir,
// uzun basla onaylanarak ana menuye donulur.
enum Page { PAGE_MAIN, PAGE_MENU, PAGE_BME, PAGE_CLOCK, PAGE_BLE, PAGE_LORA, PAGE_INFO, PAGE_OLED, PAGE_OLED_CONFIRM, PAGE_AUTO, PAGE_SYMBOL, PAGE_SLEEP, PAGE_TX_POWER, PAGE_MESSAGES, PAGE_MSG_DELETE_CONFIRM, PAGE_QUICK_LIST, PAGE_QUICK_CONFIRM, PAGE_QUICK_STATUS, PAGE_SYSTEM_STATUS, PAGE_DFU_CONFIRM };
Page page = PAGE_MAIN;
uint8_t menuIndex = 0;
int8_t pendingUtc = 3;
uint8_t pendingOledType = 1;
uint8_t pendingAutoWxMode = 0;
bool pendingBleEnabled=true;
uint8_t pendingSymbolIndex = 0;
// V1.3.0 BETA1: physical OLED two-hold DFU action; no flash writes.
static uint32_t ta1fmOledDfuRebootAt = 0;
// OLED standby: 0=always ON, 1=OFF, 2=15s, 3=30s, 4=60s, 5=120s, 6=300s.
uint8_t oledSleepMode = 3;
uint8_t pendingSleepMode = 3;
int8_t pendingTxPowerDbm = 10;
bool oledSleeping = false;
uint32_t oledLastWakeAt = 0;
bool consumeWakeClick = false;
static const uint32_t OLED_SLEEP_TIMES[] = {0, 0, 15000UL, 30000UL, 60000UL, 120000UL, 300000UL};
const char* sleepModeName(uint8_t i) {
  static const char* const names[] = {"ALWAYS ON", "ALWAYS OFF", "15 SEC", "30 SEC", "1 MIN", "2 MIN", "5 MIN"};
  return names[i < 7 ? i : 3];
}

uint8_t previousOledType = 1;
uint32_t oledConfirmStarted = 0;
// Fiziksel butonla onay suresi 10 sn, web onizlemesi 20 sn.
uint32_t oledConfirmWindowMs = OLED_CONFIRM_MS;
bool oledPreviewFromUsb = false;

bool configStorageOK = false;
// Six adjustable intervals at fixed speed breakpoints 7,10,20,49,60,90 km/h.
static const uint8_t SMART_SPEED_KMH[6] = {7, 10, 20, 49, 60, 90};
uint16_t smartIntervalsSec[6] = {600, 90, 45, 30, 20, 15};
bool beaconOnFirstMove = true;
bool beaconBatteryVoltage = true;

// APRS beacon ayarlari Direct Flash A/B icerisindedir.
uint8_t positionMode = 1; // 0=FIXED, 1=SMART (default)
uint8_t fixedPositionMin = 5;
uint8_t statusIntervalMin = 15;  // 0=OFF, 15/30/60
uint8_t commentIntervalMin = 15; // 0=OFF, 1=EACH POS, 15/30/60=minutes
char commentText[63] = "TA1FM nrf52 Tracker";
char statusText[63] = "TA1FM LoRa APRS Tracker 433.775 MHz";
uint32_t lastStatusTxAt = 0, lastCommentTxAt = 0;
uint32_t lastPositionTxAt = 0, lastPositionAttemptAt = 0;
uint32_t lastWxAttemptAt = 0, lastStatusAttemptAt = 0;
uint32_t positionDueAt = 0, wxDueAt = 0, statusDueAt = 0;
bool firstPositionDone = false, lastPosWasParked = false;
bool startupStatusPending = false;
float sentCourse = NAN;
uint32_t lastSmartMotionSampleAt = 0;

bool validText(const char *s) {
  size_t n = strnlen(s, 63);
  if (n == 0 || n >= 63) return false;
  for (size_t i=0; i<n; ++i) {
    unsigned char c = (unsigned char)s[i];
    if (c < 32 || c > 126 || c == '|' || c == '~') return false;
  }
  return true;
}
// Direct Flash A/B kaydi: V0.9.14-V0.9.16 ile AYNI adresler, bicim ve CRC.
// LittleFS baslatilmaz; sadece dogrulanmis A/B kayitlari okunur.
// REBUILD1: No valid A/B record on first boot -> automatic default record.
// Existing valid A/B data is ALWAYS loaded without a startup write.
// Initializing a used/reflashed device can replace legacy data in these
// explicitly assigned settings pages; it NEVER erases the entire flash.
// nRF52840/S140: bootloader 0xF4000'de baslar; bu alan kart varyantina ozeldir.
static constexpr uint32_t DF_PAGE_BYTES = 4096UL;
static constexpr uint32_t DF_PAGE_A = 0xF2000UL;
static constexpr uint32_t DF_PAGE_B = 0xF3000UL;
static constexpr uint32_t DF_MAGIC = 0x54414644UL; // TAFD
static constexpr uint32_t DF_SCHEMA = 2UL;
static uint32_t directSeq = 0;
static uint32_t directSlot = 0;

// Plain data record, zero-initialized before snapshots to stabilize CRC.

static_assert(sizeof(DirectRecord) % 4 == 0, "DirectRecord must be word aligned");
static_assert(sizeof(DirectRecord) <= DF_PAGE_BYTES, "DirectRecord exceeds a flash page");
static_assert(sizeof(Ta1fmPresetRecord) % 4 == 0, "Preset record alignment");
static_assert(sizeof(Ta1fmBatteryRecord) % 4 == 0, "Battery record alignment");
static_assert(sizeof(DirectRecord)+sizeof(Ta1fmPresetRecord)+sizeof(Ta1fmBatteryRecord) <= DF_PAGE_BYTES,
              "Combined settings, presets and battery calibration exceed flash page");

bool validateCall(const char* input);

uint32_t directCrc(const void* data, size_t length) {
  const uint8_t* p = (const uint8_t*)data;
  uint32_t crc = 0xFFFFFFFFUL;
  for (size_t i=0;i<length;i++) {
    crc ^= p[i];
    for (uint8_t j=0;j<8;j++) crc=(crc>>1)^((crc&1U)?0xEDB88320UL:0);
  }
  return crc^0xFFFFFFFFUL;
}

static void ta1fmBatterySnapshot(Ta1fmBatteryRecord& r,uint32_t seq) {
  memset(&r,0,sizeof(r)); r.magic=TA1FM_BATTERY_MAGIC; r.seq=seq;
  r.factor=batteryFactor;
  r.crc=directCrc(&r,offsetof(Ta1fmBatteryRecord,crc));
}
static bool ta1fmBatteryRead(uint32_t addr,uint32_t seq,Ta1fmBatteryRecord& r) {
  if(addr!=DF_PAGE_A && addr!=DF_PAGE_B)return false;
  const uint32_t offset=sizeof(DirectRecord)+sizeof(Ta1fmPresetRecord);
  memcpy(&r,reinterpret_cast<const void*>(addr+offset),sizeof(r));
  return r.magic==TA1FM_BATTERY_MAGIC && r.seq==seq &&
         isfinite(r.factor) && r.factor>=1.0f && r.factor<=5.0f &&
         r.crc==directCrc(&r,offsetof(Ta1fmBatteryRecord,crc));
}


// Presets share the ALREADY USED two configuration flash pages: no new addresses.
// This add-on is optional: unreadable, old, or corrupt preset data never affects
// directValid() or the important station configuration.
static bool ta1fmPresetValidate(const char *to,const char *list,uint8_t* countOut) {
  if (!to || !list || to[11]!=0 || list[200]!=0) return false;
  if (to[0] && !validateCall(to)) return false;
  unsigned count=0, segment=0;
  const size_t length=strlen(list);
  if(length>200)return false;
  for(size_t i=0;i<length;i++) {
    const unsigned char c=(unsigned char)list[i];
    if(c=='|') {
      if(segment==0 || segment>62)return false;
      count++; segment=0;
    } else {
      if(c<32 || c>126 || c=='~' || c=='{' || c=='}')return false;
      segment++;
      if(segment>62)return false;
    }
  }
  if(segment)count++;
  else if(length)return false;
  if(count>TA1FM_PRESET_MAX_ITEMS)return false;
  if(countOut)*countOut=(uint8_t)count;
  return true;
}
static void ta1fmPresetSnapshot(Ta1fmPresetRecord& p,uint32_t seq) {
  memset(&p,0,sizeof(p));
  p.magic=TA1FM_PRESET_MAGIC;
  p.seq=seq;
  memcpy(p.to,ta1fmPresetTo,sizeof(p.to));
  memcpy(p.list,ta1fmPresetText,sizeof(p.list));
  p.reserved[0]=(uint8_t)(ta1fmBuzzerGPIO<0 ? 0 : ta1fmBuzzerGPIO+1);
  p.reserved[1]=(uint8_t)((ta1fmBuzzerEnabled?1:0)|(ta1fmOledMessageWake?2:0));
  p.reserved[2]=ta1fmOledMessageSeconds;
  p.crc=directCrc(&p,offsetof(Ta1fmPresetRecord,crc));
}
static bool ta1fmPresetRead(uint32_t addr,uint32_t seq,Ta1fmPresetRecord& p) {
  if(addr!=DF_PAGE_A && addr!=DF_PAGE_B)return false;
  memcpy(&p,reinterpret_cast<const void*>(addr+sizeof(DirectRecord)),sizeof(p));
  uint8_t count=0;
  const bool legacyFlags=(p.reserved[0]==0 && p.reserved[1]==0 && p.reserved[2]==0);
  const bool notifyOK=legacyFlags ||
      ((p.reserved[0]==0 || ta1fmBuzzerGPIOAllowed((int)p.reserved[0]-1)) &&
       (p.reserved[1]&~3U)==0 &&
       (p.reserved[2]==15 || p.reserved[2]==30 || p.reserved[2]==60) &&
       (!(p.reserved[1]&1U) || p.reserved[0]!=0));
  return p.magic==TA1FM_PRESET_MAGIC && p.seq==seq &&
         p.crc==directCrc(&p,offsetof(Ta1fmPresetRecord,crc)) &&
         notifyOK && ta1fmPresetValidate(p.to,p.list,&count);
}

void directSnapshot(DirectRecord& r) {
  memset(&r,0,sizeof(r));
  r.magic=DF_MAGIC; r.schema=DF_SCHEMA; r.seq=directSeq+1;
  strncpy(r.callsign,stationCall,sizeof(r.callsign)-1);
  r.display=oledType; r.utc=utcOffset; r.sleepMode=oledSleepMode;
  r.power=loraTxPowerDbm;
  r.autoMode=autoWxMode; r.wxMin=wxIntervalMin; r.parkMin=parkWaitMin;
  r.symbolTable=(char)positionSymbolTable; r.symbol=positionSymbol;
  r.positionMode=positionMode; r.fixedMin=fixedPositionMin;
  r.statusMin=statusIntervalMin; r.commentMin=commentIntervalMin;
  memcpy(r.intervals,smartIntervalsSec,sizeof(r.intervals));
  r.firstMotion=beaconOnFirstMove?1:0; r.battery=beaconBatteryVoltage?1:0;
  strncpy(r.comment,commentText,sizeof(r.comment)-1);
  strncpy(r.status,statusText,sizeof(r.status)-1);
  r.reserved[0] = loraChip; // 0: eski SX1268 kaydi; 2 veya 8: yeni secim
  r.reserved[1] = parkedSymbolTable;
  r.reserved[2] = (uint8_t)parkedSymbol;
  r.bleEnabled=bleEnabled ? 1:0;
  r.stationMode=stationMode;
  r.digiBeaconMin=digiBeaconMin;
  r.digiPath=digiPath;
  r.digiLatE5=digiLatE5;
  r.digiLonE5=digiLonE5;
  r.crc=directCrc(&r,offsetof(DirectRecord,crc));
  r.extCrc=directCrc(&r,offsetof(DirectRecord,extCrc));
}

bool directValid(uint32_t addr, DirectRecord& r) {
  if (addr != DF_PAGE_A && addr != DF_PAGE_B) return false;
  memcpy(&r,(const void*)addr,sizeof(r));
  if (r.magic!=DF_MAGIC || (r.schema!=1UL && r.schema!=DF_SCHEMA) || r.seq==0 ||
      r.crc!=directCrc(&r,offsetof(DirectRecord,crc))) return false;
  // Schema 1 is verified exclusively against the original CRC layout.
  if (r.schema==DF_SCHEMA && (r.extCrc!=directCrc(&r,offsetof(DirectRecord,extCrc)) ||
      r.bleEnabled>1 || r.stationMode>1 ||
      (r.digiBeaconMin!=10 && r.digiBeaconMin!=15 && r.digiBeaconMin!=30 && r.digiBeaconMin!=60) ||
      (r.digiPath!=1 && r.digiPath!=2) ||
      r.digiLatE5 < -9000000L || r.digiLatE5 > 9000000L ||
      r.digiLonE5 < -18000000L || r.digiLonE5 > 18000000L)) return false;
  if (r.display<1 || r.display>2 || (r.utc!=0 && r.utc!=3) ||
      r.sleepMode>6 || r.power<1 || r.power>22 || r.autoMode>2 ||
      r.wxMin>60 || r.parkMin>5 || r.positionMode>1 ||
      r.callsign[11]!='\0' || r.comment[62]!='\0' || r.status[62]!='\0' ||
      (r.reserved[0]!=0 && r.reserved[0]!=CHIP_SX1262 && r.reserved[0]!=CHIP_SX1268) ||
      (r.reserved[1] && r.reserved[1]!='/' && r.reserved[1]!='\\') ||
      (r.reserved[2] && (r.reserved[2]<'!' || r.reserved[2]>'~'))) return false;
  return true;
}

bool validateCall(const char *input);
bool directLoad() {
  DirectRecord a={},b={};
  bool va=directValid(DF_PAGE_A,a), vb=directValid(DF_PAGE_B,b);
  if (!va && !vb) return false;
  bool useB = vb && (!va || (int32_t)(b.seq-a.seq)>0);
  const DirectRecord& r = useB?b:a;
  directSeq=r.seq; directSlot=useB?DF_PAGE_B:DF_PAGE_A;
  directActive=true;
  strncpy(stationCall,r.callsign,sizeof(stationCall)-1);
  stationCall[sizeof(stationCall)-1]=0;
  callsignValid=validateCall(stationCall);
  if (!callsignValid) strcpy(stationCall,"NOCALL");
  // Eski kayitlarda reserved[0] sifir: daima SX1268 olarak yorumlanir.
  loraChip = (r.reserved[0] == CHIP_SX1262) ? CHIP_SX1262 : CHIP_SX1268;
  oledType=r.display; utcOffset=r.utc; oledSleepMode=r.sleepMode;
  loraTxPowerDbm=r.power;
  autoWxMode=r.autoMode; wxIntervalMin=r.wxMin; parkWaitMin=r.parkMin;
  positionSymbolTable=(uint8_t)r.symbolTable; positionSymbol=r.symbol;
  parkedSymbolTable = r.reserved[1] ? r.reserved[1] : '\\';
  parkedSymbol = r.reserved[2] ? (char)r.reserved[2] : 'P';
  positionMode=r.positionMode; fixedPositionMin=r.fixedMin;
  statusIntervalMin=r.statusMin; commentIntervalMin=r.commentMin;
  memcpy(smartIntervalsSec,r.intervals,sizeof(smartIntervalsSec));
  beaconOnFirstMove=r.firstMotion!=0; beaconBatteryVoltage=r.battery!=0;
  memcpy(commentText,r.comment,sizeof(commentText));
  memcpy(statusText,r.status,sizeof(statusText));
  // Schema 1 migration: don't flash-write automatically on boot.
  bleEnabled = (r.schema==1UL) ? true : (r.bleEnabled!=0);
  stationMode = (r.schema==1UL) ? 0 : r.stationMode;
  digiBeaconMin = (r.schema==1UL) ? 15 : r.digiBeaconMin;
  digiPath = (r.schema==1UL) ? 1 : r.digiPath;
  digiLatE5 = (r.schema==1UL) ? 0 : r.digiLatE5;
  digiLonE5 = (r.schema==1UL) ? 0 : r.digiLonE5;
  Ta1fmPresetRecord preset={};
  if(ta1fmPresetRead(directSlot,directSeq,preset)) {
    memcpy(ta1fmPresetTo,preset.to,sizeof(ta1fmPresetTo));
    memcpy(ta1fmPresetText,preset.list,sizeof(ta1fmPresetText));
    ta1fmPresetValidate(ta1fmPresetTo,ta1fmPresetText,&ta1fmPresetCount);
    const bool oldSettings=(preset.reserved[0]==0 &&
                            preset.reserved[1]==0 && preset.reserved[2]==0);
    ta1fmBuzzerGPIO=oldSettings || !preset.reserved[0]
       ? -1 : (int8_t)(preset.reserved[0]-1);
    ta1fmBuzzerEnabled=!oldSettings && ((preset.reserved[1]&1U)!=0);
    ta1fmOledMessageWake=oldSettings || ((preset.reserved[1]&2U)!=0);
    ta1fmOledMessageSeconds=oldSettings?30:preset.reserved[2];
    consoleOut.print("[PRESET] Restored count=");consoleOut.println(ta1fmPresetCount);
  } else {
    ta1fmPresetTo[0]=0;ta1fmPresetText[0]=0;ta1fmPresetCount=0;
    consoleOut.println("[PRESET] Optional extension empty/older - no change to normal settings");
  }
  // Older records have no battery extension; retain the original 1.73 default.
  batteryFactor=1.73f;
  Ta1fmBatteryRecord batteryRecord={};
  if(ta1fmBatteryRead(directSlot,directSeq,batteryRecord)) {
    batteryFactor=batteryRecord.factor;
    consoleOut.print("[BATTERY] Restored factor=");consoleOut.println(batteryFactor,4);
  } else {
    consoleOut.println("[BATTERY] No saved calibration; using default 1.73");
  }
  consoleOut.print("[DIRECT] Loaded A/B slot 0x");consoleOut.print(directSlot,HEX);
  consoleOut.print(" sequence=");consoleOut.println(directSeq);
  return true;
}

static DirectRecord factoryCfg;
static Ta1fmPresetRecord factoryPreset;
static bool writingDefaults=false;
// BK4 wire format is independent of flash padding, CRC, user slot and sequence.
// All integers are little-endian. Only the 38 user settings are transferable.
static uint8_t bkData[401];
static bool bkActive=false,bkBle=false,bkWriting=false;
static uint32_t bkSeq=0,bkCrc=0,bkAt=0;
static uint16_t bkUsed=0;
static uint8_t bkRadio=0,bkDisplay=0;
static void bkField(unsigned offset,void *field,unsigned count,bool decode){
  if(decode)memcpy(field,bkData+offset,count);
  else memcpy(bkData+offset,field,count);
}
static bool bkCodec(DirectRecord& r,Ta1fmPresetRecord& p,Ta1fmBatteryRecord& t,bool decode){
  int8_t gpio=(int8_t)(p.reserved[0]-1);
  uint8_t buzz=p.reserved[1]&1,wake=(p.reserved[1]>>1)&1;
  bkField(0,r.callsign,12,decode); // callsign
  bkField(12,&r.display,1,decode); // oledDriver
  bkField(13,&r.utc,1,decode); // utc
  bkField(14,&r.sleepMode,1,decode); // oledSleep
  bkField(15,&r.power,1,decode); // txPower
  bkField(16,&r.autoMode,1,decode); // auto
  bkField(17,&r.wxMin,1,decode); // wx
  bkField(18,&r.parkMin,1,decode); // parkMin
  bkField(19,&r.symbolTable,2,decode); // symbol
  bkField(21,&r.positionMode,1,decode); // positionMode
  bkField(22,&r.fixedMin,1,decode); // fixedMin
  bkField(23,&r.statusMin,1,decode); // statusMin
  bkField(24,&r.commentMin,1,decode); // commentMin
  bkField(25,&r.intervals[0],2,decode); // smart7
  bkField(27,&r.intervals[1],2,decode); // smart10
  bkField(29,&r.intervals[2],2,decode); // smart20
  bkField(31,&r.intervals[3],2,decode); // smart49
  bkField(33,&r.intervals[4],2,decode); // smart60
  bkField(35,&r.intervals[5],2,decode); // smart90
  bkField(37,&r.firstMotion,1,decode); // smartMotion
  bkField(38,&r.battery,1,decode); // beaconBattery
  bkField(39,r.comment,63,decode); // comment
  bkField(102,r.status,63,decode); // status
  bkField(165,&r.reserved[0],1,decode); // chip
  bkField(166,&r.reserved[1],2,decode); // parkSymbol
  bkField(168,&r.bleEnabled,1,decode); // bleEnabled
  bkField(169,&r.stationMode,1,decode); // stationMode
  bkField(170,&r.digiBeaconMin,1,decode); // digiBeaconMin
  bkField(171,&r.digiPath,1,decode); // digiPath
  bkField(172,&r.digiLatE5,4,decode); // digiLat
  bkField(176,&r.digiLonE5,4,decode); // digiLon
  bkField(180,p.to,12,decode); // presetTo
  bkField(192,p.list,201,decode); // presetList
  bkField(393,&gpio,1,decode); // buzzerGPIO
  bkField(394,&buzz,1,decode); // buzzerEnabled
  bkField(395,&wake,1,decode); // oledWake
  bkField(396,&p.reserved[2],1,decode); // oledSeconds
  bkField(397,&t.factor,4,decode); // batteryFactor

  if(gpio!=-1 && !ta1fmBuzzerGPIOAllowed(gpio))return false;
  if(buzz>1 || wake>1 || (buzz && gpio<0))return false;
  p.reserved[0]=(uint8_t)(gpio+1);p.reserved[1]=buzz|(wake<<1);
  return true;
}

bool directWrite() {
  if ((usbCommand || remoteCommand || nativeUsb || nativeBle) && !cmdApproved) return false;
  if (!directActive) {
    consoleOut.println("[DIRECT] Storage inactive; auto first-boot init may have failed");
    return false;
  }
  uint8_t countCheck=0;
  if(!ta1fmPresetValidate(ta1fmPresetTo,ta1fmPresetText,&countCheck)) {
    consoleOut.println("[PRESET] Invalid RAM preset list - flash write blocked");return false;
  }
  // Cross-check the expected flash geometry before ANY destructive operation.
  if (NRF_FICR->CODEPAGESIZE!=DF_PAGE_BYTES ||
      NRF_FICR->CODESIZE * NRF_FICR->CODEPAGESIZE != 0x100000UL ||
      (DF_PAGE_A+DF_PAGE_BYTES)!=DF_PAGE_B ||
      DF_PAGE_B+DF_PAGE_BYTES!=0xF4000UL) {
    consoleOut.println("[DIRECT] Flash geometry mismatch; write blocked");return false;
  }
  // Keep the exact legacy v2 bytes first; append an independently CRC'd
  // preset record to the same atomic A/B slot.
  struct Ta1fmFullRecord { DirectRecord cfg; Ta1fmPresetRecord preset; Ta1fmBatteryRecord battery; };
  Ta1fmFullRecord next={};directSnapshot(next.cfg);
  ta1fmPresetSnapshot(next.preset,next.cfg.seq);
  ta1fmBatterySnapshot(next.battery,next.cfg.seq);
  if(bkWriting){
    if(!cmdApproved || !bkActive || directSeq!=bkSeq || !bkCodec(next.cfg,next.preset,next.battery,true))return false;
    next.cfg.crc=directCrc(&next.cfg,offsetof(DirectRecord,crc));
    next.cfg.extCrc=directCrc(&next.cfg,offsetof(DirectRecord,extCrc));
    next.preset.crc=directCrc(&next.preset,offsetof(Ta1fmPresetRecord,crc));
    next.battery.crc=directCrc(&next.battery,offsetof(Ta1fmBatteryRecord,crc));
  } else if(writingDefaults){
    next.cfg=factoryCfg;
    next.cfg.seq=directSeq+1;
    next.cfg.crc=directCrc(&next.cfg,offsetof(DirectRecord,crc));
    next.cfg.extCrc=directCrc(&next.cfg,offsetof(DirectRecord,extCrc));
    next.preset=factoryPreset;
    next.preset.seq=next.cfg.seq;
    next.preset.crc=directCrc(&next.preset,offsetof(Ta1fmPresetRecord,crc));
    next.battery.factor=1.73f;
    next.battery.crc=directCrc(&next.battery,offsetof(Ta1fmBatteryRecord,crc));
  }
  uint32_t dest=(directSlot==DF_PAGE_A)?DF_PAGE_B:DF_PAGE_A;
  if (directSlot==0) dest=DF_PAGE_A;
  // Adafruit flash_nrf5x layer handles SoftDevice asynchronous writes,
  // flash page erasure, and cache flush. NEVER use direct NRF_NVMC here.
  int wrote=flash_nrf5x_write(dest,&next,sizeof(next));
  flash_nrf5x_flush();
  DirectRecord readback={};Ta1fmPresetRecord presetReadback={};Ta1fmBatteryRecord batteryReadback={};
  bool ok = wrote==(int)sizeof(next) && directValid(dest,readback) &&
            memcmp(&next.cfg,&readback,sizeof(next.cfg))==0 &&
            ta1fmPresetRead(dest,next.cfg.seq,presetReadback) &&
            memcmp(&next.preset,&presetReadback,sizeof(next.preset))==0 &&
            ta1fmBatteryRead(dest,next.cfg.seq,batteryReadback) &&
            memcmp(&next.battery,&batteryReadback,sizeof(next.battery))==0;
  if (!ok) {
    consoleOut.println("[DIRECT] VERIFY FAILED; old slot retained");return false;
  }
  directSlot=dest; directSeq=next.cfg.seq;
  consoleOut.print("[DIRECT] SAVED slot 0x");consoleOut.print(dest,HEX);
  consoleOut.print(" seq=");consoleOut.println(directSeq);
  return true;
}

void directInfo() {
  DirectRecord a={},b={};
  consoleOut.print("[DIRECT] mode="); consoleOut.println(directActive?"ACTIVE":"NOT INITIALIZED");
  consoleOut.print("[DIRECT] slot A 0xF2000 valid=");consoleOut.println(directValid(DF_PAGE_A,a));
  consoleOut.print("[DIRECT] slot B 0xF3000 valid=");consoleOut.println(directValid(DF_PAGE_B,b));
  consoleOut.print("[DIRECT] seq=");consoleOut.println(directSeq);
  consoleOut.print("[DIRECT] chip=");consoleOut.println(loraChipName());
  consoleOut.print("[BATTERY] factor=");consoleOut.println(batteryFactor,4);
  consoleOut.print("[V23] mode=");consoleOut.print(stationMode?"DIGI":"TRACKER");
  consoleOut.print(" BLE=");consoleOut.print(bleEnabled?"ON":"OFF");
  consoleOut.print(" DIGImin=");consoleOut.print(digiBeaconMin);
  consoleOut.print(" PATH=");consoleOut.print(digiPath);
  consoleOut.print(" LAT=");consoleOut.print(digiLatE5/100000.0,5);
  consoleOut.print(" LON=");consoleOut.println(digiLonE5/100000.0,5);
  consoleOut.println("[DIRECT] Direct Flash only; first boot initializes settings automatically");
  consoleOut.print("[PRESET] to=");consoleOut.print(ta1fmPresetTo[0]?ta1fmPresetTo:"-");
  consoleOut.print(" count=");consoleOut.println(ta1fmPresetCount);
}

// Smart beacon ayarlari Direct Flash A/B kaydindadir.
bool validSmartIntervals(const uint16_t *values) {
  if (values[0] < 15 || values[0] > 3600) return false;
  for (uint8_t i=1; i<6; ++i) {
    if (values[i] < 10 || values[i] > 3600 || values[i] > values[i-1]) return false;
  }
  return true;
}
bool saveSmartSettings() {
  return directWrite();
}

uint32_t smartRateMs(float speed) {
  if (!isfinite(speed) || speed<=SMART_SPEED_KMH[0])
    return (uint32_t)smartIntervalsSec[0]*1000UL;
  for (uint8_t i=1; i<6; ++i) {
    if (speed<=SMART_SPEED_KMH[i]) {
      const float portion=(speed-SMART_SPEED_KMH[i-1]) /
                          (float)(SMART_SPEED_KMH[i]-SMART_SPEED_KMH[i-1]);
      const float seconds=smartIntervalsSec[i-1] +
                      (smartIntervalsSec[i]-smartIntervalsSec[i-1])*portion;
      return (uint32_t)(seconds*1000.0f+0.5f);
    }
  }
  return (uint32_t)smartIntervalsSec[5]*1000UL;
}
// TX gucu Direct Flash A/B kaydindan okunur ve ayni kayda yazilir.
bool validTxPower(int val) {
  return val >= 1 && val <= 22;
}
bool saveTxPower() {
  return directWrite();
}

void changeTxPower(int8_t desired) {
  if (!validTxPower(desired)) { consoleOut.println("Usage: power 1..22"); return; }
  if (!loraReady) { consoleOut.println("[TXPOWER] Radio not ready; no change"); return; }
  if (desired == loraTxPowerDbm) {
    consoleOut.print("[TXPOWER] already "); consoleOut.print(loraTxPowerDbm); consoleOut.println(" dBm"); return;
  }
  const int8_t previous = loraTxPowerDbm;
  radio->standby();
  const int16_t result = ta1fmRfTestSetOutputPower(desired);
  if (result != RADIOLIB_ERR_NONE) {
    consoleOut.print("[TXPOWER] Radio rejected level, error "); consoleOut.println(result);
    radio->startReceive();
    return;
  }
  const int16_t rxResult = radio->startReceive();
  if (rxResult != RADIOLIB_ERR_NONE) {
    consoleOut.print("[TXPOWER] RX restore failed: "); consoleOut.println(rxResult);
    radio->standby(); ta1fmRfTestSetOutputPower(previous);
    loraReady = radio->startReceive() == RADIOLIB_ERR_NONE;
    return;
  }
  loraRxFlag = false;
  loraTxPowerDbm = desired;
  if (!saveTxPower()) {
    consoleOut.println("[TXPOWER] SAVE FAILED; restoring previous power");
    radio->standby(); ta1fmRfTestSetOutputPower(previous);
    loraReady = radio->startReceive() == RADIOLIB_ERR_NONE;
    loraTxPowerDbm = previous;
    return;
  }
  consoleOut.print("[TXPOWER] saved: "); consoleOut.print(loraTxPowerDbm); consoleOut.println(" dBm");
}

bool saveBeaconSettings() {
  return directWrite();
}

bool saveAutoSettings() {
  return directWrite();
}

void resetAutoTimers() {
  autoEnabledAt = millis();
  lastAutoAttemptAt = 0;
  lastAutoPosAt = 0;
  lastAutoWxAt = 0;
  lastPositionTxAt = 0;
  lastStatusTxAt = 0;
  lastCommentTxAt = 0;
  positionDueAt = 0;
  firstPositionDone = false;
  startupStatusPending = false;
  lastPosWasParked = false;
  sentCourse = NAN;
  wxDueAt = wxIntervalMin ? autoEnabledAt + (uint32_t)wxIntervalMin*60000UL : 0;
  statusDueAt = statusIntervalMin ? autoEnabledAt + (uint32_t)statusIntervalMin*60000UL : 0;
  lastPositionAttemptAt = lastWxAttemptAt = lastStatusAttemptAt = 0;
  lastMotionSeenAt = 0;
  lastMotionSampleAt = 0;
  movingSamples = 0;
  movingConfirmed = false;
  parkedConfirmed = false;
}
const char *modeName(uint8_t m) {
  return m == 0 ? "OFF" : "ON";
}
const char *symbolName(uint8_t i) {
  if (i == 0) return "CAR />";
  if (i == 1) return "MOTORCYCLE /<";
  return "WALKER /[";
}
uint8_t symbolIndex() {
  if (positionSymbolTable == '/' && positionSymbol == '<') return 1;
  if (positionSymbolTable == '/' && positionSymbol == '[') return 2;
  return 0; // A custom/legacy symbol is never overwritten until the user saves.
}
void selectSymbol(uint8_t i) {
  positionSymbolTable = '/';
  positionSymbol = (i == 1) ? '<' : ((i == 2) ? '[' : '>');
}

// Only touches the two existing settings pages. If a page is already
// erased, prefer it so unknown old data in the other page is not overwritten.
// If neither contains a valid record and neither is empty, initialize slot A
// (the user is deliberately installing this firmware on that device).
// No record migration, bulk erase, or new filesystem is attempted.
static bool ta1fmDirectPageErased(uint32_t addr) {
  if (addr != DF_PAGE_A && addr != DF_PAGE_B) return false;
  const uint8_t* p = reinterpret_cast<const uint8_t*>(addr);
  for (uint32_t i=0; i<DF_PAGE_BYTES; ++i) if(p[i]!=0xFF) return false;
  return true;
}

void loadConfig() {
  // Sadece A/B Direct Flash kaydi kullanilir; dosya sistemi HIC acilmaz.
  configStorageOK = directLoad();
  if (configStorageOK) {
    consoleOut.println("[DIRECT] A/B READY; existing settings preserved (NO WRITE)");
    return;
  }
  // On a fresh install, only prepare RAM here: Adafruit's flash driver uses
  // sd_flash_write/erase, so the actual flash write MUST happen AFTER
  // bleStart() enables the SoftDevice (even if BLE advertising is disabled).
  callsignValid=false;
  strcpy(stationCall,"NOCALL");
  // V1.3 BETA1: first install defaults to SX1268; directLoad() above
  // always preserves a valid previously saved SX1262 or SX1268 selection.
  loraChip=CHIP_SX1268;
  consoleOut.println("[DIRECT] FIRST BOOT: no valid A/B settings; init after BLE stack start");
  consoleOut.println("[DIRECT] NOCALL: APRS transmit remains disabled until configured");
}

void ta1fmFirstBootAutoInit() {
  if(configStorageOK || directActive) return; // never write on a normal boot
  // Prefer an erased page; otherwise the dedicated A settings page will be
  // rewritten. This intentionally replaces obsolete contents in the config
  // storage region, NOT firmware/SoftDevice/bootloader areas.
  const bool aErased=ta1fmDirectPageErased(DF_PAGE_A);
  const bool bErased=ta1fmDirectPageErased(DF_PAGE_B);
  directSeq=0;
  directSlot=(!aErased && bErased) ? DF_PAGE_A : 0;
  consoleOut.print("[DIRECT] AUTO INIT target=0x");
  consoleOut.println(directSlot==DF_PAGE_A ? DF_PAGE_B : DF_PAGE_A,HEX);
  directActive=true;
  if (directWrite()) {
    configStorageOK=true;
    consoleOut.println("[DIRECT] AUTO INIT OK; configure your callsign and settings via BLE/USB");
  } else {
    directActive=false;
    directSlot=0;
    configStorageOK=false;
    consoleOut.println("[DIRECT] AUTO INIT FAILED; NO CONFIG WRITE, TX DISABLED");
  }
}

bool saveConfig() {
  const bool ok = directWrite();
  consoleOut.println(ok ? "Config saved" : "Config save FAILED");
  return ok;
}

bool saveSleepMode() {
  const bool ok = directWrite();
  consoleOut.println(ok ? "[OLED] sleep saved" : "[OLED] sleep save FAILED");
  return ok;
}

void oledPower(bool on) {
  if (!oledReady) return;
  if (oledType == 1) sh.oled_command(on ? SH110X_DISPLAYON : SH110X_DISPLAYOFF);
  else ss.ssd1306_command(on ? SSD1306_DISPLAYON : SSD1306_DISPLAYOFF);
  oledSleeping = !on;
}
void wakeOled() {
  oledLastWakeAt = millis();
  if (oledSleeping) oledPower(true);
}
void ta1fmOledNoticePoll(uint32_t now) {
  if(!ta1fmOledNoticeActive || (int32_t)(now-ta1fmOledNoticeUntil)<0) return;
  const bool restore=ta1fmOledNoticeWasSleeping;
  ta1fmOledNoticeActive=false;
  ta1fmOledNoticeWasSleeping=false;
  if(restore && page==PAGE_MAIN && oledReady)oledPower(false);
}
void pollOledStandby(uint32_t now) {
  if(ta1fmOledNoticeActive)return; // Show incoming message for the chosen time.
  if (!oledReady || oledSleeping || page != PAGE_MAIN || oledSleepMode == 0) return;
  const uint32_t waitMs = oledSleepMode == 1 ? 15000UL : OLED_SLEEP_TIMES[oledSleepMode];
  if (now - oledLastWakeAt >= waitMs) oledPower(false);
}
void showMessage(const char *txt, uint32_t duration = 1600);
bool gpsFix();
// Cagri isareti Direct Flash A/B kaydinda saklanir. NOCALL ile RF TX yok.
// Plain APRS/AX.25 callsign portion 1-6 ASCII alphanumeric, optional SSID 0..15.
// Rejects blanks, punctuation and malformed SSID; in particular NOCALL.
bool validateCall(const char *input) {
  if (!input) return false;
  const size_t len = strlen(input);
  if (len < 3 || len > 9 || strcmp(input, "NOCALL") == 0) return false;
  size_t baseLen = 0;
  while (input[baseLen] && input[baseLen] != '-') {
    const char c = input[baseLen];
    if (!((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9'))) return false;
    if (++baseLen > 6) return false;
  }
  if (baseLen < 3) return false;
  if (!input[baseLen]) return true;
  const char *ssid = input + baseLen + 1;
  if (!ssid[0] || strlen(ssid) > 2) return false;
  if (ssid[0] < '0' || ssid[0] > '9') return false;
  if (ssid[1] && (ssid[1] < '0' || ssid[1] > '9')) return false;
  if (ssid[1] && ssid[2]) return false;
  const int val = atoi(ssid);
  if (val > 15 || (ssid[0] == '0' && ssid[1])) return false;
  return true;
}

// ---------------------------------------------------------------------------
// TA1FM V0.9.25 BETA-2: APRS message RX, OLED inbox, USB injection.
// No message RF TX, no auto ACK, no Direct Flash layout changes.
// APRS format: :ADDRESSEE:TEXT{ID (ADDRESSEE is exactly 9 padded characters).
// ---------------------------------------------------------------------------
static const uint32_t TA1FM_MSG_DUP_WINDOW = 1800000UL;
static Ta1fmMessage ta1fmInbox[TA1FM_MSG_CAPACITY] = {};
static uint8_t ta1fmInboxCount = 0, ta1fmInboxNext = 0;
static uint32_t ta1fmMsgRxCount = 0, ta1fmMsgDupes = 0;
static uint32_t ta1fmMsgBad = 0, ta1fmMsgOther = 0;
// OLED 3-message inbox; flash journal is independent of the existing DirectRecord schema.
static uint8_t ta1fmInboxView = 0;
static uint8_t ta1fmUnread = 0;
static char ta1fmLastMsgFrom[12] = "---";

// Message inbox is RAM only. No reserved flash pages, writes, or scans.

void ta1fmMessageRX(const uint8_t* frame, size_t length, bool simulated) {
  if (stationMode != 0 || !callsignValid || !frame || length < 3 || length > 255 ||
      memcmp(frame, APRS_HEADER, sizeof(APRS_HEADER)) != 0) return;
  size_t n = length - sizeof(APRS_HEADER);
  char pkt[256] = {};
  for (size_t i=0; i<n; ++i) {
    uint8_t c = frame[sizeof(APRS_HEADER)+i];
    if (c < 32 || c > 126) return;
    pkt[i] = (char)c;
  }
  const char* gt = strchr(pkt, '>');
  const char* colon = strchr(pkt, ':');
  if (!gt || !colon || gt == pkt || gt > colon || colon[1] != ':') return;
  const char* info = colon+1;
  if (strlen(info)<11 || info[10]!=':') { ++ta1fmMsgBad; return; }

  size_t fromLen = (size_t)(gt-pkt);
  if (fromLen<3 || fromLen>9) { ++ta1fmMsgBad; return; }
  char from[12]={};
  memcpy(from,pkt,fromLen);
  for(size_t i=0;i<fromLen;i++)from[i]=(char)toupper((unsigned char)from[i]);
  if (!validateCall(from)) { ++ta1fmMsgBad; return; }
  // Ignore our own frames heard again through a digipeater (including PARM/UNIT/EQNS).
  // This prevents self-telemetry definitions from generating a false inbox alert.
  if (!simulated && !strcmp(from,stationCall)) { ++ta1fmMsgOther; return; }

  char to[12]={};
  memcpy(to,info+1,9);
  size_t toLen=9;
  while (toLen && to[toLen-1]==' ')to[--toLen]=0;
  for(size_t i=0;i<toLen;i++)to[i]=(char)toupper((unsigned char)to[i]);
  if (!validateCall(to)) { ++ta1fmMsgBad; return; }
  if (strcmp(to,stationCall)) { ++ta1fmMsgOther; return; }

  const char* raw=info+11;
  const char* brace=strchr(raw,'{');
  size_t textLen=brace?(size_t)(brace-raw):strlen(raw);
  if (!textLen || textLen>67) { ++ta1fmMsgBad; return; }
  char id[6]={};
  if (brace) {
    size_t idLen=strlen(brace+1);
    if (idLen<1 || idLen>5) { ++ta1fmMsgBad; return; }
    for(size_t i=0;i<idLen;i++)
      if (!isalnum((unsigned char)brace[1+i])) { ++ta1fmMsgBad; return; }
    memcpy(id,brace+1,idLen);
  }
  for(size_t i=0;i<textLen;i++)
    if (raw[i]=='{' || raw[i]=='|' || raw[i]=='~') { ++ta1fmMsgBad; return; }
  char text[68]={};
  memcpy(text,raw,textLen);

  // ACK/REJ are APRS protocol controls, not user messages. An ACK is
  // accepted only from the EXACT addressee of our most recently sent message.
  if (!brace && textLen>=4 && textLen<=8 &&
      (!strncmp(text,"ack",3) || !strncmp(text,"rej",3))) {
    bool control=true;
    for(size_t i=3;i<textLen;i++)
      if(!isalnum((unsigned char)text[i]))control=false;
    if(control){
      ta1fmOnAckFrame(from,text,simulated);
      return;
    }
  }
  // Incoming numbered messages require an ACK, including retransmitted
  // duplicates. Simulation MUST NEVER cause an RF ACK to be transmitted.
  if(id[0] && !simulated && strcmp(from,stationCall)!=0)
    ta1fmQueueAutoAck(from,id);
  uint32_t now=millis();
  if (id[0])for(uint8_t i=0;i<ta1fmInboxCount;i++){
    const Ta1fmMessage& old=ta1fmInbox[i];
    if (!strcmp(old.from,from) && !strcmp(old.id,id) &&
        !strcmp(old.text,text) && (uint32_t)(now-old.at)<TA1FM_MSG_DUP_WINDOW) {
      ++ta1fmMsgDupes;
      consoleOut.print("[APRS MSG DUP] ");consoleOut.print(from);
      consoleOut.print(" ID=");consoleOut.println(id);
      return;
    }
  }
  Ta1fmMessage& m=ta1fmInbox[ta1fmInboxNext];
  memset(&m,0,sizeof(m));
  strncpy(m.from,from,sizeof(m.from)-1);
  strncpy(m.to,to,sizeof(m.to)-1);
  strncpy(m.text,text,sizeof(m.text)-1);
  strncpy(m.id,id,sizeof(m.id)-1);
  m.at=now;m.simulated=simulated;
  ta1fmInboxNext=(uint8_t)((ta1fmInboxNext+1)%TA1FM_MSG_CAPACITY);
  if(ta1fmInboxCount<TA1FM_MSG_CAPACITY)++ta1fmInboxCount;
  ++ta1fmMsgRxCount;
  if (ta1fmUnread < TA1FM_MSG_CAPACITY) ++ta1fmUnread;
  strncpy(ta1fmLastMsgFrom, from, sizeof(ta1fmLastMsgFrom)-1);
  ta1fmLastMsgFrom[sizeof(ta1fmLastMsgFrom)-1] = 0;
  // Real addressed messages wake OLED even from ALWAYS OFF. Simulated test
  // messages update inbox only; no buzzer, RF or unsolicited wake.
  if(!simulated)ta1fmOledNotifyIncoming();
  bleMessageNotifyRx();
  if(!simulated) ta1fmBuzzerNewMessage();
  consoleOut.println(simulated?"[APRS MSG TEST] ACCEPTED - NO RF TX":
                           "[APRS MSG RX] NEW MESSAGE");
  consoleOut.print("[APRS MSG] FROM : ");consoleOut.println(from);
  consoleOut.print("[APRS MSG] TO   : ");consoleOut.println(to);
  consoleOut.print("[APRS MSG] TEXT : ");consoleOut.println(text);
  consoleOut.print("[APRS MSG] ID   : ");consoleOut.println(id[0]?id:"(none)");
  if(id[0] && simulated)consoleOut.println("[APRS MSG TEST] SIMULATION - AUTO ACK NOT TRANSMITTED");
}
void ta1fmMessageClearInbox() {
  memset(ta1fmInbox, 0, sizeof(ta1fmInbox));
  ta1fmInboxCount=0;
  ta1fmInboxNext=0;
  ta1fmInboxView=0;
  ta1fmUnread=0;
  ta1fmLastMsgFrom[0]='-';
  ta1fmLastMsgFrom[1]='-';
  ta1fmLastMsgFrom[2]='-';
  ta1fmLastMsgFrom[3]=0;
  consoleOut.println("[APRS MSG] RAM CLEARED");
}
void ta1fmMessageList(){
  consoleOut.print("[APRS MSG] INBOX ");consoleOut.print(ta1fmInboxCount);
  consoleOut.print("/");consoleOut.println(TA1FM_MSG_CAPACITY);
  for(uint8_t i=0;i<ta1fmInboxCount;i++){
    uint8_t j=(uint8_t)((ta1fmInboxNext+TA1FM_MSG_CAPACITY-1-i)%TA1FM_MSG_CAPACITY);
    const Ta1fmMessage& m=ta1fmInbox[j];
    consoleOut.print("[MSG ");consoleOut.print(i+1);consoleOut.print("] ");
    if(m.simulated)consoleOut.print("(SIM) ");
    consoleOut.print(m.from);consoleOut.print(" -> ");consoleOut.print(m.to);
    consoleOut.print(" ID=");consoleOut.print(m.id[0]?m.id:"-");
    consoleOut.print(" TIME+");consoleOut.print(m.at/1000UL);
    consoleOut.print("s TEXT=");consoleOut.println(m.text);
  }
  if(!ta1fmInboxCount)consoleOut.println("[APRS MSG] EMPTY");
}

// ---------------------------------------------------------------------------
// TA1FM V0.9.25 BETA-5: ACK-RELIABLE APRS RF MESSAGES, USB only for sending.
// RX: auto-ACK addressed numbered messages, including duplicates.
// TX: 4-character numerical message ID; 3 TOTAL attempts max, 60 sec wait.
// Auto ACK jobs have higher RF TX priority than outgoing or auto beacons.
// Unnumbered messages are still accepted, but can't be acknowledged.
// Simulated packets NEVER trigger RF ACK or falsely mark actual delivery.
// All state RAM-only, no EEPROM/Direct Flash changes, BLE writes untouched.
// ---------------------------------------------------------------------------
enum Ta1fmTxState {
  TA1FM_TX_NONE, TA1FM_TX_QUEUED, TA1FM_TX_WAIT_ACK, TA1FM_TX_ACK_RECEIVED,
  TA1FM_TX_REJECTED, TA1FM_TX_RADIO_ERROR, TA1FM_TX_TIMEOUT, TA1FM_TX_CANCELLED
};
static Ta1fmTxState ta1fmMsgTxState=TA1FM_TX_NONE;
static char ta1fmMsgTxPacket[155]={};
static char ta1fmMsgTxTo[12]={};
static char ta1fmMsgTxId[6]={};
static uint16_t ta1fmMsgTxLen=0;
static uint16_t ta1fmMsgTxNextId=1;  // RAM-only, resets on power-on
static uint8_t ta1fmMsgTxAttempts=0;
static uint32_t ta1fmMsgTxQueuedAt=0;
static uint32_t ta1fmMsgTxLastAt=0;
static uint32_t ta1fmMsgTxCount=0;
static int16_t ta1fmMsgTxLastError=0;
static uint32_t ta1fmAckNoticeUntil=0;
static const uint8_t TA1FM_MAX_MSG_TX_ATTEMPTS=3; // hard safety cap
static uint8_t ta1fmMsgTxMaxAttempts=1; // per-message, default NO retry
static const uint32_t TA1FM_MSG_TX_TTL_MS=30000UL;
static const uint32_t TA1FM_ACK_WAIT_MS=60000UL;

// 4 awaiting auto-ACK frames; no unbounded RF reply queue.
static const uint8_t TA1FM_AUTO_ACK_SLOTS=4;
struct Ta1fmAutoAck {
  bool used;
  char to[12];
  char id[6];
  uint32_t addedAt;
};
static Ta1fmAutoAck ta1fmAutoAckJobs[TA1FM_AUTO_ACK_SLOTS]={};
static uint32_t ta1fmAutoAckOk=0, ta1fmAutoAckFailed=0;
static uint32_t ta1fmAutoAckDropped=0;

bool ta1fmHasPendingAutoAck(){
  for(uint8_t i=0;i<TA1FM_AUTO_ACK_SLOTS;i++)
    if(ta1fmAutoAckJobs[i].used)return true;
  return false;
}
bool ta1fmMsgTxIsQueued(){return ta1fmMsgTxState==TA1FM_TX_QUEUED;}
const char* ta1fmMsgTxStateName(){
  switch(ta1fmMsgTxState){
    case TA1FM_TX_QUEUED:return "QUEUED";
    case TA1FM_TX_WAIT_ACK:return "WAIT_ACK";
    case TA1FM_TX_ACK_RECEIVED:return "ACK_RECEIVED";
    case TA1FM_TX_REJECTED:return "REJECTED";
    case TA1FM_TX_RADIO_ERROR:return "TX_RADIO_ERROR";
    case TA1FM_TX_TIMEOUT:return "ACK_TIMEOUT";
    case TA1FM_TX_CANCELLED:return "CANCELLED";
    default:return "NONE";
  }
}
void ta1fmMsgTxStatus(){
  consoleOut.print("[APRS MSG TX] STATE=");consoleOut.print(ta1fmMsgTxStateName());
  consoleOut.print(" TO=");consoleOut.print(ta1fmMsgTxTo[0]?ta1fmMsgTxTo:"-");
  consoleOut.print(" ID=");consoleOut.print(ta1fmMsgTxId[0]?ta1fmMsgTxId:"-");
  consoleOut.print(" ATTEMPTS=");consoleOut.print(ta1fmMsgTxAttempts);
  consoleOut.print("/");consoleOut.print(ta1fmMsgTxMaxAttempts);
  consoleOut.print(" SENT_COUNT=");consoleOut.print(ta1fmMsgTxCount);
  consoleOut.print(" LAST_RADIO_CODE=");consoleOut.println(ta1fmMsgTxLastError);
  consoleOut.print("[APRS MSG ACK] RF_ACK_OK=");consoleOut.print(ta1fmAutoAckOk);
  consoleOut.print(" TX_ERRORS=");consoleOut.print(ta1fmAutoAckFailed);
  consoleOut.print(" QUEUE_DROPPED=");consoleOut.println(ta1fmAutoAckDropped);
  if(ta1fmMsgTxState==TA1FM_TX_ACK_RECEIVED)
    consoleOut.println("[APRS MSG TX] RF ACK confirmed by recipient station (not read by a person)");
}
void ta1fmQueueAutoAck(const char* source,const char* messageId){
  if(!source || !messageId || !*messageId || !callsignValid ||
     stationMode!=0 || !validateCall(source))return;
  for(uint8_t i=0;i<TA1FM_AUTO_ACK_SLOTS;i++)
    if(ta1fmAutoAckJobs[i].used &&
        !strcmp(ta1fmAutoAckJobs[i].to,source) &&
        !strcmp(ta1fmAutoAckJobs[i].id,messageId))return;
  for(uint8_t i=0;i<TA1FM_AUTO_ACK_SLOTS;i++)
    if(!ta1fmAutoAckJobs[i].used){
      Ta1fmAutoAck& job=ta1fmAutoAckJobs[i];
      memset(&job,0,sizeof(job));
      strncpy(job.to,source,sizeof(job.to)-1);
      strncpy(job.id,messageId,sizeof(job.id)-1);
      job.addedAt=millis();
      job.used=true;
      consoleOut.print("[APRS ACK] QUEUED TO=");consoleOut.print(job.to);
      consoleOut.print(" ID=");consoleOut.println(job.id);
      return;
    }
  ++ta1fmAutoAckDropped;
  consoleOut.println("[APRS ACK] QUEUE FULL; unable to acknowledge this packet");
}
void ta1fmOnAckFrame(const char* from,const char* ackText,bool simulated){
  consoleOut.print(simulated?"[APRS ACK SIM] ":"[APRS ACK RF] ");
  consoleOut.print(from);consoleOut.print(" ");consoleOut.println(ackText);
  if(simulated){
    consoleOut.println("[APRS ACK SIM] NOT MARKED DELIVERED - simulated packet");
    return;
  }
  if(ta1fmMsgTxState!=TA1FM_TX_WAIT_ACK &&
     !(ta1fmMsgTxState==TA1FM_TX_QUEUED && ta1fmMsgTxAttempts>0))return;
  if(!ta1fmMsgTxId[0] || strcmp(ta1fmMsgTxTo,from) ||
     strcmp(ta1fmMsgTxId,ackText+3)) {
    consoleOut.println("[APRS ACK] Ignored: recipient/ID does not match active outgoing message");
    return;
  }
  const bool positive=!strncmp(ackText,"ack",3);
  ta1fmMsgTxState=positive?TA1FM_TX_ACK_RECEIVED:TA1FM_TX_REJECTED;
  ta1fmMsgTxLen=0;
  ta1fmAckNoticeUntil=millis()+5000UL;
  consoleOut.println(positive?
    "[APRS MSG TX] ACK RECEIVED - RF receipt confirmed (NOT human-read)":
    "[APRS MSG TX] REJECTED by remote station");
  if(page==PAGE_MAIN && oledSleepMode!=1)wakeOled();
}
bool ta1fmMsgTxBuild(const char* input,bool queueIt,uint8_t maxAttempts){
  if(maxAttempts<1 || maxAttempts>TA1FM_MAX_MSG_TX_ATTEMPTS)return false;
  if(!callsignValid || !validateCall(stationCall)){
    consoleOut.println("[APRS MSG TX] BLOCKED - SET VALID LOCAL CALLSIGN");return false;
  }
  if(stationMode!=0){
    consoleOut.println("[APRS MSG TX] BLOCKED - TRACKER MODE ONLY");return false;
  }
  if(!input || !*input){
    consoleOut.println("[APRS MSG TX] Usage: msg preview TA1FM-10 SELAM KANKA");
    consoleOut.println("[APRS MSG TX] Usage: msg send TA1FM-10 SELAM KANKA");
    return false;
  }
  const char* space=strchr(input,' ');
  if(!space || space==input || !space[1]){
    consoleOut.println("[APRS MSG TX] Expected CALL-SSID + space + TEXT");return false;
  }
  const size_t targetLen=(size_t)(space-input);
  if(targetLen>9){consoleOut.println("[APRS MSG TX] Target too long");return false;}
  char destination[12]={};
  memcpy(destination,input,targetLen);
  if(!validateCall(destination)){
    consoleOut.println("[APRS MSG TX] INVALID TARGET (UPPERCASE CALL-SSID)");return false;
  }
  if(!strcmp(destination,stationCall)){
    consoleOut.println("[APRS MSG TX] Target is our own call - use another station");return false;
  }
  const char* msg=space+1;
  const size_t length=strlen(msg);
  // Standard APRS message text field is limited to 67 characters INCLUDING
  // the {NNNN identifier (5 bytes). Hence 62 printable user chars maximum.
  if(length==0 || length>62){
    consoleOut.println("[APRS MSG TX] Message text length 1..62 ASCII (ID uses 5 chars)");return false;
  }
  for(size_t i=0;i<length;i++){
    const unsigned char ch=(unsigned char)msg[i];
    if(ch<32 || ch>126 || ch=='|' || ch=='~' || ch=='{'){
      consoleOut.println("[APRS MSG TX] Printable ASCII only, no | ~ {");return false;
    }
  }
  if(queueIt && (ta1fmMsgTxState==TA1FM_TX_QUEUED ||
     ta1fmMsgTxState==TA1FM_TX_WAIT_ACK)){
    consoleOut.println("[APRS MSG TX] BUSY - use msg status / msg cancel");return false;
  }
  const uint16_t idNum=ta1fmMsgTxNextId;
  char id[6]={};
  snprintf(id,sizeof(id),"%04u",(unsigned int)idNum);
  char packet[155]={};
  const int n=snprintf(packet,sizeof(packet),
       "%s>APZTFM,WIDE1-1::%-9s:%s{%s",stationCall,destination,msg,id);
  if(n<1 || n>=(int)sizeof(packet) || n>249){
    consoleOut.println("[APRS MSG TX] Encoded frame too long");return false;
  }
  consoleOut.print("[APRS MSG TX] FRAME: ");consoleOut.println(packet);
  if(!queueIt){
    consoleOut.println("[APRS MSG TX] PREVIEW ONLY - NO RF TX; ID reserved on SEND");
    return true;
  }
  if(!loraReady || !radio){
    consoleOut.println("[APRS MSG TX] BLOCKED - RADIO NOT READY");return false;
  }
  memset(ta1fmMsgTxPacket,0,sizeof(ta1fmMsgTxPacket));
  memcpy(ta1fmMsgTxPacket,packet,(size_t)n);
  ta1fmMsgTxLen=(uint16_t)n;
  strncpy(ta1fmMsgTxTo,destination,sizeof(ta1fmMsgTxTo)-1);
  ta1fmMsgTxTo[sizeof(ta1fmMsgTxTo)-1]=0;
  strncpy(ta1fmMsgTxId,id,sizeof(ta1fmMsgTxId)-1);
  ta1fmMsgTxNextId=(uint16_t)((idNum%9999U)+1U);
  ta1fmMsgTxAttempts=0;
  ta1fmMsgTxMaxAttempts=maxAttempts;
  ta1fmMsgTxLastAt=0;
  ta1fmMsgTxQueuedAt=millis();
  ta1fmMsgTxState=TA1FM_TX_QUEUED;
  ta1fmMsgTxLastError=0;
  consoleOut.print("[APRS MSG TX] QUEUED, ACK REQUESTED; MAX ");consoleOut.print(ta1fmMsgTxMaxAttempts);consoleOut.println(" TOTAL RF ATTEMPTS");
  return true;
}

bool ta1fmPresetGet(uint8_t index,char* out,size_t outSize) {
  if(!out || outSize<2 || index>=ta1fmPresetCount)return false;
  const char* begin=ta1fmPresetText;
  for(uint8_t i=0;i<index;i++) {
    begin=strchr(begin,'|');if(!begin)return false;begin++;
  }
  const char* end=strchr(begin,'|');
  const size_t n=end?(size_t)(end-begin):strlen(begin);
  if(n==0 || n>=outSize || n>62)return false;
  memcpy(out,begin,n);out[n]=0;
  return true;
}
bool ta1fmPresetQueue(uint8_t index) {
  char message[64]={};char command[96]={};
  if(!ta1fmPresetGet(index,message,sizeof(message)) ||
     !ta1fmPresetTo[0] || !validateCall(ta1fmPresetTo)) {
    consoleOut.println("[PRESET] No valid saved target/message");return false;
  }
  const int len=snprintf(command,sizeof(command),"%s %s",ta1fmPresetTo,message);
  if(len<=0 || len>=(int)sizeof(command))return false;
  const bool ok=ta1fmMsgTxBuild(command,true,2); // ACK and at most two RF attempts
  consoleOut.println(ok?"[PRESET] OLED MSG QUEUED":"[PRESET] OLED MSG REJECTED");
  return ok;
}

// BETA-7 shared read-only status protocol; used by both USB and BLE.
void ta1fmBuildLiveLine(char* dest,size_t length){
  const unsigned sats=gps.satellites.isValid()?gps.satellites.value():0;
  snprintf(dest,length,"LIVE|B7|MEM=%u/%u|GPS=%u|SAT=%u|RF=%s|TX=%lu|WX=%lu|RX=%s",
    (unsigned)ta1fmInboxCount,(unsigned)TA1FM_MSG_CAPACITY,
    gpsFix()?1U:0U,sats,loraReady?"OK":"ERR",
    (unsigned long)txSuccesses,(unsigned long)wxSuccesses,lastHeardCall);
}
void ta1fmUsbLive(){char line[155]={};ta1fmBuildLiveLine(line,sizeof(line));consoleOut.println(line);}
void ta1fmUsbMsgStatus(){
  char line[120]={};
  snprintf(line,sizeof(line),"MSG|OUT|%s|%s|%s|%u|%u|%d",
    ta1fmMsgTxStateName(),ta1fmMsgTxTo[0]?ta1fmMsgTxTo:"-",
    ta1fmMsgTxId[0]?ta1fmMsgTxId:"-",
    (unsigned)ta1fmMsgTxAttempts,(unsigned)ta1fmMsgTxMaxAttempts,
    (int)ta1fmMsgTxLastError);
  consoleOut.println(line);
}
void ta1fmUsbMsgInbox(){
  const uint8_t count=ta1fmInboxCount;
  consoleOut.print("MSG|INBOX|BEGIN|");consoleOut.println(count);
  for(uint8_t i=0;i<count;i++){
    const uint8_t j=(uint8_t)((ta1fmInboxNext+TA1FM_MSG_CAPACITY-1-i)%TA1FM_MSG_CAPACITY);
    const Ta1fmMessage& m=ta1fmInbox[j];
    consoleOut.print("MSG|IN|");consoleOut.print(i+1);consoleOut.print('|');
    consoleOut.print(m.from);consoleOut.print('|');
    consoleOut.print(m.id[0]?m.id:"-");consoleOut.print('|');consoleOut.println(m.text);
  }
  consoleOut.println("MSG|INBOX|END");
}
void ta1fmUsbMsgQueued(bool ok){
  if(!ok){consoleOut.println("MSG|ERR|TX_REJECTED_CHECK_USB");return;}
  consoleOut.print("MSG|QUEUED|");consoleOut.print(ta1fmMsgTxTo);
  consoleOut.print('|');consoleOut.println(ta1fmMsgTxId);
  ta1fmUsbMsgStatus();
}
bool ta1fmMessageTxUsb(const char* cmd){
  if(!strcmp(cmd,"msg status") || !strcmp(cmd,"msg outbox")){
    ta1fmMsgTxStatus();ta1fmUsbMsgStatus();return true;
  }
  if(!strcmp(cmd,"msg cancel")){
    if(ta1fmMsgTxState==TA1FM_TX_QUEUED ||
       ta1fmMsgTxState==TA1FM_TX_WAIT_ACK){
      ta1fmMsgTxState=TA1FM_TX_CANCELLED;
      ta1fmMsgTxLen=0;
      consoleOut.println("[APRS MSG TX] Pending message cancelled; no further RF attempts");
    } else consoleOut.println("[APRS MSG TX] NOTHING PENDING TO CANCEL");
    consoleOut.println("MSG|CANCELLED");ta1fmUsbMsgStatus();
    return true;
  }
  if(!strncmp(cmd,"msg preview ",12)){
    ta1fmMsgTxBuild(cmd+12,false,1);return true;
  }
  if(!strncmp(cmd,"msg send3 ",10)){
    ta1fmUsbMsgQueued(ta1fmMsgTxBuild(cmd+10,true,3));return true;
  }
  if(!strncmp(cmd,"msg send2 ",10)){
    ta1fmUsbMsgQueued(ta1fmMsgTxBuild(cmd+10,true,2));return true;
  }
  if(!strncmp(cmd,"msg send ",9)){
    ta1fmUsbMsgQueued(ta1fmMsgTxBuild(cmd+9,true,1));return true;
  }
  if(!strncmp(cmd,"msg testack ",12)){
    // A simulated APRS ACK must NEVER set a real RF delivery confirmation.
    const char* p=cmd+12;
    const char* space=strchr(p,' ');
    if(!space || space==p || !space[1]){
      consoleOut.println("[APRS ACK SIM] Usage: msg testack TA1FM-10 0001");return true;
    }
    size_t callLen=(size_t)(space-p);
    const char* id=space+1;
    size_t idLen=strlen(id);
    if(callLen>9 || idLen<1 || idLen>5 || !ta1fmMsgTxId[0]){
      consoleOut.println("[APRS ACK SIM] BAD CALL/ID OR NO OUTGOING MESSAGE");return true;
    }
    char from[12]={};
    memcpy(from,p,callLen);
    if(!validateCall(from)){consoleOut.println("[APRS ACK SIM] Invalid source");return true;}
    char ascii[120]={};
    int n=snprintf(ascii,sizeof(ascii),
       "%s>APZTFM::%-9s:ack%s",from,stationCall,id);
    if(n<=0 || n>=(int)sizeof(ascii)){consoleOut.println("[APRS ACK SIM] Too long");return true;}
    uint8_t frame[124]={};
    memcpy(frame,APRS_HEADER,3);
    memcpy(frame+3,ascii,(size_t)n);
    ta1fmMessageRX(frame,(size_t)n+3,true);
    return true;
  }
  if(!strcmp(cmd,"msg send")||!strcmp(cmd,"msg preview")){
    ta1fmMsgTxBuild(nullptr,false,1);return true;
  }
  return false;
}
// Auto-ACK has highest priority; RX resumes even on RadioLib TX error.
void ta1fmPollAutoAck(){
  if(stationMode!=0 || !callsignValid)return;
  uint32_t now=millis();
  for(uint8_t i=0;i<TA1FM_AUTO_ACK_SLOTS;i++){
    Ta1fmAutoAck& job=ta1fmAutoAckJobs[i];
    if(!job.used)continue;
    if((uint32_t)(now-job.addedAt)>120000UL){
      job.used=false;++ta1fmAutoAckDropped;
      consoleOut.println("[APRS ACK] QUEUED ACK EXPIRED");
      continue;
    }
    if(!loraReady || !radio)return;
    if(everTransmitted && (uint32_t)(now-lastTxAt)<AUX_TX_GAP_MS)return;
    char packet[155]={};
    int n=snprintf(packet,sizeof(packet),
        "%s>APZTFM,WIDE1-1::%-9s:ack%s",stationCall,job.to,job.id);
    if(n<=0 || n>=(int)sizeof(packet)){
      job.used=false;++ta1fmAutoAckFailed;return;
    }
    uint8_t frame[160]={};
    memcpy(frame,APRS_HEADER,3);
    memcpy(frame+3,packet,(size_t)n);
    job.used=false; // at most one ACK TX per queue item
    loraRxFlag=false;
    lastTxAt=now;
    everTransmitted=true;
    
    const int16_t rc=trackedRadioTransmit(frame,(size_t)n+3);
    txLastCode=rc;
    if(rc==RADIOLIB_ERR_NONE){
      ++txSuccesses;++ta1fmAutoAckOk;
      consoleOut.print("[APRS ACK TX] LOCAL OK: ");consoleOut.println(packet);
    }else{
      ++ta1fmAutoAckFailed;
      consoleOut.print("[APRS ACK TX] RadioLib ERROR=");consoleOut.println(rc);
    }
    loraRxFlag=false;
    loraError=radio->startReceive();
    loraReady=loraError==RADIOLIB_ERR_NONE;
    if(!loraReady)consoleOut.println("[APRS ACK TX] WARN RX restart failed");
    return;
  }
}
void ta1fmPollMessageTx(){
  if(ta1fmMsgTxState==TA1FM_TX_WAIT_ACK){
    uint32_t now=millis();
    if((uint32_t)(now-ta1fmMsgTxLastAt)<TA1FM_ACK_WAIT_MS)return;
    if(ta1fmMsgTxAttempts>=ta1fmMsgTxMaxAttempts){
      ta1fmMsgTxState=TA1FM_TX_TIMEOUT;
      consoleOut.print("[APRS MSG TX] ACK TIMEOUT ID=");consoleOut.println(ta1fmMsgTxId);
      return;
    }
    ta1fmMsgTxState=TA1FM_TX_QUEUED;
    ta1fmMsgTxQueuedAt=now;
    consoleOut.print("[APRS MSG TX] NO ACK; RETRY QUEUED ID=");
    consoleOut.println(ta1fmMsgTxId);
  }
  if(ta1fmMsgTxState!=TA1FM_TX_QUEUED)return;
  const uint32_t now=millis();
  if((uint32_t)(now-ta1fmMsgTxQueuedAt)>TA1FM_MSG_TX_TTL_MS){
    ta1fmMsgTxState=TA1FM_TX_TIMEOUT;
    consoleOut.println("[APRS MSG TX] QUEUE TIMEOUT (NO ATTEMPT THIS ROUND)");
    return;
  }
  if(!callsignValid || stationMode!=0){
    ta1fmMsgTxState=TA1FM_TX_CANCELLED;
    consoleOut.println("[APRS MSG TX] CANCELLED - CALLSIGN/MODE CHANGED");
    return;
  }
  if(ta1fmHasPendingAutoAck() || !loraReady || !radio)return;
  if(everTransmitted && (uint32_t)(now-lastTxAt)<AUX_TX_GAP_MS)return;
  if(!ta1fmMsgTxLen || ta1fmMsgTxLen>sizeof(ta1fmMsgTxPacket)){
    ta1fmMsgTxState=TA1FM_TX_RADIO_ERROR;
    ta1fmMsgTxLastError=-1;
    return;
  }
  uint8_t frame[160]={};
  memcpy(frame,APRS_HEADER,3);
  memcpy(frame+3,ta1fmMsgTxPacket,ta1fmMsgTxLen);
  ta1fmMsgTxState=TA1FM_TX_RADIO_ERROR;
  ta1fmMsgTxLastAt=now;
  ++ta1fmMsgTxAttempts;
  lastTxAt=now;
  everTransmitted=true;
  loraRxFlag=false;
  
  txLastCode=trackedRadioTransmit(frame,(size_t)ta1fmMsgTxLen+3);
  ta1fmMsgTxLastError=txLastCode;
  if(txLastCode==RADIOLIB_ERR_NONE){
    ++txSuccesses;++ta1fmMsgTxCount;
    ta1fmMsgTxState=TA1FM_TX_WAIT_ACK;
    consoleOut.print("[APRS MSG TX] TX OK (LOCAL) TO=");consoleOut.print(ta1fmMsgTxTo);
    consoleOut.print(" ID=");consoleOut.print(ta1fmMsgTxId);
    consoleOut.print(" TRY=");consoleOut.print(ta1fmMsgTxAttempts);
    consoleOut.print("/");consoleOut.println(ta1fmMsgTxMaxAttempts);
    consoleOut.println("[APRS MSG TX] WAITING FOR RF ACK");
  }else{
    consoleOut.print("[APRS MSG TX] RADIO ERROR=");consoleOut.println(txLastCode);
  }
  loraRxFlag=false;
  loraError=radio->startReceive();
  loraReady=loraError==RADIOLIB_ERR_NONE;
  if(!loraReady)consoleOut.println("[APRS MSG TX] WARN RX restart failed");
}

bool ta1fmMessageUsb(const char* cmd){
  if(!strcmp(cmd,"msg hello")){consoleOut.println("MSG|HELLO|B7|USB_APRS_MESSAGING");ta1fmUsbMsgStatus();return true;}
  if(!strcmp(cmd,"msg inbox")){ta1fmUsbMsgInbox();return true;}
  if(!strcmp(cmd,"msg live")){ta1fmUsbLive();return true;}
  if(ta1fmMessageTxUsb(cmd))return true;
  if(!strcmp(cmd,"msg?") || !strcmp(cmd,"testmsg")){
    consoleOut.print("[APRS MSG "); consoleOut.print(FW_VERSION_FULL); consoleOut.println("] ACK/RETRY OPTIONAL, USB + BLE");
    consoleOut.println("[CMDS] testmsg CALL TEXT | msg list | msg clear | msg?");
    consoleOut.println("[CMDS] msg send CALL TEXT (1x) | msg send2 CALL TEXT | msg send3 CALL TEXT | msg status | msg inbox | msg cancel");
    consoleOut.print("[MSG] received=");consoleOut.print(ta1fmMsgRxCount);
    consoleOut.print(" duplicates=");consoleOut.print(ta1fmMsgDupes);
    consoleOut.print(" malformed=");consoleOut.print(ta1fmMsgBad);
    consoleOut.print(" other=");consoleOut.println(ta1fmMsgOther);
    return true;
  }
  if(!strcmp(cmd,"msg list")) {ta1fmMessageList();return true;}
  if(!strcmp(cmd,"msg flash?")) {
    // Legacy command: explicit explanation, never touches flash.
    consoleOut.print("[APRS MSG] RAM ONLY inbox=");consoleOut.print(ta1fmInboxCount);
    consoleOut.print("/");consoleOut.println(TA1FM_MSG_CAPACITY);
    return true;
  }
  if(!strcmp(cmd,"msg clear")){
    ta1fmMessageClearInbox();
    return true;
  }
  if(!strncmp(cmd,"testmsg ",8)){
    if(stationMode!=0 || !callsignValid){
      consoleOut.println("[APRS MSG TEST] Set valid station callsign / TRACKER mode first");
      return true;
    }
    const char* start=cmd+8;
    const char* split=strchr(start,' ');
    if(!split || split==start){
      consoleOut.println("[APRS MSG TEST] Usage: testmsg TA1FM-9 SELAM KANKA");
      return true;
    }
    size_t fromLen=(size_t)(split-start);
    if(fromLen>9){consoleOut.println("[APRS MSG TEST] BAD SOURCE");return true;}
    char from[12]={};
    memcpy(from,start,fromLen);
    if(!validateCall(from)){
      consoleOut.println("[APRS MSG TEST] BAD SOURCE CALL-SSID (uppercase required)");
      return true;
    }
    const char* message=split+1;
    size_t len=strlen(message);
    if(!len || len>67 || strchr(message,'{') ||
       strchr(message,'|') || strchr(message,'~')){
      consoleOut.println("[APRS MSG TEST] Text must be 1..67 ASCII, no { | ~");
      return true;
    }
    for(size_t i=0;i<len;i++)if((unsigned char)message[i]<32 ||
                              (unsigned char)message[i]>126){
      consoleOut.println("[APRS MSG TEST] Printable ASCII only");return true;
    }
    char asciiFrame[160]={};
    int written=snprintf(asciiFrame,sizeof(asciiFrame),
          "%s>APZTFM,WIDE1-1::%-9s:%s{01",from,stationCall,message);
    if(written<=0 || written>152){
      consoleOut.println("[APRS MSG TEST] OVERLONG FRAME");return true;
    }
    uint8_t frame[160]={};
    memcpy(frame,APRS_HEADER,sizeof(APRS_HEADER));
    memcpy(frame+sizeof(APRS_HEADER),asciiFrame,(size_t)written);
    consoleOut.println("[APRS MSG TEST] Inject local frame WITHOUT RF TX...");
    ta1fmMessageRX(frame,sizeof(APRS_HEADER)+(size_t)written,true);
    return true;
  }
  return false;
}

bool storeCallsign(const char *call) {
  if (!directActive || !validateCall(call)) return false;
  char previousCall[sizeof(stationCall)]={};
  strncpy(previousCall,stationCall,sizeof(previousCall)-1);
  bool previousValid=callsignValid;
  strncpy(stationCall,call,sizeof(stationCall)-1);
  stationCall[sizeof(stationCall)-1]=0;
  callsignValid=true;
  if (!directWrite()) {
    strcpy(stationCall,previousCall);
    callsignValid=previousValid;
    return false;
  }
  return true;
}

// Format direct APRS uncompressed lat/lon, 2 decimal minutes (not decimal degrees).
// No TX unless both coordinates are fresh and in range.
// V1.1.8 configurable active buzzer. Whitelist matches the project's
// MiniMesh P0.06=6 and P0.08=8 are available on the user's board;
// original P1.01=33, P1.02=34, P1.07=39 also remain allowed.
// Use only confirmed free physical pins. Other GPIOs are refused.
static uint8_t ta1fmBuzzerPhase=0;
static uint32_t ta1fmBuzzerDeadline=0;
static int8_t ta1fmBuzzerDrivenPin=-1;
void ta1fmBuzzerInit() {
  if(ta1fmBuzzerDrivenPin>=0) {
    digitalWrite((uint8_t)ta1fmBuzzerDrivenPin,LOW);
    pinMode((uint8_t)ta1fmBuzzerDrivenPin,INPUT);
  }
  ta1fmBuzzerDrivenPin=-1;
  ta1fmBuzzerPhase=0;
  if(!ta1fmBuzzerGPIOAllowed(ta1fmBuzzerGPIO)) {
    ta1fmBuzzerGPIO=-1;
    ta1fmBuzzerEnabled=false;
    return;
  }
  // Starting low before OUTPUT minimizes accidental buzzer pulses.
  digitalWrite((uint8_t)ta1fmBuzzerGPIO,LOW);
  pinMode((uint8_t)ta1fmBuzzerGPIO,OUTPUT);
  ta1fmBuzzerDrivenPin=ta1fmBuzzerGPIO;
}
void ta1fmBuzzerStart() {
  if(!ta1fmBuzzerEnabled || !ta1fmBuzzerGPIOAllowed(ta1fmBuzzerGPIO) ||
     ta1fmBuzzerDrivenPin!=ta1fmBuzzerGPIO)return;
  ta1fmBuzzerPhase=1;
  ta1fmBuzzerDeadline=millis()+90UL;
  digitalWrite((uint8_t)ta1fmBuzzerGPIO,HIGH);
}
void ta1fmBuzzerNewMessage() { ta1fmBuzzerStart(); }
void ta1fmBuzzerPoll() {
  if(!ta1fmBuzzerPhase || ta1fmBuzzerDrivenPin<0 ||
     (int32_t)(millis()-ta1fmBuzzerDeadline)<0) return;
  if (ta1fmBuzzerPhase==1) {
    digitalWrite((uint8_t)ta1fmBuzzerDrivenPin,LOW);
    ta1fmBuzzerPhase=2;ta1fmBuzzerDeadline=millis()+110UL;
  } else if (ta1fmBuzzerPhase==2) {
    digitalWrite((uint8_t)ta1fmBuzzerDrivenPin,HIGH);
    ta1fmBuzzerPhase=3;ta1fmBuzzerDeadline=millis()+90UL;
  } else {
    digitalWrite((uint8_t)ta1fmBuzzerDrivenPin,LOW);ta1fmBuzzerPhase=0;
  }
}
void ta1fmOledNotifyIncoming(){
  if(!ta1fmOledMessageWake || !oledReady)return;
  if(!ta1fmOledNoticeActive)ta1fmOledNoticeWasSleeping=oledSleeping;
  ta1fmOledNoticeActive=true;
  ta1fmOledNoticeUntil=millis()+(uint32_t)ta1fmOledMessageSeconds*1000UL;
  wakeOled(); // Wakes even if sleepMode==1 (always off).
  consoleOut.print("[OLED MSG] Incoming message: wake ");
  consoleOut.print(ta1fmOledMessageSeconds);consoleOut.println("s");
}
static bool ta1fmTelemEnabled=false; // RAM-only opt-in, no unsolicited RF or flash writes.
static uint16_t ta1fmTelemSequence=0;
static uint8_t ta1fmTelemDefsNext=0;
static uint32_t ta1fmTelemDefsStart=0;
static bool ta1fmTelemDefsHasBme=false; // Sensor mode is fixed for one PARM/UNIT/EQNS transmission.
void ta1fmTelem91(uint16_t value, char *dst) {
  if (value>8280) value=8280;
  dst[0]=(char)(33+(value/91U));
  dst[1]=(char)(33+(value%91U));
}
// APRS Base91 telemetry: always include A1 (battery) when enabled and valid.
// If BME280 is absent/stale, send the legal 1-channel |SSAA| extension.
// Never invent temperature, humidity or pressure with dummy/zero readings.
// Sensor present: |SS A1 A2 A3 A4 A5| (sequence, battery, BME, spare).
bool ta1fmBmeTelemValid() {
  return bmeReady && bmeValuesOK &&
         (uint32_t)(millis()-lastBmeGoodAt)<=15000UL &&
         isfinite(tempC) && isfinite(humidity) && isfinite(pressureHPa) &&
         tempC>-45.0f && tempC<90.0f &&
         humidity>=0.0f && humidity<=100.0f &&
         pressureHPa>300.0f && pressureHPa<1200.0f;
}
void ta1fmTelemComment(char *dst,size_t capacity) {
  if(!dst || !capacity)return;
  dst[0]=0;
  if(!ta1fmTelemEnabled || !isfinite(batteryV) || batteryV<2.0f || batteryV>5.5f)return;

  const bool sensorOK=ta1fmBmeTelemValid();
  const uint8_t analogChannels=sensorOK?5:1;
  const size_t encodedLength=(size_t)(2+2*(1+analogChannels)); // delimiters + seq + channels
  if(capacity<=encodedLength)return;
  uint16_t vals[6]={};
  vals[0]=ta1fmTelemSequence%8281U;
  vals[1]=(uint16_t)lroundf(batteryV*100.0f);
  if(sensorOK){
    vals[2]=(uint16_t)lroundf(tempC*10.0f+1000.0f);
    vals[3]=(uint16_t)lroundf(humidity*10.0f);
    vals[4]=(uint16_t)lroundf(pressureHPa);
    vals[5]=0; // spare channel (defined only when sensor is active)
  }

  dst[0]='|';
  for(uint8_t c=0;c<=analogChannels;c++)ta1fmTelem91(vals[c],dst+1+2*c);
  dst[encodedLength-1]='|';
  dst[encodedLength]=0;
}
// Only channel metadata. RF emission is deferred to the main loop TX guard.
// No auto definitions are sent at boot. Trigger explicitly using 'telem defs'.
const char* ta1fmTelemDefinition(uint8_t i) {
  // PARM/UNIT/EQNS must describe only the channels really transmitted.
  // The snapshot prevents different metadata formats in a 3-packet sequence.
  if(ta1fmTelemDefsHasBme){
    switch(i){
      case 0:return "PARM.Batt,Temp,Hum,Press,Spare";
      case 1:return "UNIT.V,C,%,hPa,-";
      case 2:return "EQNS.0,0.01,0,0,0.1,-100,0,0.1,0,0,1,0,0,0,0";
      default:return nullptr;
    }
  }
  switch(i){
    case 0:return "PARM.Batt";
    case 1:return "UNIT.V";
    case 2:return "EQNS.0,0.01,0";
    default:return nullptr;
  }
}
void bleReply(const char* msg);
bool bleWriteUnlocked();
void bleCloseWriteWindow();
// Commands: runtime test, telem, persistent notify settings.
bool ta1fmAddonCommand(const char* cmd,bool ble) {
  if(!cmd)return false;
  char line[135]={};
  if(!strcmp(cmd,"notify?") || !strncmp(cmd,"notify save ",12)) {
    if(!strncmp(cmd,"notify save ",12)) {
      int pin=999,enable=-1,wake=-1,seconds=-1;char extra='X';
      const int parsed=sscanf(cmd+12,"%d %d %d %d %c",
                              &pin,&enable,&wake,&seconds,&extra);
      if(parsed!=4 || (pin!=-1 && !ta1fmBuzzerGPIOAllowed(pin)) ||
         (enable!=0 && enable!=1) || (wake!=0 && wake!=1) ||
         (seconds!=15 && seconds!=30 && seconds!=60) ||
         (enable && pin==-1)){
        snprintf(line,sizeof(line),"NOTIFY|ERR|BAD_PIN_OR_VALUES|ALLOWED=6,8,33,34,39,-1");
      }else if(ble && !bleWriteUnlocked()){
        snprintf(line,sizeof(line),"NOTIFY|ERR|SAVE_LOCKED");
      }else if(!directActive){
        snprintf(line,sizeof(line),"NOTIFY|ERR|DIRECT_INACTIVE");
      }else{
        const int8_t oldPin=ta1fmBuzzerGPIO;
        const bool oldEnable=ta1fmBuzzerEnabled,oldWake=ta1fmOledMessageWake;
        const uint8_t oldSeconds=ta1fmOledMessageSeconds;
        ta1fmBuzzerGPIO=(int8_t)pin;
        ta1fmBuzzerEnabled=enable!=0;
        ta1fmOledMessageWake=wake!=0;
        ta1fmOledMessageSeconds=(uint8_t)seconds;
        if(directWrite()){
          ta1fmBuzzerInit();
          if(!ta1fmOledMessageWake)ta1fmOledNoticeActive=false;
          snprintf(line,sizeof(line),"NOTIFY|SAVED|GPIO=%d|BUZZER=%s|OLED=%s|SEC=%u",
            (int)ta1fmBuzzerGPIO,ta1fmBuzzerEnabled?"ON":"OFF",
            ta1fmOledMessageWake?"ON":"OFF",(unsigned)ta1fmOledMessageSeconds);
          if(ble)bleCloseWriteWindow();
        }else{
          ta1fmBuzzerGPIO=oldPin;ta1fmBuzzerEnabled=oldEnable;
          ta1fmOledMessageWake=oldWake;ta1fmOledMessageSeconds=oldSeconds;
          snprintf(line,sizeof(line),"NOTIFY|ERR|FLASH_VERIFY");
        }
      }
    }else{
      snprintf(line,sizeof(line),"NOTIFY|STATE|GPIO=%d|BUZZER=%s|OLED=%s|SEC=%u",
            (int)ta1fmBuzzerGPIO,ta1fmBuzzerEnabled?"ON":"OFF",
            ta1fmOledMessageWake?"ON":"OFF",(unsigned)ta1fmOledMessageSeconds);
    }
  }else if(!strcmp(cmd,"buzzer?") || !strcmp(cmd,"buzzer on") ||
     !strcmp(cmd,"buzzer off") || !strcmp(cmd,"buzzer test")) {
    if(!strcmp(cmd,"buzzer on"))
      ta1fmBuzzerEnabled=ta1fmBuzzerGPIOAllowed(ta1fmBuzzerGPIO);
    if(!strcmp(cmd,"buzzer off")) {
      ta1fmBuzzerEnabled=false;ta1fmBuzzerPhase=0;
      if(ta1fmBuzzerDrivenPin>=0)digitalWrite((uint8_t)ta1fmBuzzerDrivenPin,LOW);
    }
    if(!strcmp(cmd,"buzzer test"))ta1fmBuzzerStart();
    snprintf(line,sizeof(line),"BUZZER|%s|GPIO=%d|RUNTIME",
        ta1fmBuzzerEnabled?"ON":"OFF",(int)ta1fmBuzzerGPIO);
  }else if(!strcmp(cmd,"telem?") || !strcmp(cmd,"telem on") ||
       !strcmp(cmd,"telem off") || !strcmp(cmd,"telem defs") ||
       !strcmp(cmd,"telem cancel")) {
    if(!strcmp(cmd,"telem on"))ta1fmTelemEnabled=true;
    if(!strcmp(cmd,"telem off")){ta1fmTelemEnabled=false;ta1fmTelemDefsNext=0;}
    if(!strcmp(cmd,"telem defs")) {
      if(!callsignValid || !loraReady || stationMode!=0){
        snprintf(line,sizeof(line),"TELEM|ERR|NO_CALL_OR_RADIO_OR_TRACKER_MODE");
      } else {
        ta1fmTelemDefsHasBme=ta1fmBmeTelemValid();
        ta1fmTelemDefsNext=1;ta1fmTelemDefsStart=millis();
        consoleOut.println(ta1fmTelemDefsHasBme ?
          "[TELEM] Metadata: battery + BME280 (5 channels)" :
          "[TELEM] Metadata: battery ONLY (1 channel)");
        snprintf(line,sizeof(line),"TELEM|DEFS_QUEUED|3");
      }
    }
    if(!strcmp(cmd,"telem cancel")) {
      ta1fmTelemDefsNext=0;
      snprintf(line,sizeof(line),"TELEM|DEFS_CANCELLED");
    }
    if(!line[0])snprintf(line,sizeof(line),"TELEM|%s|SEQ=%u|RAM_ONLY",
         ta1fmTelemEnabled?"ON":"OFF",(unsigned)ta1fmTelemSequence);
  } else return false;
  consoleOut.println(line);
  if(ble)bleReply(line);
  return true;
}

bool makePositionPayload(char *out, size_t capacity) {
  if (!callsignValid) return false;
  const bool fixedDigi=stationMode==1;
  if(fixedDigi && (digiLatE5==0 || digiLonE5==0))return false;
  if(!fixedDigi && !gpsFix())return false;
  const double lat = fixedDigi ? (double)digiLatE5/100000.0 : gps.location.lat();
  const double lon = fixedDigi ? (double)digiLonE5/100000.0 : gps.location.lng();
  if (!isfinite(lat) || !isfinite(lon) || fabs(lat) > 90.0 || fabs(lon) > 180.0) return false;
  // Convert to centiminutes using integer rounding; carry 60.00 correctly.
  long latCenti = lround(fabs(lat) * 6000.0);
  long lonCenti = lround(fabs(lon) * 6000.0);
  const int latDeg = (int)(latCenti / 6000L);
  const int lonDeg = (int)(lonCenti / 6000L);
  const long latMin = latCenti % 6000L;
  const long lonMin = lonCenti % 6000L;
  char latText[10], lonText[11];
  snprintf(latText, sizeof(latText), "%02d%02ld.%02ld%c", latDeg, latMin/100L, latMin%100L, lat < 0 ? 'S' : 'N');
  snprintf(lonText, sizeof(lonText), "%03d%02ld.%02ld%c", lonDeg, lonMin/100L, lonMin%100L, lon < 0 ? 'W' : 'E');
  // APRS-IS destination APZTFM is experimental until TOCALL registration.
  // Park position icon can be shown when stationary, independent of WX.
  // Keep the configured comment on EVERY position packet when enabled.
  // Sending intermittent battery-only positions replaces the aprs.fi comment.
  // No additional RF packet is emitted.
  const bool includeComment = commentIntervalMin && commentText[0];
  const char table = parkedConfirmed ? parkedSymbolTable : positionSymbolTable;
  const char symbol = parkedConfirmed ? parkedSymbol : positionSymbol;
  char commentAndBattery[105]={};
  if (includeComment) strncat(commentAndBattery,commentText,sizeof(commentAndBattery)-1);
  // Battery is attached independently of comment scheduling; no extra RF packet.
  if (beaconBatteryVoltage && isfinite(batteryV) && batteryV>=2.0f && batteryV<=5.5f) {
    char batt[22];
    snprintf(batt,sizeof(batt),"%sBatt=%.2fV",commentAndBattery[0]?" ":"",batteryV);
    strncat(commentAndBattery,batt,sizeof(commentAndBattery)-strlen(commentAndBattery)-1);
  }
  // APRS uncompressed position extension: ccc/sss (true course in degrees, speed in knots).
  // No invented heading: omit unless both GPS course/speed are fresh and valid.
  char courseSpeed[9]={};
  if (!fixedDigi && !parkedConfirmed && gps.course.isValid() && gps.speed.isValid() &&
      gps.course.age()<5000UL && gps.speed.age()<5000UL) {
    const double course=gps.course.deg(), speedKnots=gps.speed.knots();
    if (isfinite(course) && course>=0.0 && course<=360.0 &&
        isfinite(speedKnots) && speedKnots>=0.0 && speedKnots<1000.0) {
      const unsigned c=(unsigned)lround(course)==360U ? 0U : (unsigned)lround(course);
      const unsigned knots=(unsigned)lround(speedKnots);
      snprintf(courseSpeed,sizeof(courseSpeed),"%03u/%03u",c,knots);
    }
  }
  char tlm[20]={};
  if(!fixedDigi) ta1fmTelemComment(tlm,sizeof(tlm));
  // APRS 1.2 mandates Base91 telemetry after free-form comment.
  const int n = snprintf(out, capacity, "%s>APZTFM,WIDE1-1:!%s%c%s%c%s%s%s",
                         stationCall, latText, table, lonText, symbol,
                         courseSpeed, commentAndBattery, tlm);
  return n > 0 && (size_t)n < capacity;
}
// APRS complete weather report. BME280 has no wind/rain sensors:
// unknown wind is represented by .../... (not fabricated 000/000).
// Required weather symbol table '/' and symbol '_' mark station WX.
// Fahrenheit t###; RH h## (00 means 100%); pressure b##### in 0.1 hPa.
// IMPORTANT: pressure from BME280 is station pressure; no sea-level correction yet.
bool makeWeatherPayload(char *out, size_t capacity) {
  if (!callsignValid || !gpsFix() || !bmeReady || !bmeValuesOK ||
      (uint32_t)(millis() - lastBmeGoodAt) > 15000UL) return false;
  if (!isfinite(tempC) || !isfinite(humidity) || !isfinite(pressureHPa)) return false;
  const double lat = gps.location.lat();
  const double lon = gps.location.lng();
  if (!isfinite(lat) || !isfinite(lon) || fabs(lat) > 90.0 || fabs(lon) > 180.0) return false;
  long latCenti = lround(fabs(lat) * 6000.0);
  long lonCenti = lround(fabs(lon) * 6000.0);
  int latDeg = (int)(latCenti / 6000L);
  int lonDeg = (int)(lonCenti / 6000L);
  long latMin = latCenti % 6000L;
  long lonMin = lonCenti % 6000L;
  char latText[10], lonText[11];
  snprintf(latText, sizeof(latText), "%02d%02ld.%02ld%c", latDeg, latMin/100L, latMin%100L, lat < 0 ? 'S' : 'N');
  snprintf(lonText, sizeof(lonText), "%03d%02ld.%02ld%c", lonDeg, lonMin/100L, lonMin%100L, lon < 0 ? 'W' : 'E');

  const int tF = (int)lroundf(tempC * 1.8f + 32.0f);
  if (tF < -99 || tF > 999) return false;
  char tStr[5];
  if (tF < 0) snprintf(tStr, sizeof(tStr), "-%02d", -tF);
  else snprintf(tStr, sizeof(tStr), "%03d", tF);
  int rh = (int)lroundf(humidity);
  if (rh < 0 || rh > 100) return false;
  const int wxRh = (rh == 100) ? 0 : rh;
  const long pressure10 = lroundf(pressureHPa * 10.0f);
  if (pressure10 < 0 || pressure10 > 99999) return false;

  // Complete weather report: !DDMM.mmN/DDDMM.mmE_.../...t075h43b10171
  // The 7 characters .../... represent unavailable wind direction/speed.
  // 3c FF 01 LoRa APRS header is attached only when actually transmitting.
  const int n = snprintf(out, capacity,
      "%s>APZTFM,WIDE1-1:!%s/%s_.../...t%sh%02db%05ld",
      stationCall, latText, lonText, tStr, wxRh, pressure10);
  return n > 0 && (size_t)n < capacity;
}

bool manualWxTx() {
  if (!callsignValid) { showMessage("SET CALL VIA USB"); consoleOut.println("[WX BLOCK] callsign missing"); return false; }
  if (!gpsFix()) { showMessage("NO GPS FIX"); consoleOut.println("[WX BLOCK] fresh GPS position required"); return false; }
  if (!bmeReady || !bmeValuesOK || (uint32_t)(millis() - lastBmeGoodAt) > 15000UL) {
    showMessage("BME DATA ERROR"); consoleOut.println("[WX BLOCK] missing/stale BME280 measurements"); return false;
  }
  if (!loraReady) { showMessage("LORA NOT READY"); consoleOut.println("[WX BLOCK] LoRa not ready"); return false; }
  const uint32_t now = millis();
  if (everTransmitted && (uint32_t)(now - lastTxAt) < AUX_TX_GAP_MS) {
    showMessage("WX WAIT 10s"); consoleOut.println("[WX BLOCK] 10s auxiliary TX guard"); return false;
  }
  char packet[155] = {};
  if (!makeWeatherPayload(packet, sizeof(packet))) { showMessage("WX FORMAT ERR"); consoleOut.println("[WX BLOCK] invalid WX measurements"); return false; }
  const size_t n = strlen(packet);
  uint8_t frame[160] = {};
  memcpy(frame, APRS_HEADER, sizeof(APRS_HEADER));
  memcpy(frame + sizeof(APRS_HEADER), packet, n);
  consoleOut.print("[WX TX] REQUEST: "); consoleOut.println(packet);
  everTransmitted = true;
  lastTxAt = now;
  loraRxFlag = false;
  
  txLastCode = trackedRadioTransmit(frame, sizeof(APRS_HEADER) + n);
  if (txLastCode == RADIOLIB_ERR_NONE) {
    ++txSuccesses;
    ++wxSuccesses;
    showMessage("WX TX OK (LOCAL)");
    consoleOut.println("[WX TX] RadioLib TX OK");
  } else {
    showMessage("WX TX ERROR");
    consoleOut.print("[WX TX] RadioLib error: "); consoleOut.println(txLastCode);
  }
  loraRxFlag = false;
  loraError = radio->startReceive();
  loraReady = loraError == RADIOLIB_ERR_NONE;
  if (!loraReady) consoleOut.println("[WX TX] WARN: RX restart failed");
  return txLastCode == RADIOLIB_ERR_NONE;
}

bool manualAprsTx() {
  if (!callsignValid) { showMessage("SET CALL VIA USB"); consoleOut.println("[TX BLOCK] No valid callsign. USB: c TA1FM-7"); return false; }
  if (stationMode==0 && !gpsFix()) { showMessage("NO GPS FIX"); consoleOut.println("[TX BLOCK] GPS location not fresh"); return false; }
  if (!loraReady) { showMessage("LORA NOT READY"); consoleOut.println("[TX BLOCK] LoRa RX not ready"); return false; }
  const uint32_t now = millis();
  if (everTransmitted && (uint32_t)(now - lastTxAt) < POS_TX_GAP_MS) {
    showMessage("POS WAIT 10s"); consoleOut.println("[TX BLOCK] 10s position TX guard"); return false;
  }
  char packet[155] = {};
  if (!makePositionPayload(packet, sizeof(packet))) { showMessage("GPS/CALL ERROR"); return false; }
  const size_t n = strlen(packet);
  uint8_t frame[160] = {};
  memcpy(frame, APRS_HEADER, sizeof(APRS_HEADER));
  memcpy(frame + sizeof(APRS_HEADER), packet, n);
  consoleOut.print("[TX] REQUEST: "); consoleOut.println(packet);
  // Only this function can turn on LoRa TX; everything else remains RX only.
  everTransmitted = true;
  lastTxAt = now;
  loraRxFlag = false;
  
  txLastCode = trackedRadioTransmit(frame, sizeof(APRS_HEADER) + n);
  if (txLastCode == RADIOLIB_ERR_NONE) {
    ++txSuccesses;
    if(ta1fmTelemEnabled && stationMode==0)
      ta1fmTelemSequence=(uint16_t)((ta1fmTelemSequence+1U)%8281U);
    lastPositionTxAt = now;
    if (commentIntervalMin && commentText[0] && strstr(packet, commentText)) {
      lastCommentTxAt = now;
      consoleOut.println("[COMMENT] included in successful position TX");
    }
    if (!firstPositionDone && statusIntervalMin) { startupStatusPending = true; statusDueAt = now; }
    firstPositionDone = true;
    lastPosWasParked = parkedConfirmed;
    if (stationMode==0 && gps.course.isValid() && gps.course.age() < 5000)
      sentCourse = gps.course.deg();
    showMessage("TX OK (LOCAL)");
    consoleOut.println("[TX] RadioLib TX OK");
  } else {
    showMessage("TX ERROR");
    consoleOut.print("[TX] RadioLib error: "); consoleOut.println(txLastCode);
  }
  loraRxFlag = false;
  loraError = radio->startReceive();
  loraReady = loraError == RADIOLIB_ERR_NONE;
  if (!loraReady) consoleOut.println("[TX] WARN: RX restart failed");
  return txLastCode == RADIOLIB_ERR_NONE;
}

// APRS status packet: information field starts with > (no GPS required).
bool manualStatusTx() {
  if (!callsignValid || !loraReady) { consoleOut.println("[STATUS TX] No callsign/LoRa"); return false; }
  uint32_t now = millis();
  if (everTransmitted && (uint32_t)(now-lastTxAt)<AUX_TX_GAP_MS) {
    consoleOut.println("[STATUS TX] WAIT 10s"); return false;
  }
  if (!validText(statusText)) return false;
  char packet[155] = {};
  int n = snprintf(packet,sizeof(packet),"%s>APZTFM,WIDE1-1:>%s",stationCall,statusText);
  if (n<=0 || n>=(int)sizeof(packet)) return false;
  uint8_t frame[160] = {};
  memcpy(frame, APRS_HEADER, sizeof(APRS_HEADER));
  memcpy(frame+sizeof(APRS_HEADER),packet,n);
  consoleOut.print("[STATUS TX] REQUEST: "); consoleOut.println(packet);
  lastTxAt=now; everTransmitted=true; loraRxFlag=false;
   txLastCode=trackedRadioTransmit(frame,sizeof(APRS_HEADER)+n);
  bool ok = txLastCode==RADIOLIB_ERR_NONE;
  if (ok) { ++txSuccesses; lastStatusTxAt=now; consoleOut.println("[STATUS TX] RadioLib OK"); showMessage("STATUS TX OK"); }
  else { consoleOut.print("[STATUS TX] error="); consoleOut.println(txLastCode); }
  loraRxFlag=false;
  loraError=radio->startReceive();
  loraReady=loraError==RADIOLIB_ERR_NONE;
  return ok;
}

// GPS speed hysteresis: 0-5 stationary candidate, 5-8 keep state,
// 8+ on 3 successive 1-sec samples indicates motion.
void updateMotionState(uint32_t now) {
  if (!gpsFix() || !gps.speed.isValid() || gps.speed.age()>=5000) return;
  float kmh = gps.speed.kmph();
  if (!isfinite(kmh) || kmh<0) return;
  if (lastMotionSampleAt && (uint32_t)(now-lastMotionSampleAt)<1000UL) return;
  lastMotionSampleAt=now;
  if (kmh>=MOVE_SPEED_KMH) {
    if (movingSamples<3) ++movingSamples;
    if (movingSamples>=3) {
      if (!movingConfirmed) {
        consoleOut.println("[AUTO] MOVING CONFIRMED");
        if (beaconOnFirstMove && positionMode==1 && firstPositionDone) {
          positionDueAt=now; // first movement beacon, subject to shared RF TX guard
          consoleOut.println("[SMART] First movement -> position due");
        }
      }
      movingConfirmed=true; parkedConfirmed=false; lastMotionSeenAt=now;
    }
  } else if (kmh<=STOP_SPEED_KMH) {
    movingSamples=0; movingConfirmed=false;
    if (!lastMotionSeenAt) lastMotionSeenAt=autoEnabledAt;
    if (!parkedConfirmed && (uint32_t)(now-lastMotionSeenAt) >=
         (uint32_t)parkWaitMin*60000UL) {
      parkedConfirmed=true; consoleOut.println("[AUTO] PARKED CONFIRMED");
    }
  } else {
    movingSamples=0;
    if (!lastMotionSeenAt) lastMotionSeenAt=autoEnabledAt;
    if (!movingConfirmed && !parkedConfirmed &&
       (uint32_t)(now-lastMotionSeenAt)>=(uint32_t)parkWaitMin*60000UL) {
      parkedConfirmed=true; consoleOut.println("[AUTO] PARKED CONFIRMED (jitter)");
    }
  }
}

// Priority: first position, transition, timed position; WX; Status.
// All timers independently become DUE. A shared RF guard queues them.
// Manual APRS telemetry channel definitions, 1 packet per shared TX gap.
// Always yields to APRS ACK/queued message; never sends during GNSS probe.
void ta1fmTelemPollDefinitions() {
  if(!ta1fmTelemDefsNext)return;
  if(!callsignValid || stationMode!=0 || !radio || !loraReady) {ta1fmTelemDefsNext=0;return;}
  if(ta1fmHasPendingAutoAck() || ta1fmMsgTxIsQueued())return;
  const uint32_t now=millis();
  if((uint32_t)(now-ta1fmTelemDefsStart)>180000UL) {ta1fmTelemDefsNext=0;consoleOut.println("[TELEM] Definitions timed out");return;}
  if(everTransmitted && (uint32_t)(now-lastTxAt)<AUX_TX_GAP_MS)return;
  const char* def=ta1fmTelemDefinition((uint8_t)(ta1fmTelemDefsNext-1));
  if(!def){ta1fmTelemDefsNext=0;return;}
  char packet[155]={};
  const int n=snprintf(packet,sizeof(packet),"%s>APZTFM,WIDE1-1::%-9s:%s",
                        stationCall,stationCall,def);
  if(n<=0 || (size_t)n>=sizeof(packet)) {ta1fmTelemDefsNext=0;return;}
  uint8_t frame[160]={};
  memcpy(frame,APRS_HEADER,3);memcpy(frame+3,packet,(size_t)n);
  lastTxAt=now;everTransmitted=true;loraRxFlag=false;
  
  txLastCode=trackedRadioTransmit(frame,(size_t)n+3);
  consoleOut.print("[TELEM DEF] ");consoleOut.print(packet);
  consoleOut.print(" rc=");consoleOut.println(txLastCode);
  if(txLastCode==RADIOLIB_ERR_NONE){++txSuccesses;++ta1fmTelemDefsNext;}
  else ta1fmTelemDefsNext=0;
  loraRxFlag=false;loraError=radio->startReceive();
  loraReady=loraError==RADIOLIB_ERR_NONE;
  if(!loraReady)consoleOut.println("[TELEM DEF] RX restore failed");
  if(ta1fmTelemDefsNext>3){ta1fmTelemDefsNext=0;consoleOut.println("[TELEM DEF] COMPLETE");}
}

void pollAutoBeacon() {
  if (stationMode==1 || autoWxMode==0 || !callsignValid || !loraReady) return;
  uint32_t now=millis();
  updateMotionState(now);
  bool fix=gpsFix();
  if (fix) {
    if (!firstPositionDone || parkedConfirmed!=lastPosWasParked) positionDueAt=now;
    else if (!positionDueAt) {
      uint32_t dueMs=(uint32_t)fixedPositionMin*60000UL;
      if (positionMode==1) {
        // V0.9.5: six configurable speed/interval breakpoints.
        const float speed=(gps.speed.isValid() && gps.speed.age()<5000) ? gps.speed.kmph() : 0;
        dueMs=smartRateMs(speed);
        if (dueMs<POS_TX_GAP_MS) dueMs=POS_TX_GAP_MS;
        // Heading-change beacon (corner pegging), GPS course only with movement.
        if (movingConfirmed && speed>=10.0f &&
            gps.course.isValid() && gps.course.age()<5000 && isfinite(sentCourse) &&
            lastPositionTxAt && (uint32_t)(now-lastPositionTxAt)>=POS_TX_GAP_MS) {
          float turn=fabsf(gps.course.deg()-sentCourse);
          if (turn>180.0f) turn=360.0f-turn;
          // Conservative 35deg threshold; avoids repeated noise turn packets.
          if (turn>=35.0f) positionDueAt=now;
        }
      }
      if (!positionDueAt && lastPositionTxAt &&
          (uint32_t)(now-lastPositionTxAt)>=dueMs) positionDueAt=now;
    }
  }
  // Priority: APRS ACK/message are handled by loop before this function.
  // Here: first fix / parking transition / stale track; due Status; due WX;
  // then routine position. Retain one shared 10-second RF TX guard.
  const bool posWaiting = positionDueAt && fix;
  const bool posCritical = posWaiting &&
      (!firstPositionDone || parkedConfirmed!=lastPosWasParked ||
       (lastPositionTxAt && (uint32_t)(now-lastPositionTxAt)>=60000UL));
  const bool auxiliaryAllowed = !everTransmitted ||
      (uint32_t)(now-lastTxAt)>=AUX_TX_GAP_MS;
  const bool posAllowed = !everTransmitted ||
      (uint32_t)(now-lastTxAt)>=POS_TX_GAP_MS;
  const bool wxWaiting = wxIntervalMin && wxDueAt &&
      (int32_t)(now-wxDueAt)>=0 && fix &&
      bmeReady && bmeValuesOK && (uint32_t)(now-lastBmeGoodAt)<=15000UL;
  const bool statusWaiting = statusIntervalMin && statusDueAt &&
      (int32_t)(now-statusDueAt)>=0;

  // A due Status must not be starved by a routine stale-position refresh.
  // The first position and a parked/moving transition remain urgent.
  if (posCritical && posAllowed &&
      (!statusWaiting || !firstPositionDone || parkedConfirmed!=lastPosWasParked)) {
    lastPositionAttemptAt=now;
    consoleOut.println("[AUTO][DUE][POSITION] critical transition/first/stale");
    if (manualAprsTx()) positionDueAt=0;
    return;
  }
  // First boot: GPS position already carries APRS Comment; after 10s send Status.
  // Do not let WX overtake the initial Status package.
  if (startupStatusPending && auxiliaryAllowed && statusWaiting) {
    lastStatusAttemptAt=now;
    consoleOut.println("[AUTO] STARTUP STATUS (after POS+COMMENT)");
    if (manualStatusTx()) { startupStatusPending=false; statusDueAt=now+(uint32_t)statusIntervalMin*60000UL; }
    return;
  }
  if (!startupStatusPending && firstPositionDone && auxiliaryAllowed && statusWaiting &&
      (!lastStatusAttemptAt || (uint32_t)(now-lastStatusAttemptAt)>=AUX_TX_GAP_MS)) {
    lastStatusAttemptAt=now;
    consoleOut.println("[AUTO][DUE][STATUS] priority before WX/routine POS");
    if (manualStatusTx()) statusDueAt=now+(uint32_t)statusIntervalMin*60000UL;
    return;
  }
  if (auxiliaryAllowed && wxWaiting &&
      (!lastWxAttemptAt || (uint32_t)(now-lastWxAttemptAt)>=AUX_TX_GAP_MS)) {
    lastWxAttemptAt=now;
    consoleOut.println("[AUTO][DUE][WX] after STATUS");
    if (manualWxTx()) { lastAutoWxAt=now; wxDueAt=now+(uint32_t)wxIntervalMin*60000UL; }
    return;
  }
  if (posWaiting && posAllowed) {
    lastPositionAttemptAt=now;
    consoleOut.println("[AUTO][DUE][POSITION] routine");
    if (manualAprsTx()) positionDueAt=0;
  }
}
char usbLine[192] = {};
size_t usbLineLen = 0;
// Web Configurator ile uyumlu OLED seri komut bildirimleri.
void oledUsbReport();
void oledUsbPreview(uint8_t type);
void oledUsbConfirm();
void oledUsbCancel();
void oledUsbSetSleep(uint8_t mode);
void oledUsbWake();

// GPS diagnostics (definitions follow below before setup).
static void ta1fmGnssStatus();
static void ta1fmGnssPrintBaud();
static void ta1fmProbeAtgm336h();
static void ta1fmGnssManualAtgm336h();
static void ta1fmDiagReport();
static void ta1fmDiagEnableGsv();
static void ta1fmDiagByte(uint8_t b);

static void printCommandHelp(){
  consoleOut.println("[CMDS] help | p | ? | ping | info | version? | live? | radio? | c? | confirm c CALLSIGN");
  consoleOut.println("[CMDS] b | g | r | confirm u | battery? | battery factor? | confirm battery factor 1.0..5.0");
  consoleOut.println("[CMDS] gnss? | gnss baud? | gnss debug | gnss gsv on | gnss probe | gnss model atgm336h (USB only)");
  consoleOut.println("[CMDS] a on|off | f smart|fixed | i 1|3|5|10|15 | k 1|3|5 | x off|15|30|60 | z off|15|30|60 | j off|each|15|30|60");
  consoleOut.println("[CMDS] smart 600,90,45,30,20,15 | motion on|off | batt on|off | smart?");
  consoleOut.println("[CMDS] chip? | chip sx1262|sx1268 | power? | power 1..22 | flash? | confirm flash init (USB only)");
  consoleOut.println("[CMDS] ble? | ble on|off | mode? | mode tracker|digi | digi? | digi lat NUM | digi lon NUM | digi beacon 10|15|30|60 | digi path 1|2");
  consoleOut.println("[CMDS] oled? | oled sh1106|ssd1306 | confirm oled confirm | oled cancel | oled wake | sleep 0..6");
  consoleOut.println("[CMDS] comment TEXT | status TEXT | comment? | status? | t | w | v | symbol /> | parksymbol /P | s car|walker|house");
  consoleOut.println("[CMDS] preset? | preset get 0..3 | preset begin CALL LEN | preset part INDEX CHUNK | confirm preset commit | preset cancel");
  consoleOut.println("[CMDS] notify? | notify save GPIO ON OLED SECS | buzzer? | buzzer on|off|test | telem? | telem on|off|defs|cancel");
  consoleOut.println("[CMDS] msg? | testmsg | testmsg CALL TEXT | msg list | msg clear | msg flash? | msg hello | msg status | msg inbox | msg live | msg cancel");
  consoleOut.println("[CMDS] msg send CALL TEXT | msg send2 CALL TEXT | msg send3 CALL TEXT | msg preview CALL TEXT | msg preview | msg send | msg testack CALL ID");
  consoleOut.println("[CMDS] cfg? | cfg lock? | cfg lock | cfg enable on|off | cfg begin | set KEY VALUE | confirm cfg save | cfg cancel");
  consoleOut.println("[CMDS] bk4 read | bk4 begin SEQ CRC | bk4 part OFFSET HEX | confirm bk4 save | bk4 cancel");
  consoleOut.println("[CMDS] logs? | logs on | logs off | dfu arm | dfu cancel | confirm dfu go | confirm dfu (USB only)");
  consoleOut.println("[CMDS] confirm reboot | confirm factory reset");
  consoleOut.println("[CMDS] Persistent changes: prefix confirm. BLE writes: cfg enable on first. USB cfg transactions also require enable.");
  consoleOut.println("[CMDS] BLE help: use USB help for full list if BLE output is truncated.");
}

void handleUsbCommand(const char *line) {
  if (!strcmp(line,"battery?") || !strcmp(line,"battery factor?")) {
    consoleOut.print("[BATTERY] factor=");consoleOut.println(batteryFactor,4);
    consoleOut.print("[BATTERY] measured=");consoleOut.print(batteryV,3);consoleOut.println(" V");
    consoleOut.println("Usage: battery factor 1.73  (valid range 1.0..5.0; saved to flash)");
    return;
  }
  if (!strncmp(line,"battery factor ",15)) {
    const char* valueText=line+15;char* end=nullptr;
    float value=strtof(valueText,&end);
    if(end==valueText || !end || *end!='\0' || !isfinite(value) || value<1.0f || value>5.0f) {
      consoleOut.println("Usage: battery factor 1.73  (valid range 1.0..5.0)");return;
    }
    const float previous=batteryFactor;batteryFactor=value;
    if(!directWrite()) {batteryFactor=previous;consoleOut.println("[BATTERY] SAVE FAILED; previous factor retained");return;}
    readBattery();
    consoleOut.print("[BATTERY] SAVED factor=");consoleOut.print(batteryFactor,4);
    consoleOut.print(" measured=");consoleOut.print(batteryV,3);consoleOut.println(" V");
    return;
  }
  if (!strcmp(line, "gnss?")) { ta1fmGnssStatus(); ta1fmDiagReport(); return; }
  if (!strcmp(line, "gnss baud?")) { ta1fmGnssPrintBaud(); return; }
  if (!strcmp(line, "gnss debug")) { ta1fmDiagReport(); return; }
  if (!strcmp(line, "gnss gsv on")) { ta1fmDiagEnableGsv(); return; }
  if (!strcmp(line, "gnss probe")) { ta1fmProbeAtgm336h(); return; }
  if (!strcmp(line, "gnss model atgm336h")) { ta1fmGnssManualAtgm336h(); return; }

  if (!strcmp(line, "version?")) { consoleOut.print("VERSION|"); consoleOut.print(FW_VERSION); consoleOut.print("|"); consoleOut.println(FW_CHANNEL); return; }
  if (!strcmp(line, "dfu")) {
    consoleOut.println("[DFU] USB command: entering AdaDFU now. Keep power on.");
    Serial.flush();
    delay(200);
    enterOTADfu();
    return;
  }
  if (ta1fmPresetCommand(line,false)) return;
  if (ta1fmAddonCommand(line,false)) return;
  if (ta1fmMessageUsb(line)) return;
  if (strcmp(line, "chip?") == 0) {
    consoleOut.print("[CHIP] selected="); consoleOut.print(loraChipName());
    consoleOut.print(" saved="); consoleOut.println(directActive ? "DIRECT" : "RAM ONLY");
    consoleOut.println("[CHIP] Degistirmek icin: chip sx1262 | chip sx1268. Sonra USB'den restart.");
    return;
  }
  if (strcmp(line, "chip sx1262") == 0 || strcmp(line, "chip sx1268") == 0) {
    const uint8_t target = strcmp(line, "chip sx1262") == 0 ? CHIP_SX1262 : CHIP_SX1268;
    if (!directActive) {
      // Automatic first-boot initialization may have failed; allow a RAM-only
      // chip choice without touching flash.
      loraChip = target;
      consoleOut.println("[CHIP] RAM ONLY - storage inactive; inspect flash? status");
      return;
    }
    if (loraChip == target) { consoleOut.println("[CHIP] Zaten secili"); return; }
    uint8_t previous = loraChip; loraChip = target;
    if (!directWrite()) { loraChip = previous; consoleOut.println("[CHIP] SAVE FAILED; old selection retained"); return; }
    if(radio)radio->standby();
    loraReady=false;loraRecoverySuppressed=true;
    consoleOut.print("[CHIP] SAVED: "); consoleOut.print(loraChipName());
    consoleOut.println(" - etki icin cihazi yeniden baslatin");
    return;
  }

  if(strcmp(line,"mode?")==0 || strcmp(line,"digi?")==0 || strcmp(line,"ble?")==0){
    consoleOut.print("[V23] mode=");consoleOut.print(stationMode?"DIGI":"TRACKER");
    consoleOut.print(" BLE=");consoleOut.print(bleEnabled?"ON":"OFF");
    consoleOut.print(" DIGImin=");consoleOut.print(digiBeaconMin);
    consoleOut.print(" PATH=");consoleOut.print(digiPath);
    consoleOut.print(" LAT=");consoleOut.print(digiLatE5/100000.0,5);
    consoleOut.print(" LON=");consoleOut.println(digiLonE5/100000.0,5);
    printDigiCounters();
    return;
  }
  if(!strncmp(line,"ble ",4)){
    if(strcmp(line+4,"on") && strcmp(line+4,"off")){consoleOut.println("Usage: ble on|off");return;}
    bool prev=bleEnabled;bleEnabled=!strcmp(line+4,"on");
    if(!directWrite()){bleEnabled=prev;consoleOut.println("[BLE] SAVE FAILED");return;}
    bleApplyRadioState();consoleOut.println(bleEnabled?"[BLE] ON SAVED":"[BLE] OFF SAVED");return;
  }
  if(!strncmp(line,"mode ",5)){
    if(strcmp(line+5,"tracker") && strcmp(line+5,"digi")){consoleOut.println("Usage: mode tracker|digi");return;}
    uint8_t v=(!strcmp(line+5,"digi"))?1:0;
    if(v==1 && (!callsignValid || !digiLatE5 || !digiLonE5)){
      consoleOut.println("[DIGI] Set valid callsign and BOTH coordinates first");return;
    }
    uint8_t prev=stationMode;stationMode=v;
    if(!directWrite()){stationMode=prev;consoleOut.println("[MODE] SAVE FAILED");return;}
    digiNextBeacon=0;resetAutoTimers();
    consoleOut.println(stationMode?"[MODE] FIXED DIGI":"[MODE] TRACKER");return;
  }
  if(!strncmp(line,"digi beacon ",12)){
    int v=atoi(line+12);
    if(v!=10 && v!=15 && v!=30 && v!=60){consoleOut.println("Usage: digi beacon 10|15|30|60");return;}
    uint8_t prev=digiBeaconMin;digiBeaconMin=(uint8_t)v;
    if(!directWrite()){digiBeaconMin=prev;consoleOut.println("[DIGI] SAVE FAILED");return;}
    digiNextBeacon=0;consoleOut.println("[DIGI] beacon interval saved");return;
  }
  if(!strncmp(line,"digi path ",10)){
    int v=atoi(line+10);
    if(v!=1 && v!=2){consoleOut.println("Usage: digi path 1|2");return;}
    uint8_t prev=digiPath;digiPath=(uint8_t)v;
    if(!directWrite()){digiPath=prev;consoleOut.println("[DIGI] SAVE FAILED");return;}
    consoleOut.println("[DIGI] path saved");return;
  }
  if(!strncmp(line,"digi lat ",9) || !strncmp(line,"digi lon ",9)){
    bool isLat=line[5]=='l' && line[6]=='a';
    const char* p=line+9;char* end=nullptr;
    double v=strtod(p,&end);
    if(!end||end==p||*end!='\0'||!isfinite(v)||fabs(v)>(isLat?90.0:180.0)){
       consoleOut.println("Usage: digi lat 40.97500 / digi lon 27.50400");return;
    }
    int32_t scaled=(int32_t)lround(v*100000.0);
    int32_t prev=isLat?digiLatE5:digiLonE5;
    if(isLat)digiLatE5=scaled;else digiLonE5=scaled;
    if(!directWrite()){
      if(isLat)digiLatE5=prev;else digiLonE5=prev;
      consoleOut.println("[DIGI] SAVE FAILED");return;
    }
    digiNextBeacon=0;consoleOut.println("[DIGI] coordinate saved");return;
  }
  if (strcmp(line, "oled?") == 0) { oledUsbReport(); return; }
  if (strcmp(line, "oled wake") == 0) { oledUsbWake(); return; }
  if (strcmp(line, "oled confirm") == 0) { oledUsbConfirm(); return; }
  if (strcmp(line, "oled cancel") == 0) { oledUsbCancel(); return; }
  if (strcmp(line, "oled sh1106") == 0) { oledUsbPreview(1); return; }
  if (strcmp(line, "oled ssd1306") == 0) { oledUsbPreview(2); return; }
  if (strncmp(line, "sleep ", 6) == 0) {
    const char *v=line+6;
    if (strlen(v)==1 && *v>='0' && *v<='6') oledUsbSetSleep((uint8_t)(*v-'0'));
    else consoleOut.println("[OLED] Kullanim: sleep 0..6");
    return;
  }
  if (strcmp(line,"flash?")==0) {directInfo();return;}
  if (strcmp(line,"flash init")==0) {
    if (directActive) {consoleOut.println("[DIRECT] Already active");return;}
    consoleOut.println("[DIRECT] USER REQUEST: initialize current RAM settings (1 page write)");
    directActive=true;
    if (directWrite()) {
      configStorageOK = true;
      consoleOut.println("[DIRECT] INIT OK; power cycle and verify with p and flash?");
    } else {
      directActive=false;
      configStorageOK=false;
      consoleOut.println("[DIRECT] INIT FAILED");
    }
    return;
  }
  if (strncmp(line, "c ", 2) == 0) {
    char call[12] = {};
    const char *p = line + 2;
    const size_t len = strlen(p);
    if (len >= sizeof(call)) { consoleOut.println("[CALL] Too long"); return; }
    for (size_t i = 0; i < len; ++i) call[i] = (char)toupper((unsigned char)p[i]);
    if (!validateCall(call)) { consoleOut.println("[CALL] Invalid callsign; example: TA1FM-7"); return; }
    const bool firstValidCall = !callsignValid;
    if (!storeCallsign(call)) {
      consoleOut.println("[CALL] SAVE FAILED; previous stored call unchanged");
      return;
    }
    consoleOut.println("[CALL] Saved");
    if (firstValidCall) {
      autoWxMode = 1;
      resetAutoTimers();
      consoleOut.println(saveAutoSettings() ?
          "[AUTO] ON (first callsign saved)" : "[AUTO] ON, SAVE FAILED");
    }
  } else if (strncmp(line, "power ", 6) == 0) {
    const char *v=line+6;
    if (strlen(v)>0 && strlen(v)<=2 && strspn(v,"0123456789")==strlen(v) && validTxPower(atoi(v))) changeTxPower((int8_t)atoi(v));
    else consoleOut.println("Usage: power 1..22");
  } else if (strncmp(line,"smart ",6)==0) {
    // smart 600,90,45,30,20,15   (seconds; fixed 7/10/20/49/60/90 km/h)
    uint16_t proposed[6]={}; char extra=0;
    int a[6]={};
    if (sscanf(line+6,"%d,%d,%d,%d,%d,%d%c",&a[0],&a[1],&a[2],&a[3],&a[4],&a[5],&extra)!=6) {
      consoleOut.println("Usage: smart 600,90,45,30,20,15"); return;
    }
    for (uint8_t i=0;i<6;++i) {
      if (a[i]<10 || a[i]>3600) { consoleOut.println("[SMART] 10..3600 seconds required");return; }
      proposed[i]=(uint16_t)a[i];
    }
    if (!validSmartIntervals(proposed)) { consoleOut.println("[SMART] Invalid: intervals must decrease with speed"); return; }
    uint16_t old[6]; memcpy(old,smartIntervalsSec,sizeof(old));
    memcpy(smartIntervalsSec,proposed,sizeof(smartIntervalsSec));
    if (!saveSmartSettings()) { memcpy(smartIntervalsSec,old,sizeof(old));consoleOut.println("[SMART] SAVE FAILED"); }
    else consoleOut.println("[SMART] intervals saved");
  } else if (strncmp(line,"motion ",7)==0) {
    if (strcmp(line+7,"on") && strcmp(line+7,"off")) {consoleOut.println("Usage: motion on|off");return;}
    bool old=beaconOnFirstMove; beaconOnFirstMove=strcmp(line+7,"on")==0;
    if (!saveSmartSettings()) {beaconOnFirstMove=old;consoleOut.println("[SMART] SAVE FAILED");}
    else consoleOut.println("[SMART] first movement saved");
  } else if (strncmp(line,"batt ",5)==0) {
    if (strcmp(line+5,"on") && strcmp(line+5,"off")) {consoleOut.println("Usage: batt on|off");return;}
    bool old=beaconBatteryVoltage; beaconBatteryVoltage=strcmp(line+5,"on")==0;
    if (!saveSmartSettings()) {beaconBatteryVoltage=old;consoleOut.println("[BATT] SAVE FAILED");}
    else consoleOut.println("[BATT] beacon option saved");
  } else if (strcmp(line,"smart?")==0) {
    consoleOut.print("[SMART] rates=");
    for(uint8_t i=0;i<6;++i){if(i)consoleOut.print(',');consoleOut.print(smartIntervalsSec[i]);}
    consoleOut.print(" motion="); consoleOut.print(beaconOnFirstMove?"on":"off");
    consoleOut.print(" batt="); consoleOut.println(beaconBatteryVoltage?"on":"off");
  } else if (strcmp(line, "power?") == 0) {
    consoleOut.print("[TXPOWER] "); consoleOut.print(loraTxPowerDbm); consoleOut.println(" dBm");
  } else if (strcmp(line, "t") == 0) {
    manualAprsTx();
  } else if (strcmp(line, "w") == 0) {
    manualWxTx();
  } else if (strncmp(line, "a ", 2) == 0) {
    const char *v = line + 2;
    if (strcmp(v,"off") == 0) autoWxMode = 0;
    else if (strcmp(v,"on") == 0 || strcmp(v,"parked") == 0 ||
             strcmp(v,"always") == 0) autoWxMode = 1;
    else { consoleOut.println("Usage: a on|off"); return; }
    resetAutoTimers();
    consoleOut.print("[AUTO] mode="); consoleOut.println(modeName(autoWxMode));
    consoleOut.println(saveAutoSettings() ? "[AUTO] saved" : "[AUTO] SAVE FAILED");
  } else if (strncmp(line, "x ", 2) == 0) {
    if (!(strcmp(line+2,"off") == 0 || strcmp(line+2,"15") == 0 ||
          strcmp(line+2,"30") == 0 || strcmp(line+2,"60") == 0)) {
      consoleOut.println("Usage: x off|15|30|60"); return;
    }
    wxIntervalMin = strcmp(line+2,"off") == 0 ? 0 : (uint8_t)atoi(line+2);
    wxDueAt = wxIntervalMin ? millis() + (uint32_t)wxIntervalMin*60000UL : 0;
    consoleOut.println(saveAutoSettings() ? "[WX] interval saved" : "[WX] SAVE FAILED");
  } else if (strncmp(line, "k ", 2) == 0) {
    if (!(strcmp(line+2,"1") == 0 || strcmp(line+2,"3") == 0 || strcmp(line+2,"5") == 0)) {
      consoleOut.println("Usage: k 1|3|5"); return;
    }
    parkWaitMin = (uint8_t)atoi(line + 2);
    resetAutoTimers();
    consoleOut.println(saveAutoSettings() ? "[AUTO] Park minutes saved" : "[AUTO] SAVE FAILED");
  } else if (strncmp(line,"parksymbol ",11)==0) {
    const char* v=line+11;
    if (strlen(v)!=2 || (v[0]!='/' && v[0]!='\\') || v[1]<'!' || v[1]>'~') {
      consoleOut.println("[PARK SYMBOL] Usage: parksymbol \\P");return;
    }
    uint8_t prevTable=parkedSymbolTable;char prevIcon=parkedSymbol;
    parkedSymbolTable=(uint8_t)v[0];parkedSymbol=v[1];
    if (!saveAutoSettings()) {parkedSymbolTable=prevTable;parkedSymbol=prevIcon;consoleOut.println("[PARK SYMBOL] SAVE FAILED");}
    else {consoleOut.print("[PARK SYMBOL] SAVED ");consoleOut.print((char)parkedSymbolTable);consoleOut.println(parkedSymbol);}
  } else if (strncmp(line,"symbol ",7)==0) {
    const char *v = line+7;
    if (strlen(v)!=2 || (v[0]!='/' && v[0]!='\\') || v[1]<'!' || v[1]>'~') {
      consoleOut.println("[SYMBOL] Usage: symbol />  (2 karakter)"); return;
    }
    uint8_t oldTable=positionSymbolTable; char oldSymbol=positionSymbol;
    positionSymbolTable=(uint8_t)v[0]; positionSymbol=v[1];
    if (!saveAutoSettings()) { positionSymbolTable=oldTable;positionSymbol=oldSymbol;consoleOut.println("[SYMBOL] SAVE FAILED");}
    else {consoleOut.print("[SYMBOL] SAVED ");consoleOut.print(positionSymbolTable);consoleOut.println(positionSymbol);}
  } else if (strncmp(line, "s ", 2) == 0) {
    const char *v = line + 2;
    if (strcmp(v,"car") == 0) selectSymbol(0);
    else if (strcmp(v,"walker") == 0) selectSymbol(1);
    else if (strcmp(v,"house") == 0) selectSymbol(2);
    else { consoleOut.println("Usage: s car|walker|house"); return; }
    consoleOut.println(saveAutoSettings() ? "[SYMBOL] saved" : "[SYMBOL] SAVE FAILED");
  } else if (strncmp(line, "comment ", 8) == 0) {
    const char *v=line+8;
    if (!validText(v)) { consoleOut.println("[COMMENT] ASCII 1..62 chars; no | or ~"); return; }
    strncpy(commentText,v,sizeof(commentText)-1); commentText[sizeof(commentText)-1]=0;
    lastCommentTxAt=0;
    consoleOut.println(saveBeaconSettings() ? "[COMMENT] saved" : "[COMMENT] SAVE FAILED");
  } else if (strncmp(line, "status ", 7) == 0) {
    const char *v=line+7;
    if (!validText(v)) { consoleOut.println("[STATUS TEXT] ASCII 1..62 chars; no | or ~"); return; }
    strncpy(statusText,v,sizeof(statusText)-1); statusText[sizeof(statusText)-1]=0;
    consoleOut.println(saveBeaconSettings() ? "[STATUS TEXT] saved" : "[STATUS TEXT] SAVE FAILED");
  } else if (strcmp(line, "comment?") == 0) {
    consoleOut.print("[COMMENT] "); consoleOut.println(commentText);
  } else if (strcmp(line, "status?") == 0) {
    consoleOut.print("[STATUS TEXT] "); consoleOut.println(statusText);
  } else if (strcmp(line, "v") == 0) {
    manualStatusTx();
  } else if (strncmp(line, "z ", 2) == 0) {
    if (strcmp(line+2,"off")==0) statusIntervalMin=0;
    else if (strcmp(line+2,"15")==0) statusIntervalMin=15;
    else if (strcmp(line+2,"30")==0) statusIntervalMin=30;
    else if (strcmp(line+2,"60")==0) statusIntervalMin=60;
    else { consoleOut.println("Usage: z off|15|30|60"); return; }
    statusDueAt=statusIntervalMin ? millis()+(uint32_t)statusIntervalMin*60000UL : 0;
    consoleOut.println(saveBeaconSettings()?"[STATUS] interval saved":"[STATUS] SAVE FAILED");
  } else if (strncmp(line,"j ",2)==0) {
    if (strcmp(line+2,"off")==0) commentIntervalMin=0;
    else if (strcmp(line+2,"each")==0) commentIntervalMin=1;
    else if (strcmp(line+2,"15")==0) commentIntervalMin=15;
    else if (strcmp(line+2,"30")==0) commentIntervalMin=30;
    else if (strcmp(line+2,"60")==0) commentIntervalMin=60;
    else { consoleOut.println("Usage: j off|each|15|30|60"); return; }
    lastCommentTxAt=0;
    consoleOut.println(saveBeaconSettings()?"[COMMENT] interval saved":"[COMMENT] SAVE FAILED");
  } else if (strncmp(line,"f ",2)==0) {
    if (strcmp(line+2,"smart")==0) positionMode=1;
    else if (strcmp(line+2,"fixed")==0) positionMode=0;
    else { consoleOut.println("Usage: f smart|fixed"); return; }
    positionDueAt=0;
    consoleOut.println(saveBeaconSettings()?"[POS] mode saved":"[POS] SAVE FAILED");
  } else if (strncmp(line,"i ",2)==0) {
    uint8_t val=0;
    if (strcmp(line+2,"1")==0) val=1;
    else if (strcmp(line+2,"3")==0) val=3;
    else if (strcmp(line+2,"5")==0) val=5;
    else if (strcmp(line+2,"10")==0) val=10;
    else if (strcmp(line+2,"15")==0) val=15;
    else { consoleOut.println("Usage: i 1|3|5|10|15"); return; }
    fixedPositionMin=val;
    consoleOut.println(saveBeaconSettings()?"[POS] fixed interval saved":"[POS] SAVE FAILED");
  } else if (strcmp(line, "p") == 0 || strcmp(line, "?") == 0) {
    oledUsbReport();
    consoleOut.print("[STATUS] Call: "); consoleOut.println(stationCall);
    consoleOut.print("[STATUS] GPS fix: "); consoleOut.println(gpsFix() ? "YES" : "NO");
    consoleOut.print("[STATUS] LoRa CHIP: "); consoleOut.println(loraChipName());
    consoleOut.print("[STATUS] LoRa RX: "); consoleOut.println(loraReady ? "OK" : "ERROR");
    consoleOut.print("[TXPOWER] "); consoleOut.print(loraTxPowerDbm); consoleOut.println(" dBm");
    consoleOut.print("[STATUS] TX count: "); consoleOut.println(txSuccesses);
    consoleOut.print("[STATUS] WX TX count: "); consoleOut.println(wxSuccesses);
    consoleOut.print("[AUTO] mode="); consoleOut.print(modeName(autoWxMode));
    consoleOut.print(" POS="); consoleOut.print(positionMode?"SMART":"FIXED");
    consoleOut.print(" FIXEDmin="); consoleOut.print(fixedPositionMin);
    consoleOut.print(" WXmin="); consoleOut.print(wxIntervalMin);
    consoleOut.print(" STATUSmin="); consoleOut.print(statusIntervalMin);
    consoleOut.print(" COMMENTmin="); consoleOut.print(commentIntervalMin);
    consoleOut.print(" ParkMin="); consoleOut.print(parkWaitMin);
    consoleOut.print(" Symbol="); consoleOut.print(positionSymbolTable); consoleOut.print(positionSymbol);
    consoleOut.print(" ParkSymbol="); consoleOut.print((char)parkedSymbolTable); consoleOut.println(parkedSymbol);
    consoleOut.print("[SMART] rates=");
    for(uint8_t i=0;i<6;++i){if(i)consoleOut.print(',');consoleOut.print(smartIntervalsSec[i]);}
    consoleOut.print(" motion="); consoleOut.print(beaconOnFirstMove?"on":"off");
    consoleOut.print(" batt="); consoleOut.println(beaconBatteryVoltage?"on":"off");
    consoleOut.print("[TEXT] Comment: "); consoleOut.println(commentText);
    consoleOut.print("[TEXT] Status: "); consoleOut.println(statusText);
    consoleOut.print("[RX] Last heard: "); consoleOut.println(lastHeardCall);
    consoleOut.print("[AUTO] MOVING="); consoleOut.print(movingConfirmed);
    consoleOut.print(" PARKED="); consoleOut.println(parkedConfirmed);
    consoleOut.print("[GPS SPEED] ");
    if (gps.speed.isValid()) {
      consoleOut.print(gps.speed.kmph(), 1);
      consoleOut.print(" km/h, age="); consoleOut.print(gps.speed.age());
      consoleOut.println(" ms");
    } else consoleOut.println("INVALID (park counter paused)");
    consoleOut.print("[PARK TIMER] ");
    if (autoWxMode == 0 || !gpsFix() || !gps.speed.isValid() || gps.speed.age() >= 5000)
      consoleOut.println("WAIT GPS/SPEED");
    else {
      const uint32_t elapsed = (uint32_t)(millis() - (lastMotionSeenAt ? lastMotionSeenAt : autoEnabledAt)) / 1000UL;
      consoleOut.print(elapsed); consoleOut.print(" / ");
      consoleOut.print((uint32_t)parkWaitMin * 60UL); consoleOut.println(" s");
    }
    // [V23] is retained intentionally: existing USB web panel parses this protocol marker.
    consoleOut.print("[V23] mode=");consoleOut.print(stationMode?"DIGI":"TRACKER");
    consoleOut.print(" BLE=");consoleOut.print(bleEnabled?"ON":"OFF");
    consoleOut.print(" DIGImin=");consoleOut.print(digiBeaconMin);
    consoleOut.print(" PATH=");consoleOut.print(digiPath);
    consoleOut.print(" LAT=");consoleOut.print(digiLatE5/100000.0,5);
    consoleOut.print(" LON=");consoleOut.println(digiLonE5/100000.0,5);
    if(stationMode==1) printDigiCounters();
    printCommandHelp();
  } else if (line[0]) {
    consoleOut.print("[USB] Unknown command: "); consoleOut.println(line);
  }
}


bool buttonRaw = HIGH;
bool buttonStable = HIGH;
bool longHandled = false;
uint32_t buttonChangedAt = 0;
uint32_t pressBeganAt = 0;
uint32_t lastUserAction = 0;
uint32_t lastDraw = 0;
uint32_t lastBattery = 0;
uint32_t lastBme = 0;
uint32_t lastBmeProbe = 0;
uint32_t lastLog = 0;
bool bmeAbsentLogged = false;  // BME absent: log only on missing->present->missing transitions.
bool gpsLogInitialized = false;
bool lastGpsFixLogged = false;
uint32_t messageUntil = 0;
const char *message = nullptr;

bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

void probeBme() {
  if (bmeReady) return;
  const uint8_t addrs[] = { 0x76, 0x77 };
  for (uint8_t i = 0; i < 2; ++i) {
    uint8_t addr = addrs[i];
    if (!i2cPresent(addr)) continue;
    if (bme.begin(addr, &Wire)) {
      bmeReady = true;
      bmeAddress = addr;
      bmeValuesOK = false;
      bmeAbsentLogged = false;
      consoleOut.print("BME280 hazir, I2C adresi: 0x");
      consoleOut.println(addr, HEX);
      return;
    }
  }
  if(!bmeAbsentLogged){
    bmeAbsentLogged=true;
    consoleOut.println("BME280 bulunamadi; BME menusu gizli.");
  }
}

void readBme() {
  if (!bmeReady) return;
  float t = bme.readTemperature();
  float h = bme.readHumidity();
  float p = bme.readPressure() / 100.0f;
  if (isfinite(t) && isfinite(h) && isfinite(p) &&
      t > -45.0f && t < 90.0f && h >= 0.0f && h <= 100.0f &&
      p > 300.0f && p < 1200.0f) {
    tempC = t;
    humidity = h;
    pressureHPa = p;
    bmeValuesOK = true;
    lastBmeGoodAt = millis();
  } else {
    bmeValuesOK = false;
    bmeReady = false;
    bmeAddress = 0;
    consoleOut.println("BME280 okuma hatasi; tekrar aranacak.");
    if (page == PAGE_BME) page = PAGE_MENU;
  }
}

void readBattery() {
  // V0.2'de fiziksel cihazda calisan yaklasik kalibrasyon.
  // Gercek dogruluk icin multimetreyle ayrica kalibre edilecek.
  uint32_t total = 0;
  for (uint8_t i = 0; i < 8; ++i) total += analogRead(VBAT_PIN);
  batteryV = (total / 8.0f) * (3.0f / 4095.0f) * batteryFactor;
}

// MiniMesh wiring is shared; OLED modules may use either 0x3C or 0x3D.
// Return 0 when no known address responds.
static uint8_t ta1fmFindOledAddress() {
  if (i2cPresent(0x3C)) return 0x3C;
  if (i2cPresent(0x3D)) return 0x3D;
  return 0;
}

// Read the controller status byte using the same I2C register-0 probe used
// by the ss_oled/BitBang_I2C controller detector. For our 128x64 panels,
// 0x08 = SH1106 and 0x06 = SSD1306. Unknown/cloned controllers return 0
// so the previously saved/manual setting is retained.
static uint8_t ta1fmProbeOledController(uint8_t address) {
  uint8_t status = 0;
  Wire.beginTransmission(address);
  Wire.write((uint8_t)0x00);
  if (Wire.endTransmission() != 0) return 0;
  const uint8_t received = (uint8_t)Wire.requestFrom((uint8_t)address, (uint8_t)1);
  if (received != 1 || !Wire.available()) return 0;
  status = (uint8_t)Wire.read();
  // Match the established ss_oled probe: ignore display ON/OFF (bit 6),
  // then identify SH1106 (0x08) or SSD1306 128x64 (0x06).
  status &= 0xBF;
  if (status == 0x08) return 1; // SH1106
  if (status == 0x06) return 2; // SSD1306 128x64
  return 0;
}

void initOled(uint8_t type) {
  oledSleeping = false;
  oledReady = false;
  gfx = nullptr;

  const bool autoDetectNow = oledAutoDetectOnNextInit;
  oledAutoDetectOnNextInit = false; // one-shot: never affect manual preview/selection

  const uint8_t foundAddress = ta1fmFindOledAddress();
  if (!foundAddress) {
    oledType = type;
    consoleOut.println("[OLED] I2C OLED not found at 0x3C/0x3D.");
    return;
  }
  oledAddress = foundAddress;

  if (autoDetectNow) {
    const uint8_t detectedType = ta1fmProbeOledController(oledAddress);
    if (detectedType == 1 || detectedType == 2) {
      type = detectedType;
      consoleOut.print("[OLED AUTO] Controller detected: ");
      consoleOut.println(type == 1 ? "SH1106" : "SSD1306");
    } else {
      consoleOut.print("[OLED AUTO] Controller probe inconclusive; keeping saved driver: ");
      consoleOut.println(type == 1 ? "SH1106" : "SSD1306");
    }
  }

  oledType = type;
  consoleOut.print("[OLED] I2C address=0x"); consoleOut.println(oledAddress, HEX);
  if (type == 1) {
    oledReady = sh.begin(oledAddress, true);
    if (oledReady) gfx = &sh;
  } else {
    oledReady = ss.begin(SSD1306_SWITCHCAPVCC, oledAddress);
    if (oledReady) gfx = &ss;
  }
  consoleOut.println(oledReady ? "OLED hazir" : "OLED baslatma basarisiz");
}

// V0.9.14: OLED web komutlari. Yanlis secimde kayit degismez.
// Bu fonksiyonlar dogrudan flash A/B kayit sistemini kullanir.
void oledUsbReport() {
  consoleOut.print("[OLED] driver=");
  consoleOut.print(oledType == 1 ? "sh1106" : "ssd1306");
  consoleOut.print(" sleep="); consoleOut.print(oledSleepMode);
  consoleOut.print(" ready="); consoleOut.print(oledReady ? 1 : 0);
  consoleOut.print(" preview="); consoleOut.println(page == PAGE_OLED_CONFIRM ? 1 : 0);
}
void oledUsbCancel() {
  if (page == PAGE_OLED_CONFIRM && oledPreviewFromUsb) {
    initOled(previousOledType);
    pendingOledType = previousOledType;
    page = PAGE_MAIN;
    oledPreviewFromUsb = false;
    wakeOled();
    consoleOut.println("[OLED] ONIZLEME IPTAL; onceki surucuye donuldu");
  } else {
    consoleOut.println("[OLED] IPTAL EDILECEK WEB ONIZLEMESI YOK");
  }
  oledUsbReport();
}
void oledUsbPreview(uint8_t type) {
  if (page == PAGE_OLED_CONFIRM && !oledPreviewFromUsb) {
    consoleOut.println("[OLED] Once fiziksel ekran onay menusunu bitirin"); return;
  }
  if (page == PAGE_OLED_CONFIRM) oledUsbCancel();
  if (type == oledType) {
    consoleOut.println("[OLED] SURUCU DEGISMEDI"); oledUsbReport(); return;
  }
  previousOledType = oledType;
  pendingOledType = type;
  initOled(type);
  if (!oledReady) {
    initOled(previousOledType);
    pendingOledType = previousOledType;
    consoleOut.println("[OLED] ONIZLEME BASLATILAMADI; eski surucuye donuldu");
    oledUsbReport(); return;
  }
  oledConfirmStarted = millis();
  oledConfirmWindowMs = 20000UL;
  oledPreviewFromUsb = true;
  page = PAGE_OLED_CONFIRM;
  wakeOled();
  consoleOut.println("[OLED] ONIZLEME 20 saniye; ekrani kontrol edin ve oled confirm gonderin");
  oledUsbReport();
}
void oledUsbConfirm() {
  if (page != PAGE_OLED_CONFIRM || !oledPreviewFromUsb) {
    consoleOut.println("[OLED] ONAYLANACAK WEB ONIZLEMESI YOK"); return;
  }
  if ((uint32_t)(millis() - oledConfirmStarted) >= oledConfirmWindowMs || !oledReady) {
    oledUsbCancel(); return;
  }
  if (!directActive) {
    consoleOut.println("[OLED] DIRECT FLASH AKTIF DEGIL; kayit yapilmadi");
    oledUsbCancel(); return;
  }
  if (saveConfig()) {
    consoleOut.println("[OLED] DRIVER SAVED");
  } else {
    initOled(previousOledType);
    consoleOut.println("[OLED] DRIVER SAVE FAILED; eski surucuye donuldu");
  }
  page = PAGE_MAIN;
  oledPreviewFromUsb = false;
  wakeOled();
  oledUsbReport();
}
void oledUsbSetSleep(uint8_t mode) {
  if (page == PAGE_OLED_CONFIRM) {
    consoleOut.println("[OLED] Onizlemeyi once onaylayin veya iptal edin");return;
  }
  if (mode>6) return;
  if (!directActive) {
    consoleOut.println("[OLED] DIRECT FLASH AKTIF DEGIL; kayit engellendi"); return;
  }
  if (mode == oledSleepMode) {
    consoleOut.println("[OLED] SURE DEGISMEDI");oledUsbReport();return;
  }
  const uint8_t oldMode = oledSleepMode;
  oledSleepMode = mode;
  if (!saveSleepMode()) {
    oledSleepMode = oldMode;
    consoleOut.println("[OLED] SLEEP SAVE FAILED; eski sure korundu");
    oledUsbReport();return;
  }
  page=PAGE_MAIN;
  wakeOled();
  consoleOut.println("[OLED] SLEEP SAVED");
  oledUsbReport();
}
void oledUsbWake() {
  wakeOled();
  consoleOut.println("[OLED] EKRAN UYANDIRILDI");
  oledUsbReport();
}

void oledFlush() {
  if (oledSleeping) return;
  if (oledType == 1) sh.display();
  else ss.display();
}

void showMessage(const char *txt, uint32_t duration) {
  message = txt;
  messageUntil = millis() + duration;
}

static bool ta1fmGnssQualityOK();
bool gpsFix() {
  return gps.location.isValid() && gps.location.age() < 10000 && ta1fmGnssQualityOK();
}

bool gpsTimeFresh() {
  return gps.time.isValid() && gps.time.age() < 10000;
}

void drawTime() {
  gfx->setCursor(78, 0);
  if (!gpsTimeFresh()) {
    gfx->print("--:--:--");
    return;
  }
  int hh = ((int)gps.time.hour() + utcOffset + 24) % 24;
  char s[10];
  snprintf(s, sizeof(s), "%02d:%02d:%02d", hh,
           (int)gps.time.minute(), (int)gps.time.second());
  gfx->print(s);
}

uint8_t menuCount() { return bmeReady ? 15 : 14; }

const char *menuItem(uint8_t item) {
  if(item==0)return "MESSAGES";
  if(item==1)return "QUICK MSG";
  item=(uint8_t)(item-1); // all existing menu entries keep their names/actions
  if (bmeReady) {
    switch (item) {
      case 0: return "MESSAGES";
      case 1: return "BME280 WX";
      case 2: return "AUTO BEACON";
      case 3: return "POS SYMBOL";
      case 4: return "UTC OFFSET";
      case 5: return "DISPLAY";
      case 6: return "OLED TIMER";
      case 7: return "TX POWER";
      case 8: return "BLE ON/OFF";
      case 9: return "LORA INFO";
      case 10: return "DEVICE INFO";
      case 11: return "SYSTEM STATUS";
      case 12: return "DFU MODE";
      default: return "EXIT";
    }
  }
  switch (item) {
    case 0: return "MESSAGES";
    case 1: return "AUTO BEACON";
    case 2: return "POS SYMBOL";
    case 3: return "UTC OFFSET";
    case 4: return "DISPLAY";
    case 5: return "OLED TIMER";
    case 6: return "TX POWER";
    case 7: return "BLE ON/OFF";
    case 8: return "LORA INFO";
    case 9: return "DEVICE INFO";
    case 10: return "SYSTEM STATUS";
    case 11: return "DFU MODE";
    default: return "EXIT";
  }
}

void showIntro() {
  if (!oledReady || !gfx) return;
  gfx->fillScreen(0);
  gfx->setTextSize(2);
  gfx->setTextColor(SSD1306_WHITE);
  gfx->setCursor(29, 4); gfx->print("TA1FM");
  gfx->setTextSize(1);
  gfx->setCursor(24, 29); gfx->print("LoRa Tracker");
  gfx->setCursor(19, 43); gfx->print("nRF52840 APRS");
  gfx->setCursor(48, 55); gfx->print("V" FW_VERSION);
  oledFlush();
}

// OLED inbox: prefer whole-word lines, fall back to fixed-width on long words.
// 128px SH1106/SSD1306 at TextSize(1) -> maximum 21 columns per row.
static void ta1fmOledDrawWrappedMessage(const char* msg) {
  const size_t n=strnlen(msg,67);
  size_t at=0;
  for(uint8_t row=0;row<4 && at<n;row++) {
    while(at<n && msg[at]==' ')at++;
    if(at>=n)break;
    const size_t remaining=n-at;
    size_t take=remaining>21 ? 21 : remaining;
    if(remaining>21) {
      for(size_t p=take;p>16;p--) if(msg[at+p-1]==' ') {take=p-1;break;}
    }
    gfx->setCursor(0,(int16_t)(25+row*10));
    for(size_t k=0;k<take;k++)gfx->write((uint8_t)msg[at+k]);
    at+=take;
  }
}
void drawOled() {
  if (!oledReady || !gfx || oledSleeping) return;
  gfx->fillScreen(0);
  gfx->setTextColor(SSD1306_WHITE);
  gfx->setTextSize(1);
  gfx->setCursor(0, 0);
  gfx->print(stationCall);  // NOCALL until user saves a valid callsign
  // 2-character unread marker fits between callsign and clock.
  if (page == PAGE_MAIN && ta1fmUnread) {
    gfx->setCursor(60, 0); gfx->print('M');
    if (ta1fmUnread < 10) gfx->print(ta1fmUnread);
    else gfx->print('+');
  }
  if (page == PAGE_MAIN) drawTime();
  else {
    // 7 karakter * 6 px = 42 px; 84 + 42 = 126 <= 128.
    // 91 px'de son karakter otomatik alt satira tasiyordu.
    gfx->setCursor(84, 0);
    gfx->print("V" FW_VERSION);
  }
  gfx->drawLine(0, 10, 127, 10, SSD1306_WHITE);

  if (message && (int32_t)(messageUntil - millis()) > 0) {
    gfx->setCursor(0, 25);
    gfx->print(message);
    gfx->setCursor(0, 48);
    gfx->print(callsignValid ? "MANUAL TX" : "TX BLOCKED");
    oledFlush();
    return;
  }
  message = nullptr;

  // Temporary NEW message overlay. Leaves OLED's existing menu and sleep
  // policy intact; restores the sleeping state after configured interval.
  if(ta1fmOledNoticeActive && ta1fmInboxCount){
    const uint8_t index=(uint8_t)((ta1fmInboxNext+TA1FM_MSG_CAPACITY-1)%TA1FM_MSG_CAPACITY);
    const Ta1fmMessage& m=ta1fmInbox[index];
    gfx->setCursor(0,14);gfx->print("NEW APRS MESSAGE");
    gfx->setCursor(0,25);gfx->print("FROM: ");gfx->print(m.from);
    gfx->setCursor(0,37);
    for(size_t i=0;i<strlen(m.text) && i<21;i++)gfx->print(m.text[i]);
    gfx->setCursor(0,47);
    for(size_t i=21;i<strlen(m.text) && i<42;i++)gfx->print(m.text[i]);
    gfx->setCursor(0,56);gfx->print("TAP: READ INBOX");
    oledFlush();return;
  }

  // Persistent notification: stays until the inbox is opened or cleared.
  // OLED standby still works; after wake this same notice is redrawn.
  if (page == PAGE_MAIN && ta1fmAckNoticeUntil &&
      (int32_t)(ta1fmAckNoticeUntil-millis())>0 &&
      (ta1fmMsgTxState==TA1FM_TX_ACK_RECEIVED ||
       ta1fmMsgTxState==TA1FM_TX_REJECTED)) {
    gfx->setCursor(0,17);
    gfx->print(ta1fmMsgTxState==TA1FM_TX_ACK_RECEIVED ?
       "ACK RECEIVED" : "MESSAGE REJECTED");
    gfx->setCursor(0,30);gfx->print("FROM: ");gfx->print(ta1fmMsgTxTo);
    gfx->setCursor(0,43);gfx->print("MSG ID: ");gfx->print(ta1fmMsgTxId);
    gfx->setCursor(0,56);gfx->print("RF RECEIPT STATUS");
    oledFlush();
    return;
  }
  if (page == PAGE_MAIN && ta1fmUnread && ta1fmInboxCount) {
    gfx->setCursor(0, 17); gfx->print("NEW APRS MESSAGE");
    gfx->setCursor(0, 30); gfx->print("FROM: "); gfx->print(ta1fmLastMsgFrom);
    gfx->setCursor(0, 45); gfx->print("TAP: READ NOW");
    gfx->setCursor(0, 56); gfx->print("HOLD: MENU");
    oledFlush();
    return;
  }

  if (page == PAGE_MAIN) {
    const bool fix = gpsFix();
    gfx->setCursor(0, 14); gfx->print(fix ? "GPS:FIX" : "GPS:SEARCH");
    gfx->setCursor(76, 14); gfx->print("SAT:");
    if (gps.satellites.isValid() && gps.satellites.age() < 10000)
      gfx->print(gps.satellites.value());
    else gfx->print("--");
    gfx->setCursor(0, 25); gfx->print("SPD: ");
    if (fix && gps.speed.isValid() && gps.speed.age() < 10000)
      gfx->print(gps.speed.kmph(), 1);
    else gfx->print("--");
    gfx->print(" km/h");
    gfx->setCursor(0, 36); gfx->print("LAT: ");
    if (fix) gfx->print(gps.location.lat(), 5);
    else gfx->print("--");
    gfx->setCursor(0, 47); gfx->print("LON: ");
    if (fix) gfx->print(gps.location.lng(), 5);
    else gfx->print("--");
    gfx->setCursor(0, 57); gfx->print("BAT:");
    gfx->print(batteryV, 2); gfx->print('V');
    gfx->setCursor(60, 57);
    gfx->print("RX:"); gfx->print(lastHeardCall);
  } else if (page == PAGE_MESSAGES) {
    if (!ta1fmInboxCount) {
      gfx->setCursor(0, 17); gfx->print("APRS MESSAGES");
      gfx->setCursor(0, 33); gfx->print("INBOX EMPTY");
      gfx->setCursor(0, 53); gfx->print("HOLD: BACK");
    } else if (ta1fmInboxView >= ta1fmInboxCount) {
      // Last item after the newest-to-oldest messages.
      gfx->setCursor(0, 16); gfx->print("APRS MESSAGES");
      gfx->setCursor(0, 30); gfx->print("> DELETE ALL");
      gfx->setCursor(0, 43); gfx->print(ta1fmInboxCount); gfx->print(" MSG (RAM)");
      gfx->setCursor(0, 56); gfx->print("HOLD: SELECT");
    } else {
      const uint8_t pos = (uint8_t)(
        (ta1fmInboxNext + TA1FM_MSG_CAPACITY - 1 - ta1fmInboxView) %
        TA1FM_MSG_CAPACITY);
      const Ta1fmMessage &msg = ta1fmInbox[pos];
      gfx->setCursor(0, 14);
      gfx->print(ta1fmInboxView + 1); gfx->print('/');
      gfx->print(ta1fmInboxCount); gfx->print(" FROM:");
      gfx->print(msg.from);
      if (msg.simulated) { gfx->setCursor(116, 14); gfx->print('*'); }
      gfx->setCursor(122, 14); gfx->print('>'); // TAP: next item
      ta1fmOledDrawWrappedMessage(msg.text);
    }
  } else if (page == PAGE_QUICK_LIST) {
    gfx->setCursor(0, 15);gfx->print("HAZIR APRS MESAJ");
    if(!ta1fmPresetCount) {
      gfx->setCursor(0,30);gfx->print("LISTE BOS");
      gfx->setCursor(0,55);gfx->print("HOLD: BACK");
    } else if(ta1fmPresetIndex>=ta1fmPresetCount){
      gfx->setCursor(0,32);gfx->print("> BACK");
      gfx->setCursor(0,55);gfx->print("HOLD: SELECT");
    } else {
      char msg[64]={};ta1fmPresetGet(ta1fmPresetIndex,msg,sizeof(msg));
      gfx->setCursor(0,24);gfx->print(ta1fmPresetIndex+1);
      gfx->print('/');gfx->print(ta1fmPresetCount);gfx->print(" TO:");
      gfx->print(ta1fmPresetTo[0]?ta1fmPresetTo:"--");
      gfx->setCursor(0,35);
      for(size_t i=0;i<strlen(msg) && i<21;i++)gfx->print(msg[i]);
      gfx->setCursor(0,45);
      for(size_t i=21;i<strlen(msg) && i<42;i++)gfx->print(msg[i]);
      gfx->setCursor(0,56);gfx->print("TAP:NEXT HOLD:VIEW");
    }
  } else if(page == PAGE_QUICK_CONFIRM) {
    char msg[64]={};ta1fmPresetGet(ta1fmPresetIndex,msg,sizeof(msg));
    gfx->setCursor(0,15);gfx->print("SEND TO:");gfx->print(ta1fmPresetTo);
    gfx->setCursor(0,26);
    for(size_t i=0;i<strlen(msg) && i<21;i++)gfx->print(msg[i]);
    gfx->setCursor(0,35);
    for(size_t i=21;i<strlen(msg) && i<42;i++)gfx->print(msg[i]);
    gfx->setCursor(0,46);gfx->print("TAP: CANCEL");
    gfx->setCursor(0,56);gfx->print("HOLD: SEND RF");
  } else if(page == PAGE_QUICK_STATUS) {
    gfx->setCursor(0,15);gfx->print("HAZIR MESAJ DURUM");
    gfx->setCursor(0,28);gfx->print("TO: ");gfx->print(ta1fmMsgTxTo);
    gfx->setCursor(0,41);gfx->print(ta1fmMsgTxStateName());
    gfx->setCursor(0,56);gfx->print("TAP:LIST HOLD:BACK");
  } else if (page == PAGE_MSG_DELETE_CONFIRM) {
    gfx->setCursor(0, 15); gfx->print("DELETE ALL MESSAGES?");
    gfx->setCursor(0, 31); gfx->print(ta1fmInboxCount);
    gfx->print(" MSG IN RAM");
    gfx->setCursor(0, 46); gfx->print("TAP: CANCEL");
    gfx->setCursor(0, 57); gfx->print("HOLD: DELETE");
  } else if (page == PAGE_MENU) {
    if (menuIndex >= menuCount()) menuIndex = 0;
    gfx->setCursor(0, 14); gfx->print("SET ");
    gfx->print(menuIndex + 1); gfx->print('/'); gfx->print(menuCount());
    gfx->setCursor(0, 29); gfx->print('>'); gfx->print(menuItem(menuIndex));
    gfx->setCursor(0, 47); gfx->print("TAP: NEXT");
    gfx->setCursor(0, 57); gfx->print("HOLD: SELECT");
  } else if (page == PAGE_BME) {
    gfx->setCursor(0, 14); gfx->println("BME280 WX (USB:w)");
    if (bmeReady && bmeValuesOK) {
      gfx->setCursor(0, 27); gfx->print("TEMP: "); gfx->print(tempC, 1); gfx->print(" C");
      gfx->setCursor(0, 38); gfx->print("HUM:  %"); gfx->print(humidity, 1);
      gfx->setCursor(0, 49); gfx->print("PRES: "); gfx->print(pressureHPa, 1);
      gfx->setCursor(106, 57); gfx->print("hPa");
    } else {
      gfx->setCursor(0, 31); gfx->print("SENSOR WAIT");
    }
    gfx->setCursor(0, 57); gfx->print("HOLD: BACK");
  } else if (page == PAGE_CLOCK) {
    gfx->setCursor(0, 15); gfx->print("UTC OFFSET");
    gfx->setCursor(0, 28); gfx->print("> ");
    gfx->print(pendingUtc == 0 ? "UTC" : "UTC+3");
    gfx->setCursor(0, 46); gfx->print("TAP: CHANGE");
    gfx->setCursor(0, 57); gfx->print("HOLD: SAVE");
  } else if (page == PAGE_BLE) {
    gfx->setCursor(0, 15); gfx->print("BLE ON/OFF");
    gfx->setCursor(0, 29); gfx->print("> ");gfx->print(pendingBleEnabled?"ON":"OFF");
    gfx->setCursor(0, 46); gfx->print("TAP: CHANGE");
    gfx->setCursor(0, 57); gfx->print("HOLD: SAVE");
  } else if (page == PAGE_LORA) {
    gfx->setCursor(0, 15); gfx->print("LORA RX 433.775");
    gfx->setCursor(0, 27); gfx->print("RF: ");
    if (loraReady) gfx->print("OK");
    else { gfx->print("ERR "); gfx->print(loraError); }
    gfx->setCursor(0, 38); gfx->print("RX: "); gfx->print(loraPackets);
    gfx->setCursor(65, 38); gfx->print("APRS:"); gfx->print(loraAprsPackets);
    gfx->setCursor(0, 49); gfx->print("RSSI:");
    if (loraPackets) { gfx->print(lastRssi, 0); gfx->print(" SNR:"); gfx->print(lastSnr, 0); }
    else gfx->print("--");
    gfx->setCursor(0, 57); gfx->print("AUTO: "); gfx->print(modeName(autoWxMode));
  } else if (page == PAGE_INFO) {
    gfx->setCursor(0, 15); gfx->print("DEVICE INFO");
    gfx->setCursor(0, 27); gfx->print("TA1FM nrf52");
    gfx->setCursor(0, 38); gfx->print("LoRa APRS Tracker");
    gfx->setCursor(0, 49); gfx->print("FW: V" FW_VERSION);
    gfx->setCursor(0, 57); gfx->print("HOLD: BACK");
  } else if (page == PAGE_SYSTEM_STATUS) {
    // Live read-only diagnostics; no active scans, RF changes or flash writes.
    gfx->setCursor(0, 15); gfx->print("SYSTEM STATUS");
    gfx->setCursor(0, 25); gfx->print(loraChipName());
    gfx->print(loraReady ? ":OK" : ":ERR");
    gfx->print(" GPS:"); gfx->print(gpsFix() ? "FIX" : "WAIT");
    gfx->setCursor(0, 35); gfx->print("SAT:");
    if (gps.satellites.isValid() && gps.satellites.age() < 10000UL)
      gfx->print(gps.satellites.value());
    else gfx->print("--");
    gfx->print(" BLE:");
    gfx->print(!bleEnabled ? "OFF" : (Bluefruit.connected() ? "LINK" : "ON"));
    gfx->setCursor(0, 45); gfx->print("FLASH A/B:");
    if (!configStorageOK || !directActive) gfx->print("ERR");
    else gfx->print(directSlot == DF_PAGE_A ? "A OK" : "B OK");
    gfx->setCursor(0, 55); gfx->print("BAT:");gfx->print(batteryV,2);
    gfx->print("V HOLD:BACK");
  } else if (page == PAGE_DFU_CONFIRM) {
    gfx->setCursor(0, 15);
    gfx->print(ta1fmOledDfuRebootAt ? "DFU STARTING..." : "ENTER BLE DFU?");
    gfx->setCursor(0, 29); gfx->print("BOOTLOADER: AdaDFU");
    gfx->setCursor(0, 45);
    gfx->print(ta1fmOledDfuRebootAt ? "RESTART PENDING" : "TAP: CANCEL");
    gfx->setCursor(0, 57);
    gfx->print(ta1fmOledDfuRebootAt ? "KEEP POWER ON" : "HOLD: CONFIRM");
  } else if (page == PAGE_AUTO) {
    gfx->setCursor(0, 15); gfx->print("AUTO BEACON");
    gfx->setCursor(0, 29); gfx->print("> "); gfx->print(modeName(pendingAutoWxMode));
    gfx->setCursor(0, 41); gfx->print("POS:"); gfx->print(positionMode?"SMART":"FIXED"); gfx->print(" WX:"); gfx->print(wxIntervalMin); gfx->print("m");
    gfx->setCursor(0, 57); gfx->print("HOLD: SAVE");
  } else if (page == PAGE_SYMBOL) {
    gfx->setCursor(0, 15); gfx->print("POSITION SYMBOL");
    gfx->setCursor(0, 29); gfx->print("> "); gfx->print(symbolName(pendingSymbolIndex));
    gfx->setCursor(0, 46); gfx->print("TAP: NEXT");
    gfx->setCursor(0, 57); gfx->print("HOLD: SAVE");
  } else if (page == PAGE_TX_POWER) {
    gfx->setCursor(0, 15); gfx->print("TX POWER");
    gfx->setCursor(0, 28); gfx->print("> "); gfx->print(pendingTxPowerDbm); gfx->print(" dBm");
    gfx->setCursor(0, 46); gfx->print("TAP: +1 dBm");
    gfx->setCursor(0, 57); gfx->print("HOLD: SAVE");
  } else if (page == PAGE_SLEEP) {
    gfx->setCursor(0, 15); gfx->print("OLED AUTO OFF");
    gfx->setCursor(0, 28); gfx->print("> "); gfx->print(sleepModeName(pendingSleepMode));
    gfx->setCursor(0, 46); gfx->print("TAP: NEXT");
    gfx->setCursor(0, 57); gfx->print("HOLD: SAVE");
  } else if (page == PAGE_OLED) {
    gfx->setCursor(0, 15); gfx->print("DISPLAY DRIVER");
    gfx->setCursor(0, 28); gfx->print("> ");
    gfx->print(pendingOledType == 1 ? "SH1106" : "SSD1306");
    gfx->setCursor(0, 46); gfx->print("TAP: CHANGE");
    gfx->setCursor(0, 57); gfx->print("HOLD: TEST");
  } else if (page == PAGE_OLED_CONFIRM) {
    gfx->setCursor(0, 15); gfx->print("DISPLAY TEST");
    gfx->setCursor(0, 28); gfx->print(oledType == 1 ? "SH1106" : "SSD1306");
    gfx->setCursor(0, 40); gfx->print("HOLD: CONFIRM");
    gfx->setCursor(0, 53); gfx->print("AUTO BACK: ");
    uint32_t passed = millis() - oledConfirmStarted;
    gfx->print(passed >= oledConfirmWindowMs ? 0 : (oledConfirmWindowMs - passed + 999) / 1000);
    gfx->print('s');
  }
  oledFlush();
}

void returnToMenu() {
  page = PAGE_MENU;
  lastUserAction = millis();
  if (menuIndex >= menuCount()) menuIndex = 0;
}

void shortClick() {
  lastUserAction = millis();
  ta1fmOledNoticeActive=false;
  ta1fmOledNoticeWasSleeping=false;
  wakeOled();
  switch (page) {
    case PAGE_MAIN:
      if (ta1fmUnread && ta1fmInboxCount) {
        // A single tap opens the newest unread message instead of TX.
        ta1fmInboxView = 0;
        ta1fmUnread = 0;
        page = PAGE_MESSAGES;
        consoleOut.println("[APRS MSG OLED] Opened unread inbox with one tap");
      } else {
        manualAprsTx(); // Existing beacon shortcut, unchanged with no unread mail.
      }
      break;
    case PAGE_MENU:
      menuIndex = (menuIndex + 1) % menuCount();
      break;
    case PAGE_MESSAGES:
      if (ta1fmInboxCount)
        // Cycle through all messages, then one extra DELETE ALL item.
        ta1fmInboxView = (uint8_t)((ta1fmInboxView + 1) % (ta1fmInboxCount + 1));
      break;
    case PAGE_QUICK_LIST:
      ta1fmPresetIndex=(uint8_t)((ta1fmPresetIndex+1)%(ta1fmPresetCount+1));
      break;
    case PAGE_QUICK_CONFIRM:
      page=PAGE_QUICK_LIST;
      break;
    case PAGE_QUICK_STATUS:
      page=PAGE_QUICK_LIST;
      break;
    case PAGE_MSG_DELETE_CONFIRM:
      page = PAGE_MESSAGES; // Cancellation never deletes.
      consoleOut.println("[APRS MSG OLED] Deletion cancelled");
      break;
    case PAGE_DFU_CONFIRM:
      // A short tap cancels only before the second long press.
      if (!ta1fmOledDfuRebootAt) returnToMenu();
      break;
    case PAGE_CLOCK:
      pendingUtc = (pendingUtc == 0) ? 3 : 0;
      break;
    case PAGE_AUTO:
      pendingAutoWxMode = pendingAutoWxMode ? 0 : 1;
      break;
    case PAGE_SYMBOL:
      pendingSymbolIndex = (pendingSymbolIndex + 1) % 3;
      break;
    case PAGE_SLEEP:
      pendingSleepMode = (pendingSleepMode + 1) % 7;
      break;
    case PAGE_TX_POWER:
      pendingTxPowerDbm = (pendingTxPowerDbm >= 22) ? 1 : pendingTxPowerDbm + 1;
      break;
    case PAGE_BLE:
      pendingBleEnabled=!pendingBleEnabled;
      break;
    case PAGE_OLED:
      pendingOledType = (pendingOledType == 1) ? 2 : 1;
      break;
    case PAGE_BME:
    case PAGE_LORA:
    case PAGE_INFO:
    case PAGE_SYSTEM_STATUS:
    case PAGE_OLED_CONFIRM:
      // Read-only pages; confirmation only on long press.
      break;
  }
}

void longClick() {
  lastUserAction = millis();
  ta1fmOledNoticeActive=false;
  ta1fmOledNoticeWasSleeping=false;
  wakeOled();
  switch (page) {
    case PAGE_MAIN:
      page = PAGE_MENU;
      menuIndex = 0;
      break;
    case PAGE_MENU: {
      const char *selected = menuItem(menuIndex);
      if (strcmp(selected, "QUICK MSG") == 0) {
        ta1fmPresetIndex=0;page=PAGE_QUICK_LIST;
      } else if (strcmp(selected, "MESSAGES") == 0) {
        ta1fmInboxView = 0;
        ta1fmUnread = 0;
        page = PAGE_MESSAGES;
      } else if (strcmp(selected, "BME280 WX") == 0) page = PAGE_BME;
      else if (strcmp(selected, "AUTO BEACON") == 0) {
        pendingAutoWxMode = autoWxMode;
        page = PAGE_AUTO;
      } else if (strcmp(selected, "POS SYMBOL") == 0) {
        pendingSymbolIndex = symbolIndex();
        page = PAGE_SYMBOL;
      } else if (strcmp(selected, "UTC OFFSET") == 0) {
        pendingUtc = utcOffset;
        page = PAGE_CLOCK;
      } else if (strcmp(selected, "DISPLAY") == 0) {
        pendingOledType = oledType;
        page = PAGE_OLED;
      } else if (strcmp(selected, "OLED TIMER") == 0) {
        pendingSleepMode = oledSleepMode;
        page = PAGE_SLEEP;
      } else if (strcmp(selected, "TX POWER") == 0) {
        pendingTxPowerDbm = loraTxPowerDbm;
        page = PAGE_TX_POWER;
      } else if (strcmp(selected, "BLE ON/OFF") == 0) { pendingBleEnabled=bleEnabled;page=PAGE_BLE; }
      else if (strcmp(selected, "LORA INFO") == 0) page = PAGE_LORA;
      else if (strcmp(selected, "DEVICE INFO") == 0) page = PAGE_INFO;
      else if (strcmp(selected, "SYSTEM STATUS") == 0) page = PAGE_SYSTEM_STATUS;
      else if (strcmp(selected, "DFU MODE") == 0) {
        message = nullptr; // Clear transient overlay so the warning is visible.
        page = PAGE_DFU_CONFIRM; // One more deliberate hold is required.
        consoleOut.println("[DFU OLED] Confirmation screen opened; TAP cancel / HOLD start");
      }
      else page = PAGE_MAIN;
      break;
    }
    case PAGE_BME:
    case PAGE_LORA:
    case PAGE_INFO:
    case PAGE_SYSTEM_STATUS:
      returnToMenu();
      break;
    case PAGE_MESSAGES:
      if (ta1fmInboxCount && ta1fmInboxView >= ta1fmInboxCount) {
        page = PAGE_MSG_DELETE_CONFIRM; // First hold only opens confirmation.
        consoleOut.println("[APRS MSG OLED] Delete RAM messages; HOLD again to confirm");
      } else {
        returnToMenu();
      }
      break;
    case PAGE_QUICK_LIST:
      if(ta1fmPresetIndex>=ta1fmPresetCount)returnToMenu();
      else page=PAGE_QUICK_CONFIRM;
      break;
    case PAGE_QUICK_CONFIRM:
      if(ta1fmPresetQueue(ta1fmPresetIndex))page=PAGE_QUICK_STATUS;
      else {showMessage("MSG TX BLOCKED");page=PAGE_QUICK_LIST;}
      break;
    case PAGE_QUICK_STATUS:
      returnToMenu();
      break;
    case PAGE_MSG_DELETE_CONFIRM:
      // Second deliberate long hold deletes all RAM messages.
      ta1fmMessageClearInbox();
      page = PAGE_MESSAGES;
      consoleOut.println("[APRS MSG OLED] Delete all confirmed");
      break;
    case PAGE_DFU_CONFIRM:
      if (!ta1fmOledDfuRebootAt) {
        // Delay allows the OLED to show the result before the OTA reset.
        ta1fmOledDfuRebootAt = millis() + 2200UL;
        consoleOut.println("[DFU OLED] Physical confirmation; entering AdaDFU in ~2.2s");
      }
      break;
    case PAGE_BLE: {
      bool previous=bleEnabled;
      bleEnabled=pendingBleEnabled;
      if (!directWrite()) {bleEnabled=previous;showMessage("BLE SAVE FAILED");}
      else {bleApplyRadioState();showMessage(bleEnabled?"BLE ON":"BLE OFF");}
      returnToMenu();
      break;
    }
    case PAGE_CLOCK:
      utcOffset = pendingUtc;
      saveConfig();
      consoleOut.print("Saat dilimi: UTC"); consoleOut.println(utcOffset == 0 ? "" : "+3");
      returnToMenu();
      break;
    case PAGE_AUTO:
      autoWxMode = pendingAutoWxMode;
      resetAutoTimers();
      consoleOut.print("[AUTO] mode="); consoleOut.println(modeName(autoWxMode));
      consoleOut.println(saveAutoSettings() ? "[AUTO] saved" : "[AUTO] SAVE FAILED");
      returnToMenu();
      break;
    case PAGE_SYMBOL:
      selectSymbol(pendingSymbolIndex);
      consoleOut.println(saveAutoSettings() ? "[SYMBOL] saved" : "[SYMBOL] SAVE FAILED");
      returnToMenu();
      break;
    case PAGE_TX_POWER:
      changeTxPower(pendingTxPowerDbm);
      returnToMenu();
      break;
    case PAGE_SLEEP:
      oledSleepMode = pendingSleepMode;
      saveSleepMode();
      consoleOut.print("[OLED] standby: "); consoleOut.println(sleepModeName(oledSleepMode));
      returnToMenu();
      break;
    case PAGE_OLED:
      if (oledType == pendingOledType) { returnToMenu(); break; }
      previousOledType = oledType;
      initOled(pendingOledType);
      oledConfirmStarted = millis();
      oledConfirmWindowMs = OLED_CONFIRM_MS;
      oledPreviewFromUsb = false;
      page = PAGE_OLED_CONFIRM;
      // Do not store until user physically confirms image is visible.
      break;
    case PAGE_OLED_CONFIRM:
      // Only confirm deliberately if screen is legible.
      if (oledReady) {
        const bool saved = saveConfig();
        if (!saved) initOled(previousOledType);
        oledPreviewFromUsb = false;
        returnToMenu();
      }
      break;
  }
}

// BLE write authorization: explicit ON/OFF toggle on panel, OFF by default.
// CAUTION: NUS is unpaired; ON means any client with access may write settings.
static bool bleSavingEnabled = false;
// V1.1.0 BETA: two-step BLE DFU consent, RAM only (no flash config change).
static uint32_t bleDfuArmedUntil = 0;
static uint32_t bleDfuRebootAt = 0;
void bleCloseWriteWindow();
static bool bleStackReady=false;
static uint32_t bleOffPendingAt=0; // allow final ACK to leave NUS before disconnect
void bleApplyRadioState(){
  if(!bleStackReady)return;
  Bluefruit.Advertising.restartOnDisconnect(bleEnabled);
  if(bleEnabled){
    bleOffPendingAt=0;
    if(!Bluefruit.connected() && !Bluefruit.Advertising.isRunning())Bluefruit.Advertising.start(0);
    consoleOut.println("[BLE] RADIO ON / advertising");
  }else{
    bleCloseWriteWindow();
    if(Bluefruit.connected())bleOffPendingAt=millis()+1200UL;
    else {Bluefruit.Advertising.stop();consoleOut.println("[BLE] RADIO OFF / advertising stopped");}
  }
}

void pollButton() {
  uint32_t now = millis();
  bool raw = digitalRead(BTN_PIN);
  if (raw != buttonRaw) {
    buttonRaw = raw;
    buttonChangedAt = now;
  }
  if (now - buttonChangedAt >= DEBOUNCE_MS && raw != buttonStable) {
    buttonStable = raw;
    if (buttonStable == LOW) {
      pressBeganAt = now;
      // With unread mail, the FIRST short click must open messages even if
      // the OLED slept. With no unread mail preserve the old wake-only click.
      consumeWakeClick = oledSleeping &&
          !(page == PAGE_MAIN && ta1fmUnread && ta1fmInboxCount);
      longHandled = false;
      if (consumeWakeClick) wakeOled();
    } else if (!longHandled) {
      if (!consumeWakeClick) shortClick();
      consumeWakeClick = false;
    }
  }
  if (buttonStable == LOW && !longHandled &&
      now - pressBeganAt >= LONG_PRESS_MS) {
    longHandled = true;
    consumeWakeClick = false;
    longClick();
  }
}

// BLE UART V0.9.23 SAVE SWITCH - USB/GPS/LoRa ana akisi korunur.
// NUS MTU=23 iken 18 baytlik parcali bildirim ve yazma.
// Ayarlar once DirectRecord RAM taslagina alinir, TEK flash yazimi yapilir.
// Flash init BLE'den yasaktir; OLED driver BLE kaydi dogrudan yapilir.
// USB ve fiziksel OLED onizleme/kurtarma mekanizmalari korunur.
static char bleCommand[192] = {};
static uint8_t bleCommandLen = 0;
static uint32_t bleCommandLastByteMs = 0;
static uint32_t bleLastReportMs = 0;
static bool bleWasConnected = false;
static char bleTxQueue[4608] = {};
static uint16_t bleTxLen = 0;
static uint16_t bleTxOffset = 0;
static uint32_t bleLastChunkMs = 0;
static const uint8_t BLE_TX_CHUNK_BYTES = 18;
static const uint32_t BLE_TX_PACE_MS = 35UL;
static const uint32_t BLE_COMMAND_IDLE_MS = 1200UL;
static int8_t bleCfgReadIndex = -1;
// BLE inbox stream is bounded (10 RAM messages), with a stable RAM snapshot.
static int8_t bleMsgReadIndex = -1;
static uint8_t bleMsgReadCount = 0;
static Ta1fmMessage bleMsgReadSnapshot[TA1FM_MSG_CAPACITY] = {};
static uint32_t bleMsgLastStatusAt = 0;
static DirectRecord bleDraft = {};
static bool bleDraftValid = false;
static uint32_t bleDraftSeq = 0;

bool bleWriteUnlocked() { return nativeUsb ? usbGate : bleSavingEnabled; }
uint32_t bleWriteSecondsLeft() { return bleSavingEnabled ? 1U : 0U; }
static void ta1fmPresetDiscardDraft();
void bleCloseWriteWindow() {
  if(nativeUsb)usbGate=false;else bleSavingEnabled=false;
  if (presetUsb==nativeUsb)ta1fmPresetDiscardDraft();
  if (cfgUsb==nativeUsb)bleDraftValid=false;
}

void bleReply(const char* msg); // Bu fonksiyon asagida tanimlidir.

void bleReplyLockState() { bleReply(bleWriteUnlocked() ? "LOCK|OPEN|1" : "LOCK|CLOSED"); }

bool bleQueueLine(const char* msg) {
  if(nativeUsb){Serial.println(msg);return true;}
  if (!Bluefruit.connected() || !msg) return false;
  const size_t n = strlen(msg);
  if (n == 0 || n > sizeof(bleTxQueue) - 3) return false;
  if (bleTxOffset == bleTxLen) bleTxLen = bleTxOffset = 0;
  if(bleTxOffset && (size_t)bleTxLen+n+2>sizeof(bleTxQueue)){
    memmove(bleTxQueue,bleTxQueue+bleTxOffset,bleTxLen-bleTxOffset);
    bleTxLen-=bleTxOffset;bleTxOffset=0;
  }
  if ((size_t)bleTxLen + n + 2 > sizeof(bleTxQueue)) return false;
  memcpy(bleTxQueue + bleTxLen, msg, n);
  bleTxLen += (uint16_t)n;
  bleTxQueue[bleTxLen++] = '\r';
  bleTxQueue[bleTxLen++] = '\n';
  return true;
}

void bleReply(const char* msg) {
  if (bleQueueLine(msg)) return;
  else consoleOut.println("[BLE] Could not queue reply");
}


// ---------------------------------------------------------------------------

// V1.1.7 Quick messages. Read is always safe; save requires explicit
// cfg enable on when via BLE. Staging stays in RAM until one verified A/B write.
static void ta1fmPresetReply(const char* s,bool overBle) {
  consoleOut.println(s);
  if(overBle)bleReply(s);
}
static void ta1fmPresetDiscardDraft() {
  ta1fmPresetDraftActive=false;
  ta1fmPresetDraftTo[0]=0;ta1fmPresetDraftText[0]=0;
  ta1fmPresetDraftExpected=ta1fmPresetDraftLength=0;
  ta1fmPresetDraftPart=0;
}
bool ta1fmPresetCommand(const char* cmd,bool overBle) {
  if(!cmd || strncmp(cmd,"preset",6))return false;
  if(!strcmp(cmd,"preset?")) {
    char out[100]={};
    snprintf(out,sizeof(out),"PRESET|INFO|TO=%s|LEN=%u|COUNT=%u|SEQ=%lu",
      ta1fmPresetTo[0]?ta1fmPresetTo:"-",(unsigned)strlen(ta1fmPresetText),
      (unsigned)ta1fmPresetCount,(unsigned long)directSeq);
    ta1fmPresetReply(out,overBle);return true;
  }
  if(!strncmp(cmd,"preset get ",11)) {
    const char *p=cmd+11;
    if(strlen(p)!=1 || *p<'0' || *p>'3') {
      ta1fmPresetReply("PRESET|ERR|GET_INDEX_0_3",overBle);return true;
    }
    const unsigned i=*p-'0';
    const size_t len=strlen(ta1fmPresetText);
    const size_t start=i*50U;
    char out[80]={};
    snprintf(out,sizeof(out),"PRESET|DATA|%u|%.*s",i,
      (int)(start<len?(len-start<50U?len-start:50U):0),
      start<len?ta1fmPresetText+start:"");
    ta1fmPresetReply(out,overBle);return true;
  }
  if(!strcmp(cmd,"preset cancel")) {
    ta1fmPresetDiscardDraft();ta1fmPresetReply("PRESET|CANCELLED",overBle);
    return true;
  }
  if(overBle && !bleWriteUnlocked()) {
    ta1fmPresetReply("PRESET|ERR|SAVE_LOCKED",overBle);return true;
  }
  if(!strncmp(cmd,"preset begin ",13)) {
    char to[12]={};int length=-1;char extra=0;
    if(sscanf(cmd+13,"%11s %d %c",to,&length,&extra)!=2 ||
       length<1 || length>200 || !validateCall(to) || !directActive) {
      ta1fmPresetDiscardDraft();ta1fmPresetReply("PRESET|ERR|BEGIN_ARGUMENTS",overBle);
      return true;
    }
    ta1fmPresetDiscardDraft();
    strcpy(ta1fmPresetDraftTo,to);
    ta1fmPresetDraftExpected=(uint16_t)length;
    ta1fmPresetDraftSeq=directSeq;
    ta1fmPresetDraftActive=true;
    ta1fmPresetReply("PRESET|BEGIN|READY",overBle);return true;
  }
  if(!strncmp(cmd,"preset part ",12)) {
    const char* data=cmd+12;
    if(!ta1fmPresetDraftActive || *data<'0' || *data>'3' || data[1]!=' ' ||
       (uint8_t)(*data-'0')!=ta1fmPresetDraftPart) {
      ta1fmPresetDiscardDraft();ta1fmPresetReply("PRESET|ERR|PART_ORDER",overBle);return true;
    }
    data+=2;
    const size_t n=strlen(data);
    if(n==0 || n>50 || ta1fmPresetDraftLength+n>ta1fmPresetDraftExpected) {
      ta1fmPresetDiscardDraft();ta1fmPresetReply("PRESET|ERR|PART_LENGTH",overBle);return true;
    }
    memcpy(ta1fmPresetDraftText+ta1fmPresetDraftLength,data,n);
    ta1fmPresetDraftLength+=(uint16_t)n;
    ta1fmPresetDraftText[ta1fmPresetDraftLength]=0;
    ta1fmPresetDraftPart++;
    char out[40];snprintf(out,sizeof(out),"PRESET|PART|%u|OK",(unsigned)ta1fmPresetDraftPart-1);
    ta1fmPresetReply(out,overBle);return true;
  }
  if(!strcmp(cmd,"preset commit")) {
    uint8_t count=0;
    if(!ta1fmPresetDraftActive || !directActive ||
       ta1fmPresetDraftSeq!=directSeq ||
       ta1fmPresetDraftLength!=ta1fmPresetDraftExpected ||
       !ta1fmPresetValidate(ta1fmPresetDraftTo,ta1fmPresetDraftText,&count) || !count) {
      ta1fmPresetDiscardDraft();ta1fmPresetReply("PRESET|ERR|VALIDATION",overBle);
      return true;
    }
    char previousTo[12],previousText[201];
    memcpy(previousTo,ta1fmPresetTo,sizeof(previousTo));
    memcpy(previousText,ta1fmPresetText,sizeof(previousText));
    const uint8_t previousCount=ta1fmPresetCount;
    memcpy(ta1fmPresetTo,ta1fmPresetDraftTo,sizeof(ta1fmPresetTo));
    memcpy(ta1fmPresetText,ta1fmPresetDraftText,sizeof(ta1fmPresetText));
    ta1fmPresetCount=count;
    const bool ok=directWrite();
    if(!ok){
      memcpy(ta1fmPresetTo,previousTo,sizeof(ta1fmPresetTo));
      memcpy(ta1fmPresetText,previousText,sizeof(ta1fmPresetText));
      ta1fmPresetCount=previousCount;
    }
    ta1fmPresetDiscardDraft();
    if(ok) {
      char out[72]={};snprintf(out,sizeof(out),"PRESET|SAVED|COUNT=%u|SEQ=%lu",
        (unsigned)ta1fmPresetCount,(unsigned long)directSeq);
      ta1fmPresetReply(out,overBle);
    }else ta1fmPresetReply("PRESET|ERR|FLASH_VERIFY",overBle);
    if(overBle){bleCloseWriteWindow();bleReply("LOCK|CLOSED");}
    return true;
  }
  ta1fmPresetReply("PRESET|ERR|UNKNOWN",overBle);
  return true;
}

// V0.9.26 BETA-7: separate BLE messaging protocol over the SAME Nordic UART.
// MSG|HELLO|B7      / MSG|OUT|STATE|TO|ID|TRY|MAX|RADIOCODE
// MSG|INBOX|BEGIN|COUNT ... MSG|IN|N|FROM|ID|TEXT ... MSG|INBOX|END
// MSG|NEW|COUNT|UNREAD (optional push); MSG|QUEUED|TO|ID
// Commands: msg hello/status/inbox, msg send CALL TEXT, msg cancel.
// No extra device TX permission/ARM, just send by BLE panel.
// BLE NUS is unpaired; anybody who connects locally could trigger RF TX.
// Shared 10s RF TX guard; 1 send default, optional 2/3 attempts per message.
// ---------------------------------------------------------------------------
void bleMessageStatus(){
  if(!Bluefruit.connected())return;
  char msg[120]={};
  snprintf(msg,sizeof(msg),"MSG|OUT|%s|%s|%s|%u|%u|%d",
    ta1fmMsgTxStateName(),
    ta1fmMsgTxTo[0]?ta1fmMsgTxTo:"-",
    ta1fmMsgTxId[0]?ta1fmMsgTxId:"-",
    (unsigned int)ta1fmMsgTxAttempts,
    (unsigned int)ta1fmMsgTxMaxAttempts,
    (int)ta1fmMsgTxLastError);
  bleReply(msg);
}
void bleMessageNotifyRx(){
  if(!Bluefruit.connected())return;
  char msg[45]={};
  snprintf(msg,sizeof(msg),"MSG|NEW|%u|%u",
    (unsigned int)ta1fmInboxCount,(unsigned int)ta1fmUnread);
  bleReply(msg);
}
void bleMessageStartInbox(){
  bleMsgReadCount=ta1fmInboxCount;
  if(bleMsgReadCount>TA1FM_MSG_CAPACITY)bleMsgReadCount=TA1FM_MSG_CAPACITY;
  for(uint8_t i=0;i<bleMsgReadCount;i++){
    const uint8_t j=(uint8_t)(
     (ta1fmInboxNext+TA1FM_MSG_CAPACITY-1-i)%TA1FM_MSG_CAPACITY);
    bleMsgReadSnapshot[i]=ta1fmInbox[j];
  }
  bleMsgReadIndex=0;
  consoleOut.print("[BLE MSG] inbox snapshot count=");consoleOut.println(bleMsgReadCount);
}
void bleMessageSendInboxNext(){
  if(bleMsgReadIndex<0 || !Bluefruit.connected() ||
     bleCfgReadIndex>=0 || bleTxOffset<bleTxLen)return;
  char line[155]={};
  if(bleMsgReadIndex==0){
    snprintf(line,sizeof(line),"MSG|INBOX|BEGIN|%u",(unsigned)bleMsgReadCount);
  } else if(bleMsgReadIndex<=bleMsgReadCount){
    const uint8_t i=(uint8_t)(bleMsgReadIndex-1);
    const Ta1fmMessage& m=bleMsgReadSnapshot[i];
    snprintf(line,sizeof(line),"MSG|IN|%u|%s|%s|%s",
      (unsigned)(i+1),m.from,m.id[0]?m.id:"-",m.text);
  } else {
    snprintf(line,sizeof(line),"MSG|INBOX|END");
  }
  if(bleQueueLine(line)){
    if(bleMsgReadIndex>bleMsgReadCount)bleMsgReadIndex=-1;
    else bleMsgReadIndex++;
  }
}
bool bleMessageCommand(const char* cmd){
  if(!strcmp(cmd,"msg hello")){
    bleReply("MSG|HELLO|B7|BLE_APRS_MESSAGING");
    bleMessageStatus();
    return true;
  }
  if(!strcmp(cmd,"msg status")){
    bleMessageStatus();return true;
  }
  if(!strcmp(cmd,"msg inbox")){
    bleMessageStartInbox();
    return true;
  }
  if(!strcmp(cmd,"msg cancel")){
    const bool active=ta1fmMsgTxState==TA1FM_TX_QUEUED ||
                      ta1fmMsgTxState==TA1FM_TX_WAIT_ACK;
    if(active)ta1fmMessageTxUsb("msg cancel");
    bleReply(active?"MSG|CANCELLED":"MSG|ERR|NO_PENDING_MESSAGE");
    bleMessageStatus();
    return true;
  }
  if(!strcmp(cmd,"msg live")){
    char line[155]={};ta1fmBuildLiveLine(line,sizeof(line));bleReply(line);return true;
  }
  const bool send3=!strncmp(cmd,"msg send3 ",10);
  const bool send2=!strncmp(cmd,"msg send2 ",10);
  if(send3||send2||!strncmp(cmd,"msg send ",9)){
    // Direct send; optional 1/2/3 total RF attempts, no extra permission.
    const uint8_t tries=send3?3U:(send2?2U:1U);
    const char* sendText=send3||send2?cmd+10:cmd+9;
    if(ta1fmMsgTxBuild(sendText,true,tries)){
      char reply[70]={};
      snprintf(reply,sizeof(reply),"MSG|QUEUED|%s|%s",ta1fmMsgTxTo,ta1fmMsgTxId);
      bleReply(reply);
    }else{
      bleReply("MSG|ERR|TX_REJECTED_CHECK_USB");
    }
    return true;
  }
  if(!strncmp(cmd,"msg ",4)){
    bleReply("MSG|ERR|UNKNOWN_MSG_COMMAND");
    return true;
  }
  return false;
}

void bleSendStatus() {
  if (!nativeUsb && !Bluefruit.connected()) return;
  char response[120];
  const unsigned int sats = gps.satellites.isValid() ? gps.satellites.value() : 0;
  snprintf(response, sizeof(response),
           "INFO|%s|%s|GPS=%u|SAT=%u|RF=%s|BAT=%.2f",
           stationCall, loraChipName(), gpsFix() ? 1U : 0U,
           sats, loraReady ? "OK" : "ERR", batteryV);
  bleQueueLine(response);
  char live[155]={};ta1fmBuildLiveLine(live,sizeof(live));
  bleReply(live);
}

// Each read response is a separate line; a slow consumer cannot overflow the
// TX FIFO, as the next line is generated only after the previous was sent.
void bleCfgSendNext() {
  if (bleCfgReadIndex < 0 || (!nativeUsb && bleTxOffset < bleTxLen)) return;
  char line[144] = {};
  switch (bleCfgReadIndex) {
    case 0: snprintf(line,sizeof(line),"CFG|BEGIN|V0.9.23"); break;
    case 1: snprintf(line,sizeof(line),"CFG|callsign=%s",stationCall); break;
    case 2: snprintf(line,sizeof(line),"CFG|chip=%s",loraChipName()); break;
    case 3: snprintf(line,sizeof(line),"CFG|seq=%lu",(unsigned long)directSeq); break;
    case 4: snprintf(line,sizeof(line),"CFG|direct=%s",directActive?"ACTIVE":"NONE"); break;
    case 5: snprintf(line,sizeof(line),"CFG|auto=%s",autoWxMode?"on":"off"); break;
    case 6: snprintf(line,sizeof(line),"CFG|positionMode=%s",positionMode?"smart":"fixed"); break;
    case 7: snprintf(line,sizeof(line),"CFG|fixedMin=%u",fixedPositionMin); break;
    case 8: snprintf(line,sizeof(line),"CFG|symbol=%c%c",positionSymbolTable,positionSymbol); break;
    case 9: snprintf(line,sizeof(line),"CFG|wx=%u",wxIntervalMin); break;
    case 10: snprintf(line,sizeof(line),"CFG|statusMin=%u",statusIntervalMin); break;
    case 11: snprintf(line,sizeof(line),"CFG|commentMin=%u",commentIntervalMin); break;
    case 12: snprintf(line,sizeof(line),"CFG|parkMin=%u",parkWaitMin); break;
    case 13: snprintf(line,sizeof(line),"CFG|comment=%s",commentText); break;
    case 14: snprintf(line,sizeof(line),"CFG|status=%s",statusText); break;
    case 15: snprintf(line,sizeof(line),"CFG|txPower=%d",loraTxPowerDbm); break;
    case 16: snprintf(line,sizeof(line),"CFG|smart=%u,%u,%u,%u,%u,%u",
       smartIntervalsSec[0],smartIntervalsSec[1],smartIntervalsSec[2],
       smartIntervalsSec[3],smartIntervalsSec[4],smartIntervalsSec[5]); break;
    case 17: snprintf(line,sizeof(line),"CFG|smartMotion=%s",beaconOnFirstMove?"on":"off"); break;
    case 18: snprintf(line,sizeof(line),"CFG|beaconBattery=%s",beaconBatteryVoltage?"on":"off"); break;
    case 19: snprintf(line,sizeof(line),"CFG|oledDriver=%s",oledType==1?"sh1106":"ssd1306"); break;
    case 20: snprintf(line,sizeof(line),"CFG|oledSleep=%u",oledSleepMode); break;
    case 21: snprintf(line,sizeof(line),"CFG|parkSymbol=%c%c",(char)parkedSymbolTable,parkedSymbol); break;
    case 22: snprintf(line,sizeof(line),"CFG|bleEnabled=%s",bleEnabled?"on":"off"); break;
    case 23: snprintf(line,sizeof(line),"CFG|stationMode=%s",stationMode?"digi":"tracker");break;
    case 24: snprintf(line,sizeof(line),"CFG|digiBeaconMin=%u",digiBeaconMin);break;
    case 25: snprintf(line,sizeof(line),"CFG|digiPath=%u",digiPath);break;
    case 26: snprintf(line,sizeof(line),"CFG|digiLat=%.5f",digiLatE5/100000.0);break;
    case 27: snprintf(line,sizeof(line),"CFG|digiLon=%.5f",digiLonE5/100000.0);break;
    case 28: snprintf(line,sizeof(line),"CFG|END"); break;
    default: bleCfgReadIndex=-1; return;
  }
  if (bleQueueLine(line)) { bleCfgReadIndex++; }
}

bool bleParseNumber(const char* value, uint16_t &out, uint16_t minVal, uint16_t maxVal) {
  if (!value || !*value || strlen(value)>5) return false;
  for (const char* p=value;*p;p++) if (*p<'0'||*p>'9') return false;
  unsigned long n=strtoul(value,nullptr,10);
  if (n<minVal || n>maxVal) return false;
  out=(uint16_t)n; return true;
}

bool bleParseInterval(const char* value, uint8_t &out) {
  if (!strcmp(value,"off") || !strcmp(value,"0")) { out=0;return true; }
  if (!strcmp(value,"15") || !strcmp(value,"30") || !strcmp(value,"60")) {
    out=(uint8_t)atoi(value); return true;
  }
  return false;
}

bool bleStageValue(const char* key, const char* v) {
  uint16_t n=0;

  if (!strcmp(key,"bleEnabled")) {
    if(strcmp(v,"on") && strcmp(v,"off"))return false;
    bleDraft.bleEnabled=!strcmp(v,"on");return true;
  }
  if (!strcmp(key,"stationMode")) {
    if(strcmp(v,"tracker") && strcmp(v,"digi"))return false;
    bleDraft.stationMode=!strcmp(v,"digi")?1:0;return true;
  }
  if (!strcmp(key,"digiBeaconMin")) {
    if(!bleParseNumber(v,n,10,60)||(n!=10&&n!=15&&n!=30&&n!=60))return false;
    bleDraft.digiBeaconMin=(uint8_t)n;return true;
  }
  if (!strcmp(key,"digiPath")) {
    if(!bleParseNumber(v,n,1,2))return false;
    bleDraft.digiPath=(uint8_t)n;return true;
  }
  if (!strcmp(key,"digiLat") || !strcmp(key,"digiLon")) {
    char* end=nullptr;double d=strtod(v,&end);
    bool isLat=!strcmp(key,"digiLat");
    if(!end||end==v||*end!='\0'||!isfinite(d)||fabs(d)>(isLat?90.0:180.0))return false;
    if(isLat)bleDraft.digiLatE5=(int32_t)lround(d*100000.0);
    else bleDraft.digiLonE5=(int32_t)lround(d*100000.0);
    return true;
  }
  if (!strcmp(key,"callsign")) {
    char call[12]={}; if (strlen(v)>=sizeof(call)) return false;
    for (size_t i=0;i<strlen(v);i++) call[i]=(char)toupper((unsigned char)v[i]);
    if (!validateCall(call)) return false;
    strcpy(bleDraft.callsign,call); return true;
  }
  if (!strcmp(key,"auto")) {
    if (strcmp(v,"on") && strcmp(v,"off")) return false;
    bleDraft.autoMode=!strcmp(v,"on")?1:0; return true;
  }
  if (!strcmp(key,"positionMode")) {
    if (strcmp(v,"smart") && strcmp(v,"fixed")) return false;
    bleDraft.positionMode=!strcmp(v,"smart")?1:0; return true;
  }
  if (!strcmp(key,"fixedMin")) {
    if (!bleParseNumber(v,n,1,15) || (n!=1&&n!=3&&n!=5&&n!=10&&n!=15)) return false;
    bleDraft.fixedMin=(uint8_t)n; return true;
  }
  if (!strcmp(key,"parkSymbol")) {
    if (strlen(v)!=2 || (v[0]!='/' && v[0]!='\\') || v[1]<'!' || v[1]>'~') return false;
    bleDraft.reserved[1]=(uint8_t)v[0];bleDraft.reserved[2]=(uint8_t)v[1];return true;
  }
  if (!strcmp(key,"chip")) {
    if (!strcmp(v,"SX1262"))bleDraft.reserved[0]=CHIP_SX1262;
    else if (!strcmp(v,"SX1268"))bleDraft.reserved[0]=CHIP_SX1268;
    else return false;
    return true;
  }
  if (!strcmp(key,"symbol")) {
    if (!strcmp(v,"car")) {bleDraft.symbolTable='/';bleDraft.symbol='>';return true;}
    if (!strcmp(v,"walker")) {bleDraft.symbolTable='/';bleDraft.symbol='[';return true;}
    if (!strcmp(v,"house")) {bleDraft.symbolTable='/';bleDraft.symbol='-';return true;}
    // Other valid APRS 2-character symbols are supported by text command.
    if (strlen(v)==2 && (v[0]=='/' || v[0]=='\\') && v[1]>='!' && v[1]<='~') {
      bleDraft.symbolTable=v[0]; bleDraft.symbol=v[1]; return true;
    }
    return false;
  }
  if (!strcmp(key,"wx")) return bleParseInterval(v,bleDraft.wxMin);
  if (!strcmp(key,"statusMin")) return bleParseInterval(v,bleDraft.statusMin);
  if (!strcmp(key,"commentMin")) {
    if (!strcmp(v,"each") || !strcmp(v,"1")) { bleDraft.commentMin=1; return true; }
    return bleParseInterval(v,bleDraft.commentMin);
  }
  if (!strcmp(key,"parkMin")) {
    if (!bleParseNumber(v,n,1,5) || (n!=1&&n!=3&&n!=5)) return false;
    bleDraft.parkMin=(uint8_t)n; return true;
  }
  if (!strcmp(key,"comment")) {
    if (!validText(v)) return false;
    strcpy(bleDraft.comment,v);return true;
  }
  if (!strcmp(key,"status")) {
    if (!validText(v)) return false;
    strcpy(bleDraft.status,v);return true;
  }
  if (!strcmp(key,"txPower")) {
    if (!bleParseNumber(v,n,1,22)) return false;
    bleDraft.power=(int8_t)n;return true;
  }
  if (!strcmp(key,"smart")) {
    int a[6]={};char extra=0;uint16_t rates[6]={};
    if (sscanf(v,"%d,%d,%d,%d,%d,%d%c",&a[0],&a[1],&a[2],&a[3],&a[4],&a[5],&extra)!=6) return false;
    for(int i=0;i<6;i++) { if(a[i]<10||a[i]>3600)return false; rates[i]=(uint16_t)a[i]; }
    if (!validSmartIntervals(rates))return false;
    memcpy(bleDraft.intervals,rates,sizeof(rates));return true;
  }
  if (!strcmp(key,"smartMotion")) {
    if (strcmp(v,"on") && strcmp(v,"off"))return false;
    bleDraft.firstMotion=!strcmp(v,"on")?1:0;return true;
  }
  if (!strcmp(key,"beaconBattery")) {
    if (strcmp(v,"on") && strcmp(v,"off"))return false;
    bleDraft.battery=!strcmp(v,"on")?1:0;return true;
  }
  if (!strcmp(key,"oledSleep")) {
    if (!bleParseNumber(v,n,0,6))return false;
    bleDraft.sleepMode=(uint8_t)n;return true;
  }
  if (!strcmp(key,"oledDriver")) {
    if (!strcmp(v,"sh1106")) bleDraft.display=1;
    else if (!strcmp(v,"ssd1306")) bleDraft.display=2;
    else return false;
    return true;
  }
  // Dangerous flash initialization is intentionally unavailable over BLE.
  return false;
}

void bleApplyRecord(const DirectRecord& r) {
  strncpy(stationCall,r.callsign,sizeof(stationCall)-1);stationCall[sizeof(stationCall)-1]=0;
  callsignValid=validateCall(stationCall);
  autoWxMode=r.autoMode;wxIntervalMin=r.wxMin;parkWaitMin=r.parkMin;
  positionSymbolTable=(uint8_t)r.symbolTable;positionSymbol=r.symbol;
  parkedSymbolTable=r.reserved[1]?r.reserved[1]:'\\';parkedSymbol=r.reserved[2]?(char)r.reserved[2]:'P';
  positionMode=r.positionMode;fixedPositionMin=r.fixedMin;
  statusIntervalMin=r.statusMin;commentIntervalMin=r.commentMin;
  memcpy(smartIntervalsSec,r.intervals,sizeof(smartIntervalsSec));
  beaconOnFirstMove=r.firstMotion!=0;beaconBatteryVoltage=r.battery!=0;
  memcpy(commentText,r.comment,sizeof(commentText));
  memcpy(statusText,r.status,sizeof(statusText));
  oledSleepMode=r.sleepMode;loraTxPowerDbm=r.power;
  bleEnabled=r.bleEnabled!=0;
  stationMode=r.stationMode;
  digiBeaconMin=r.digiBeaconMin;
  digiPath=r.digiPath;
  digiLatE5=r.digiLatE5;digiLonE5=r.digiLonE5;
}

bool bleSwitchHardwarePower(int8_t target) {
  if (!loraReady || !radio) return false;
  const int8_t previous=loraTxPowerDbm;
  radio->standby();
  if (ta1fmRfTestSetOutputPower(target)!=RADIOLIB_ERR_NONE) {
    loraReady=radio->startReceive()==RADIOLIB_ERR_NONE;return false;
  }
  if (radio->startReceive()!=RADIOLIB_ERR_NONE) {
    radio->standby();ta1fmRfTestSetOutputPower(previous);
    loraReady=radio->startReceive()==RADIOLIB_ERR_NONE;
    return false;
  }
  loraRxFlag=false;
  return true;
}

void bleCommitDraft() {
  if (!bleWriteUnlocked()) { bleReply("ERR|LOCKED|OPEN ON WEB PANEL"); return; }
  if (!bleDraftValid) { bleReply("ERR|NO TRANSACTION");return; }
  if (!directActive) { bleReply("ERR|DIRECT INACTIVE");return; }
  if (bleDraftSeq!=directSeq) {bleDraftValid=false;bleReply("ERR|STALE SETTINGS");return;}
  if (!validateCall(bleDraft.callsign)||!validText(bleDraft.comment)||
      !validText(bleDraft.status)||!validSmartIntervals(bleDraft.intervals)||
      !validTxPower(bleDraft.power)||bleDraft.parkMin==0||bleDraft.parkMin>5||
      (bleDraft.display!=1 && bleDraft.display!=2) ||
      (bleDraft.reserved[0]!=CHIP_SX1262 && bleDraft.reserved[0]!=CHIP_SX1268) ||
      (bleDraft.reserved[1]!='/' && bleDraft.reserved[1]!='\\') ||
      bleDraft.reserved[2]<'!' || bleDraft.reserved[2]>'~' ||
      bleDraft.bleEnabled>1 || bleDraft.stationMode>1 ||
      (bleDraft.digiBeaconMin!=10 && bleDraft.digiBeaconMin!=15 &&
       bleDraft.digiBeaconMin!=30 && bleDraft.digiBeaconMin!=60) ||
      (bleDraft.digiPath!=1 && bleDraft.digiPath!=2) ||
      bleDraft.digiLatE5 < -9000000L || bleDraft.digiLatE5 > 9000000L ||
      bleDraft.digiLonE5 < -18000000L || bleDraft.digiLonE5 > 18000000L ||
      (bleDraft.stationMode && (!bleDraft.digiLatE5 || !bleDraft.digiLonE5))) {
    bleReply("ERR|INVALID SETTINGS");return;
  }
  DirectRecord before={}; directSnapshot(before);
  const bool oledChanged=before.display!=bleDraft.display;
  // BLE does not enter the USB/physical preview state; do not override a running preview.
  if (oledChanged && page==PAGE_OLED_CONFIRM) {
    bleReply("ERR|OLED PREVIEW ACTIVE"); return;
  }
  const bool chipChanged=before.reserved[0]!=bleDraft.reserved[0];
  const bool powerChanged=before.power!=bleDraft.power;
  if (chipChanged && powerChanged) { bleReply("ERR|CHANGE CHIP SEPARATELY"); return; }
  if (powerChanged && !bleSwitchHardwarePower(bleDraft.power)) {
    bleReply("ERR|RF POWER REJECTED");return;
  }
  const bool bleChanged=before.bleEnabled!=bleDraft.bleEnabled;
  const bool digiChanged=before.stationMode!=bleDraft.stationMode ||
      before.digiBeaconMin!=bleDraft.digiBeaconMin ||
      before.digiLatE5!=bleDraft.digiLatE5 || before.digiLonE5!=bleDraft.digiLonE5;
  const bool timersChanged = before.autoMode!=bleDraft.autoMode ||
      before.positionMode!=bleDraft.positionMode || before.fixedMin!=bleDraft.fixedMin ||
      before.parkMin!=bleDraft.parkMin ||
      memcmp(before.intervals,bleDraft.intervals,sizeof(before.intervals))!=0 ||
      strcmp(before.callsign,bleDraft.callsign)!=0;
  bleApplyRecord(bleDraft);
  const uint8_t oldChip=loraChip;
  loraChip=bleDraft.reserved[0];
  // Save the requested driver in the SAME A/B transaction as all other settings.
  // Initialize the new OLED only after flash verification succeeds.
  oledType=bleDraft.display;
  if (!directWrite()) {
    loraChip=oldChip;
    oledType=before.display;
    bleApplyRecord(before);
    if (powerChanged)bleSwitchHardwarePower(before.power);
    bleReply("ERR|FLASH VERIFY FAILED");return;
  }
  if (oledChanged) {
    // BLE direct-save: no 20s preview, no confirmation countdown.
    // If the driver is wrong, BLE/USB or BOOT 3s recovery can restore the screen.
    initOled(oledType);
    wakeOled();
    consoleOut.print("[OLED] BLE DRIVER SAVED: ");
    consoleOut.println(oledType==1 ? "SH1106" : "SSD1306");
  }
  if (chipChanged) {
    // Driver remains configured for previous chip until power cycle.
    radio->standby();loraReady=false;
    loraRecoverySuppressed=true;
    consoleOut.println("[CHIP] SAVED. RESTART REQUIRED. RF TX disabled until restart.");
  }
  bleCloseWriteWindow(); // Kayit sonrasi kaydetme tekrar KAPALI.
  if (timersChanged)resetAutoTimers();
  if (before.wxMin!=wxIntervalMin)wxDueAt=wxIntervalMin?millis()+(uint32_t)wxIntervalMin*60000UL:0;
  if (before.statusMin!=statusIntervalMin)statusDueAt=statusIntervalMin?millis()+(uint32_t)statusIntervalMin*60000UL:0;
  if (before.commentMin!=commentIntervalMin)lastCommentTxAt=0;
  if (before.sleepMode!=oledSleepMode)wakeOled();
  if (digiChanged) {digiNextBeacon=0;resetAutoTimers();}
  // The ACK is queued before BLE is disconnected by blePoll().
  if (bleChanged && bleEnabled)bleApplyRadioState();
  char ack[48];snprintf(ack,sizeof(ack),"ACK|SAVE|%lu",(unsigned long)directSeq);
  bleReply(ack);
  bleReply("LOCK|CLOSED");
  if (bleChanged && !bleEnabled)bleOffPendingAt=millis()+2400UL;
}

void bleStart() {
  Bluefruit.begin();
  Bluefruit.setName("nRF52_Lora_Tracker");
  Bluefruit.setTxPower(4);
  ta1fmBleUart.begin();
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(ta1fmBleUart);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(bleEnabled);
  Bluefruit.Advertising.setInterval(160,320);
  bleStackReady=true;
  if(bleEnabled) Bluefruit.Advertising.start(0);
  consoleOut.println(bleEnabled?"[BLE] Advertising: nRF52_Lora_Tracker":"[BLE] OFF from saved config");
}

static void nativeProtocol(char *bleCommand) {
  uint32_t &arm=nativeUsb?usbArm:bleDfuArmedUntil;
  // No PIN: explicit enable switch required for flash writes.

  if (!strcmp(bleCommand,"info")||!strcmp(bleCommand,"p"))bleSendStatus();
  else if (!strcmp(bleCommand,"ping"))bleReply("PONG|TA1FM|" FW_VERSION_BLE);
  else if (!strcmp(bleCommand,"version?")) bleReply("VERSION|" FW_VERSION "|" FW_CHANNEL);
  else if (!strcmp(bleCommand,"dfu arm")) {
    if (!bleWriteUnlocked()) bleReply("DFU|ERR|ENABLE_SAVE_FIRST");
    else if (bleDfuRebootAt) bleReply("DFU|ERR|ALREADY_PENDING");
    else { arm = millis() + 15000UL; bleReply("DFU|ARMED|15"); }
  }
  else if (!strcmp(bleCommand,"dfu cancel")) {
    arm = 0; bleReply("DFU|CANCELLED");
  }
  else if (!strcmp(bleCommand,"dfu go")) {
    if (!bleWriteUnlocked()) bleReply("DFU|ERR|ENABLE_SAVE_FIRST");
    else if (!arm || (int32_t)(millis()-arm)>=0) {
      arm = 0; bleReply("DFU|ERR|NOT_ARMED");
    } else {
      arm = 0;
      bleDfuRebootAt = millis() + 2500UL;
      bleReply("DFU|STARTING|AdaDFU");
      consoleOut.println("[DFU] BLE confirmed; OTA bootloader in ~2.5s");
    }
  }
  else if (ta1fmPresetCommand(bleCommand,true)) { /* read-only or guarded preset transaction */ }
  else if (ta1fmAddonCommand(bleCommand,true)) { /* nonpersistent feature control */ }
  else if (!nativeUsb && bleMessageCommand(bleCommand)) { /* handled separately */ }
  // Only the battery commands may use this bridge. Keep the USB parser,
  // range checks, A/B verification and rollback as the single write path.
  else if (!strcmp(bleCommand,"battery?") || !strcmp(bleCommand,"battery factor?")) {
    char response[48];
    snprintf(response,sizeof(response),"[BATTERY] factor=%.4f",batteryFactor);
    bleReply(response);
  }
  else if (!strncmp(bleCommand,"battery factor ",15)) {
    if (!bleWriteUnlocked()) bleReply("[BATTERY] ERR LOCKED");
    else if (bleDraftValid) bleReply("[BATTERY] ERR TRANSACTION");
    else {
      const uint32_t previousSeq=directSeq;
      handleUsbCommand(bleCommand);
      if (directSeq==previousSeq) bleReply("[BATTERY] SAVE FAILED");
      else {
        bleCloseWriteWindow();
        char response[48];
        snprintf(response,sizeof(response),"[BATTERY] SAVED factor=%.4f",batteryFactor);
        bleReply(response);
        bleReply("LOCK|CLOSED");
      }
    }
  }
  else if (!strcmp(bleCommand,"cfg?")) { int8_t savedIndex=bleCfgReadIndex;
    bleCfgReadIndex=0;bleReply("ACK|READ|START");
    if(nativeUsb){for(int i=0;i<32 && bleCfgReadIndex>=0;i++)bleCfgSendNext();bleCfgReadIndex=savedIndex;} }
  else if (!strcmp(bleCommand,"cfg lock?")) bleReplyLockState();
  else if (!strcmp(bleCommand,"cfg lock")) {
    bleCloseWriteWindow(); bleReply("LOCK|CLOSED");
    consoleOut.println("[BLE] EDIT LOCKED (web)");
  }
  else if (!strcmp(bleCommand,"cfg enable on")) {
    if(nativeUsb)usbGate=true;else bleSavingEnabled=true;
    bleReplyLockState();
    consoleOut.println("[BLE] SAVE ENABLED (no PIN)");
  }
  else if (!strcmp(bleCommand,"cfg enable off")) {
    bleCloseWriteWindow();bleReplyLockState();
  }
  else if (!strcmp(bleCommand,"cfg begin")) {
    if (!bleWriteUnlocked())bleReply("ERR|LOCKED|OPEN ON WEB PANEL");
    else if (!directActive)bleReply("ERR|DIRECT INACTIVE");
    else {directSnapshot(bleDraft);bleDraftSeq=directSeq;bleDraftValid=true;bleReply("ACK|BEGIN|READY");}
  }
  else if (!strcmp(bleCommand,"cfg cancel")) {bleDraftValid=false;bleReply("ACK|CANCEL|OK");}
  else if (!strcmp(bleCommand,"cfg save"))bleCommitDraft();
  else if (!strncmp(bleCommand,"set ",4)) {
    if (!bleWriteUnlocked())bleReply("ERR|LOCKED|OPEN ON WEB PANEL");
    else if (!bleDraftValid)bleReply("ERR|NO TRANSACTION");
    else {
      char *key=bleCommand+4; char *space=strchr(key,' ');
      if (!space||!space[1])bleReply("ERR|BAD SET COMMAND");
      else {
        *space=0;
        if (!bleStageValue(key,space+1))bleReply("ERR|INVALID KEY OR VALUE");
        else {char ack[64];snprintf(ack,sizeof(ack),"ACK|%s|STAGED",key);bleReply(ack);}
      }
    }
  }
  else bleReply("ERR|UNKNOWN COMMAND");

}


static bool dropBle=false;
static uint32_t resetAt=0,gateAt=0,usbGateAt=0;
static bool pendingProbe=false,probeBle=false;
static bool gsvWait=false,gsvBle=false;
static uint8_t gsvFrame[14],gsvPos=0;
static uint32_t gsvAt=0;
static void replyTo(bool b,const char *msg){if(b)bleReply(msg);else Serial.println(msg);}
static bool starts3(const char *s,const char *p){return !strncmp(s,p,strlen(p));}
static bool sensitive3(const char *c){
  static const char *const exact[]={"u","oled confirm","flash init","preset commit","cfg save","reboot","factory reset","dfu","dfu go"};
  static const char *const prefixes[]={"battery factor ","notify save ","chip ","ble ","mode ","digi ","sleep ","c ","power ","smart ","motion ","batt ","a ","x ","k ","parksymbol ","symbol ","s ","comment ","status ","z ","j ","f ","i "};
  for(auto p:exact)if(!strcmp(c,p))return true;
  for(auto p:prefixes)if(starts3(c,p))return true;
  return false;
}

static void bkClose(bool b){
  if(bkActive && bkBle==b){bkActive=false;bkUsed=0;}
  if(b){bleCloseWriteWindow();bleDfuArmedUntil=0;}
  else {usbGate=false;usbArm=0;}
}
static void bkFail(bool b,const char *why){
  if(bkActive && b==bkBle)bkClose(b);
  replyTo(b,why);
  if(b&&!bleSavingEnabled)bleReply("LOCK|CLOSED");
}
static bool bkEvery(int n){return n==0 || n==15 || n==30 || n==60;}
static bool bkString(const char *p,unsigned n){
  unsigned used=strnlen(p,n);
  if(used==n)return false;
  for(unsigned i=used;i<n;i++)if(p[i])return false;
  return true;
}
static bool bkValid(DirectRecord& r,Ta1fmPresetRecord& p,Ta1fmBatteryRecord& t){
  uint8_t count=0;
  if(!bkString(r.callsign,12)||!bkString(r.comment,63)||!bkString(r.status,63)||
     !bkString(p.to,12)||!bkString(p.list,201))return false;
  const bool empty=!strcmp(r.callsign,"NOCALL");
  if(empty ? (r.autoMode||r.stationMode) : !validateCall(r.callsign))return false;
  if(!validText(r.comment)||!validText(r.status)||!validSmartIntervals(r.intervals)||
     !validTxPower(r.power)||!ta1fmPresetValidate(p.to,p.list,&count)||
     (p.list[0]&&!p.to[0]))return false;
  return (r.display==1||r.display==2) && (r.utc==0||r.utc==3) && r.sleepMode<=6 &&
    r.autoMode<=2 && bkEvery(r.wxMin) && (r.parkMin==1||r.parkMin==3||r.parkMin==5) &&
    (r.symbolTable=='/'||r.symbolTable=='\\') && r.symbol>='!' && r.symbol<='~' &&
    (r.reserved[1]=='/'||r.reserved[1]=='\\') && r.reserved[2]>='!' && r.reserved[2]<='~' &&
    (r.reserved[0]==CHIP_SX1262||r.reserved[0]==CHIP_SX1268) &&
    r.positionMode<=1 && (r.fixedMin==1||r.fixedMin==3||r.fixedMin==5||r.fixedMin==10||r.fixedMin==15) &&
    bkEvery(r.statusMin) && (r.commentMin==1||bkEvery(r.commentMin)) &&
    r.firstMotion<=1 && r.battery<=1 && r.bleEnabled<=1 && r.stationMode<=1 &&
    (r.digiBeaconMin==10||r.digiBeaconMin==15||r.digiBeaconMin==30||r.digiBeaconMin==60) &&
    (r.digiPath==1||r.digiPath==2) && r.digiLatE5>=-9000000 && r.digiLatE5<=9000000 &&
    r.digiLonE5>=-18000000 && r.digiLonE5<=18000000 && (!r.stationMode||(r.digiLatE5&&r.digiLonE5)) &&
    (p.reserved[2]==15||p.reserved[2]==30||p.reserved[2]==60) &&
    isfinite(t.factor)&&t.factor>=1.0f&&t.factor<=5.0f;
}
static void bkClean(char *p,size_t n){
  const size_t len=strnlen(p,n);
  if(len<n)memset(p+len,0,n-len);
}
static bool bkStored(){
  DirectRecord r={};Ta1fmPresetRecord p={};Ta1fmBatteryRecord t={};
  if(!directActive||!directValid(directSlot,r)||r.seq!=directSeq)return false;
  // Mirror directLoad migrations only for pre-extension records. Do not hide corrupt extensions.
  if(r.schema==1){r.bleEnabled=1;r.stationMode=0;r.digiBeaconMin=15;r.digiPath=1;r.digiLatE5=r.digiLonE5=0;}
  if(!r.reserved[0])r.reserved[0]=CHIP_SX1268;
  if(!r.reserved[1])r.reserved[1]='\\';
  if(!r.reserved[2])r.reserved[2]='P';
  if(!ta1fmPresetRead(directSlot,directSeq,p)){
    if(p.magic!=0xffffffffUL&&p.magic!=0)return false;
    p=factoryPreset;
  }
  if(!p.reserved[0]&&!p.reserved[1]&&!p.reserved[2]){p.reserved[1]=2;p.reserved[2]=30;}
  if(!ta1fmBatteryRead(directSlot,directSeq,t)){
    if(t.magic!=0xffffffffUL&&t.magic!=0)return false;
    t.factor=1.73f;
  }
  bkClean(r.callsign,12);bkClean(r.comment,63);bkClean(r.status,63);bkClean(p.to,12);bkClean(p.list,201);
  return bkValid(r,p,t)&&bkCodec(r,p,t,false);
}
static void bkRead(bool b){
  if(!bkStored()){replyTo(b,"ERR|BK4|FLASH READ OR CRC");return;}
  char out[170];
  snprintf(out,sizeof(out),"BK4|META|%lu|%08lX|%s|TA1FM_MINIMESH_52840|%u|%u",
    (unsigned long)directSeq,(unsigned long)directCrc(bkData,sizeof(bkData)),FW_VERSION_BLE,bkRadio,bkDisplay);
  replyTo(b,out);
  static const char hex[]="0123456789ABCDEF";
  for(unsigned i=0;i<sizeof(bkData);i+=64){
    int j=snprintf(out,sizeof(out),"BK4|DATA|%u|",i);
    for(unsigned k=i;k<i+64 && k<sizeof(bkData);k++){
      out[j++]=hex[bkData[k]>>4];out[j++]=hex[bkData[k]&15];
    }
    out[j]=0;replyTo(b,out);
  }
  replyTo(b,"BK4|END");
}
static int bkNib(char c){return c>='0'&&c<='9'?c-'0':c>='A'&&c<='F'?c-'A'+10:-1;}
static void bkCommand(const char *c,bool b,bool confirmed){
  if(bkActive && bkBle!=b){replyTo(b,"ERR|BK4|BUSY");return;}
  if(!strcmp(c,"bk4 cancel")){bkClose(b);replyTo(b,"BK4|CANCEL");if(b)bleReply("LOCK|CLOSED");return;}
  if(!strcmp(c,"bk4 read")&&!bkActive){bkRead(b);return;}
  if((b&&!bleWriteUnlocked())||!directActive||bleDraftValid||ta1fmPresetDraftActive||
     page==PAGE_OLED_CONFIRM||bleDfuArmedUntil||usbArm){
    bkFail(b,"ERR|BK4|LOCKED OR BUSY");return;
  }
  if(!bkActive && starts3(c,"bk4 begin ")){
    unsigned long seq=0,sum=0;char extra=0;
    if(sscanf(c+10,"%10lu %8lx%c",&seq,&sum,&extra)!=2 || !seq || seq!=directSeq || !bkStored()){
      bkClose(b);bkFail(b,"ERR|BK4|STALE OR INVALID");return;
    }
    bkActive=true;bkBle=b;bkAt=millis();bkUsed=0;bkSeq=seq;bkCrc=sum;
    replyTo(b,"BK4|READY");return;
  }
  if(!bkActive || directSeq!=bkSeq){bkFail(b,"ERR|BK4|STALE");return;}
  if(starts3(c,"bk4 part ")){
    char *end=nullptr;unsigned long at=strtoul(c+9,&end,10);
    if(end==c+9||*end!=' '||at!=bkUsed){bkFail(b,"ERR|BK4|ORDER");return;}
    const char *hex=end+1;const size_t n=strlen(hex);
    if(!n||n%2||n>128||bkUsed+n/2>sizeof(bkData)){bkFail(b,"ERR|BK4|LENGTH");return;}
    for(unsigned i=0;i<n;i+=2){
      int a=bkNib(hex[i]),d=bkNib(hex[i+1]);
      if(a<0||d<0){bkFail(b,"ERR|BK4|HEX");return;}
      bkData[bkUsed++]=(uint8_t)((a<<4)|d);
    }
    bkAt=millis();char out[34];snprintf(out,sizeof(out),"BK4|PART|%u",bkUsed);replyTo(b,out);return;
  }
  if(!confirmed||strcmp(c,"bk4 save")||bkUsed!=sizeof(bkData)||bkCrc!=directCrc(bkData,sizeof(bkData))){
    bkFail(b,"ERR|BK4|INCOMPLETE OR CRC");return;
  }
  DirectRecord r={};Ta1fmPresetRecord p={};Ta1fmBatteryRecord t={};
  if(!bkCodec(r,p,t,true)||!bkValid(r,p,t)){bkFail(b,"ERR|BK4|INVALID");return;}
  DirectRecord prev={};
  if(!directValid(directSlot,prev)||prev.seq!=bkSeq){bkFail(b,"ERR|BK4|STALE");return;}
  uint8_t oldChip=prev.reserved[0]?prev.reserved[0]:CHIP_SX1268;
  if((r.reserved[0]!=oldChip && r.reserved[0]!=bkRadio) ||
     (r.power!=prev.power && (r.reserved[0]!=bkRadio||!loraReady)) ||
     (r.display!=prev.display && r.display!=bkDisplay)){
    bkFail(b,"ERR|BK4|HARDWARE");return;
  }
  const int8_t priorPower=loraTxPowerDbm;
  const bool powerChanged=r.power!=priorPower;
  if(powerChanged&&!bleSwitchHardwarePower(r.power)){bkFail(b,"ERR|BK4|RF POWER");return;}
  cmdApproved=true;bkWriting=true;
  const bool ok=directWrite();
  bkWriting=false;cmdApproved=false;
  if(!ok){
    if(powerChanged)bleSwitchHardwarePower(priorPower);
    bkFail(b,"ERR|BK4|FLASH VERIFY");return;
  }
  bkClose(b);
  if(!directLoad()||!bkStored()||directCrc(bkData,sizeof(bkData))!=bkCrc){
    bkFail(b,"ERR|BK4|READBACK");return;
  }
  // The driver selected at boot can differ from a saved fallback preference.
  if(bkRadio)loraChip=bkRadio;
  if(bkDisplay)oledType=bkDisplay;
  ta1fmBuzzerInit();ta1fmPresetIndex=0;readBattery();resetAutoTimers();digiNextBeacon=0;
  if(bleEnabled)bleApplyRadioState();
  else if(Bluefruit.connected())bleOffPendingAt=millis()+18000UL;
  else bleApplyRadioState();
  char out[52];snprintf(out,sizeof(out),"BK4|SAVED|%lu|%08lX",(unsigned long)directSeq,(unsigned long)bkCrc);
  replyTo(b,out);if(b)bleReply("LOCK|CLOSED");
}
static void clearSession(bool b){
  if(bkActive&&bkBle==b)bkClose(b);
  if(b){dropBle=false;logBle=false;logPending[0]=0;logDropped=0;bleDfuArmedUntil=0;bleSavingEnabled=false;}
  else {usbArm=0;usbGate=false;}
  if(cfgUsb==!b)bleDraftValid=false;
  if(presetUsb==!b)ta1fmPresetDiscardDraft();
  if(gsvWait && gsvBle==b)gsvWait=false;
  if(pendingProbe && probeBle==b)pendingProbe=false;
  if(oledPreviewFromUsb && page==PAGE_OLED_CONFIRM && oledBle==b)oledUsbCancel();
}
static void gatePoll(){
  if(bkActive && (millis()-bkAt>=18000UL || (bkBle && (!bleSavingEnabled||millis()-gateAt>=60000UL))))bkClose(bkBle);
  const uint32_t t=millis();
  if(bleSavingEnabled && t-gateAt>=60000UL){bleCloseWriteWindow();bleDfuArmedUntil=0;bleReply("LOCK|CLOSED");}
  if(usbGate && t-usbGateAt>=60000UL){usbGate=false;usbArm=0;if(cfgUsb)bleDraftValid=false;}
  if(t-draftAt>=45000UL){bleDraftValid=false;ta1fmPresetDiscardDraft();}
}
static void commonLegacy(const char *line){
        if (strcmp(line, "b") == 0) {
          if (!bmeReady) probeBme();
          readBme();
          consoleOut.print("BME: "); consoleOut.print(bmeReady ? "OK" : "NONE");
          if (bmeValuesOK) { consoleOut.print(" C="); consoleOut.print(tempC,1); consoleOut.print(" RH="); consoleOut.print(humidity,1); consoleOut.print(" hPa="); consoleOut.print(pressureHPa,1); }
          consoleOut.println();
        } else if (strcmp(line, "g") == 0) {
          consoleOut.print("GPS chars="); consoleOut.print(gps.charsProcessed());
          consoleOut.print(" fix="); consoleOut.print(gpsFix());
          consoleOut.print(" sat="); consoleOut.println(gps.satellites.isValid()?gps.satellites.value():0);
        } else if (strcmp(line, "r") == 0) {
          consoleOut.print("[LORA] "); consoleOut.print(loraReady ? "RX OK" : "ERR");
          consoleOut.print(" code="); consoleOut.print(loraError);
          consoleOut.print(" received="); consoleOut.println(loraPackets);
        } else if (strcmp(line, "u") == 0) {
          const auto prior=utcOffset; utcOffset = (utcOffset == 0) ? 3 : 0; if(!saveConfig()){utcOffset=prior;return;}
          consoleOut.println(utcOffset == 0 ? "UTC" : "UTC+3");
        } else handleUsbCommand(line);

}
static void runCommand(char *raw,bool b) {
  consoleOut.finish();
  gatePoll();
  if (resetAt || bleDfuRebootAt || ta1fmOledDfuRebootAt){replyTo(b,"ERR|RESTART PENDING");return;}
  const bool confirmed=starts3(raw,"confirm ");
  char *c=raw+(confirmed?8:0);
  if(!*c)return;
  if(!strcmp(c,"c?")){char out[40];snprintf(out,sizeof(out),"CALL|%s",stationCall);replyTo(b,out);return;}
  if(!strcmp(c,"help")){
    if(b){replyTo(b,"HELP|Use p or ? for status and commands; full reference via USB help");}
    else {printCommandHelp();consoleOut.finish();}
    return;
  }
  if(starts3(c,"bk4 ")){
    if(b && bleTxLen-bleTxOffset>1200 && strcmp(c,"bk4 cancel")){bkFail(b,"ERR|BK4|BUSY");return;}
    bkCommand(c,b,confirmed);return;
  }
  if(bkActive){
    if(b==bkBle && (!strcmp(c,"cfg enable off")||!strcmp(c,"cfg lock")))bkClose(b);
    else {replyTo(b,"ERR|BK4|BUSY");return;}
  }
  const bool write=sensitive3(c);
  const bool cfg=starts3(c,"cfg ") || starts3(c,"set ");
  const bool preset=starts3(c,"preset ") && !starts3(c,"preset get ");
  const bool preview=!strcmp(c,"oled sh1106") || !strcmp(c,"oled ssd1306");
  const bool multi=write || cfg || preset || preview || !strcmp(c,"oled cancel") || starts3(c,"dfu ");
  if(b && (!strcmp(c,"flash init")||!strcmp(c,"gnss model atgm336h"))){bleReply("ERR|USB ONLY");return;}
  if(b && !strcmp(c,"dfu")){bleReply("ERR|USE dfu arm THEN confirm dfu go");return;}
  if(b && (bleTxLen-bleTxOffset)>1200){bleReply("ERR|BUSY|RETRY");return;}
  if(multi && strcmp(c,"cfg lock?") && strcmp(c,"cfg enable off") && strcmp(c,"cfg lock") &&
     ((bleDraftValid && (cfgUsb!=!b || !cfg)) ||
      (ta1fmPresetDraftActive && (presetUsb!=!b || (!preset && strcmp(c,"cfg enable on")))) ||
      (page==PAGE_OLED_CONFIRM && (!oledPreviewFromUsb || oledBle!=b || !starts3(c,"oled "))))){
    replyTo(b,"ERR|BUSY|OTHER TRANSACTION");return;
  }
  if(write && !confirmed){replyTo(b,"CONFIRM|Repeat as: confirm <command>");return;}
  if(b && (write || preview || !strcmp(c,"gnss gsv on") || starts3(c,"testmsg ") || starts3(c,"msg testack ")) && !bleWriteUnlocked()){
    bleReply("ERR|LOCKED|cfg enable on");return;
  }
  if(!strcmp(c,"logs on")||!strcmp(c,"logs off")||!strcmp(c,"logs?")){
    if(b && strcmp(c,"logs?")){logBle=!strcmp(c,"logs on");logPending[0]=0;}
    char out[70];snprintf(out,sizeof(out),"LOGSTATE|%s|DROP=%lu",!b||logBle?"ON":"OFF",(unsigned long)(b?logDropped:0));
    replyTo(b,out);return;
  }
  if(b && !strcmp(c,"p"))bleSendStatus();
  if(!strcmp(c,"radio?")){
    char out[220];snprintf(out,sizeof(out),"RADIO|%s|READY=%u|TX_OK=%lu|TX_ERR=%lu|LAST_ERR=%d|STREAK=%lu|RX_RETRY=%lu|REINIT=%lu|REINIT_OK=%lu|UNVERIFIED=%u|SUPPRESSED=%u",
      loraChipName(),(unsigned)loraReady,(unsigned long)rfTxOk,(unsigned long)rfTxErr,(int)rfLastTxError,(unsigned long)rfTxStreak,(unsigned long)rfRxAttempts,(unsigned long)rfReinitAttempts,(unsigned long)rfReinitOk,(unsigned)rfReinitFailures,(unsigned)loraRecoverySuppressed);
    replyTo(b,out);return;
  }
  if(!strcmp(c,"live?")){
    char out[175];snprintf(out,sizeof(out),"LIVE3|%s|%s|%u|%u|%s|%s|%lu|%lu|%.11s|%.2f|%.11s",
      FW_VERSION_BLE,directActive?"ACTIVE":"INACTIVE",gpsFix()?1U:0U,gps.satellites.isValid()?(unsigned)gps.satellites.value():0U,
      loraChipName(),loraReady?"OK":"ERR",(unsigned long)txSuccesses,(unsigned long)wxSuccesses,lastHeardCall,batteryV,stationCall);
    replyTo(b,out);return;
  }
  if((pendingProbe||gsvWait) && starts3(c,"gnss ")){replyTo(b,"ERR|GNSS BUSY");return;}
  if(b && (!strcmp(c,"dfu go")||!strcmp(c,"reboot")||!strcmp(c,"factory reset")) &&
     bleTxLen-bleTxOffset>450){bleReply("ERR|BUSY|DRAIN");return;}
  if(!strcmp(c,"cfg enable on")){if(b)gateAt=millis();else usbGateAt=millis();}
  if(!strcmp(c,"cfg enable off")||!strcmp(c,"cfg lock")){if(b)bleDfuArmedUntil=0;else usbArm=0;}
  if(!strcmp(c,"cfg begin"))cfgUsb=!b;
  if(starts3(c,"preset begin "))presetUsb=!b;
  if(cfg||preset)draftAt=millis();
  if(preview)oledBle=b;
  const bool protocol=cfg || !strcmp(c,"cfg?") || !strcmp(c,"info") || !strcmp(c,"ping") || starts3(c,"dfu ") ||
    (b && (starts3(c,"preset")||starts3(c,"buzzer")||starts3(c,"notify")||starts3(c,"telem")||
    starts3(c,"battery")||!strcmp(c,"msg hello")||!strcmp(c,"msg status")||!strcmp(c,"msg inbox")||
    !strcmp(c,"msg cancel")||!strcmp(c,"msg live")||starts3(c,"msg send ")||starts3(c,"msg send2 ")||starts3(c,"msg send3 ")));
  cmdApproved=confirmed && write;
  const uint32_t prior=directSeq;
  if(!strcmp(c,"reboot")||!strcmp(c,"factory reset")){
    const bool factory=!strcmp(c,"factory reset");
    writingDefaults=factory;
    const bool ok=!factory || directWrite();
    writingDefaults=false;
    if(ok){
      if(b)bleCloseWriteWindow();
      replyTo(b,factory?"SYS|FACTORY|VERIFIED":"SYS|REBOOT|READY");
      resetAt=millis()+(b?2200UL:550UL);
    } else replyTo(b,"ERR|FACTORY VERIFY FAILED");
  } else if(protocol){
    nativeUsb=!b; nativeBle=b;
    nativeProtocol(c);
    consoleOut.finish();nativeUsb=nativeBle=false;
  } else {
    remoteCommand=b;usbCommand=!b;
    commonLegacy(c);
    consoleOut.finish();remoteCommand=usbCommand=false;
  }
  if(write && !protocol && !resetAt && strcmp(c,"dfu")){
    replyTo(b,directSeq!=prior?"WRITE|VERIFIED":"WRITE|NOT SAVED");
  }
  if(b && write && bleSavingEnabled){bleCloseWriteWindow();bleReply("LOCK|CLOSED");}
  cmdApproved=false;
}
void bleProcessCommand(){
  if(!bleCommandLen)return;
  bleCommand[bleCommandLen]=0;bleCommandLen=0;runCommand(bleCommand,true);
}

void blePoll() {
  const uint32_t now=millis();
  const bool connected=Bluefruit.connected();
  if (connected!=bleWasConnected) {
    clearSession(true);bleWasConnected=connected;
    bleMsgReadIndex=-1;
    bleMsgLastStatusAt=0;
    bleTxLen=bleTxOffset=0;bleCommandLen=0;
    bleCfgReadIndex=-1;bleCloseWriteWindow();
    bleLastChunkMs=now;bleLastReportMs=now;
    consoleOut.println(connected?"[BLE] CONNECTED":"[BLE] DISCONNECTED");
  }
  // No PIN or countdown; write switch resets OFF at disconnect and after save.
  unsigned budget=96;
  while (budget-- && ta1fmBleUart.available()) {
    char ch=(char)ta1fmBleUart.read();
    if(!connected)continue;
    if(dropBle){if(ch=='\r'||ch=='\n')dropBle=false;continue;}
    if (ch=='\r'||ch=='\n')bleProcessCommand();
    else if (ch>=32&&ch<=126) {
      if (bleCommandLen<sizeof(bleCommand)-1) {
        bleCommand[bleCommandLen++]=ch;bleCommandLastByteMs=millis();
      } else {dropBle=true;bleCommandLen=0;bleReply("ERR|COMMAND TOO LONG");}
    } else {dropBle=true;bleCommandLen=0;bleReply("ERR|BAD BYTE");}
  }
  if (bleCommandLen && (uint32_t)(millis()-bleCommandLastByteMs)>=BLE_COMMAND_IDLE_MS)
    {bleCommandLen=0;dropBle=true;bleReply("ERR|INCOMPLETE LINE");}
  if (connected&&ta1fmBleUart.notifyEnabled()) {
    if (bleCfgReadIndex>=0 && bleTxOffset==bleTxLen)bleCfgSendNext();
    if (bleCfgReadIndex<0 && bleTxOffset==bleTxLen)bleMessageSendInboxNext();
    if (!bkActive && bleCfgReadIndex<0 && bleMsgReadIndex<0 && !resetAt &&
        bleTxOffset==bleTxLen &&
        (uint32_t)(now-bleMsgLastStatusAt)>=4000UL) {
      bleMsgLastStatusAt=now;
      bleMessageStatus(); // refresh WAIT_ACK / ACK_RECEIVED / ACK_TIMEOUT
    }
    if(!bkActive && !resetAt && !bleTxLen && bleCfgReadIndex<0 && bleMsgReadIndex<0 && !bleDraftValid &&
        (uint32_t)(now-bleLastReportMs)>=10000UL) {
      bleLastReportMs=now;bleSendStatus();
    }
    if(!bkActive && logBle && logPending[0] && !bleTxLen && !bleCommandLen &&
       bleCfgReadIndex<0 && bleMsgReadIndex<0 && !bleDraftValid && !ta1fmPresetDraftActive){
      if(bleQueueLine(logPending))logPending[0]=0;
    }
    if (bleTxOffset<bleTxLen && (uint32_t)(now-bleLastChunkMs)>=BLE_TX_PACE_MS) {
      const size_t remain=bleTxLen-bleTxOffset;
      const size_t n=remain<BLE_TX_CHUNK_BYTES?remain:BLE_TX_CHUNK_BYTES;
      bleLastChunkMs=now;
      const size_t sent=ta1fmBleUart.tryWrite((const uint8_t*)bleTxQueue+bleTxOffset,n);
      if (sent && sent<=n) {
        bleTxOffset+=(uint16_t)sent;bleLastChunkMs=now;
        if (bleTxOffset>=bleTxLen)bleTxLen=bleTxOffset=0;
      }
    }
  }
  if (bleDfuArmedUntil && (int32_t)(millis()-bleDfuArmedUntil)>=0) bleDfuArmedUntil=0;
  // Let the BLE UART notification leave the transmit queue first.
  if (bleDfuRebootAt && (int32_t)(millis()-bleDfuRebootAt)>=0) {
    consoleOut.println("[DFU] Entering AdaDFU (BLE OTA bootloader)");
    Serial.flush();
    enterOTADfu();
  }
  if(!bleEnabled && bleOffPendingAt && (int32_t)(millis()-bleOffPendingAt)>=0 &&
     (!bleTxLen || millis()-bleOffPendingAt>3000UL)){
    bleOffPendingAt=0;
    Bluefruit.Advertising.restartOnDisconnect(false);
    if(Bluefruit.connected())Bluefruit.disconnect(Bluefruit.connHandle());
    Bluefruit.Advertising.stop();
    consoleOut.println("[BLE] OFF, connection closed");
  }
}

// --- V1.1.3 GNSS TEST: diagnostics and model-guarded GNSS configuration ---
// Unknown/NEO/other NMEA receivers: no vendor-specific CONFIG writes.
static bool ta1fmGnssManualSelected = false;
static bool ta1fmIsAtgm336h = false;
static int ta1fmCasStep(const char *name,uint8_t cls,uint8_t id,const uint8_t *p,uint8_t len);

// GNSS diagnostic: passive NMEA observer, never changes receiver settings on its own.
static char ta1fmDiagLine[130];
static uint8_t ta1fmDiagLen=0;
static uint32_t ta1fmDiagChars=0,ta1fmDiagGood=0,ta1fmDiagBad=0;
static uint32_t ta1fmDiagGgaMs=0,ta1fmDiagGsvMs=0,ta1fmDiagRmcMs=0;
static int ta1fmDiagGgaUsed=-1,ta1fmDiagGgaQuality=-1,ta1fmDiagGsvSeen=-1,ta1fmDiagGsaFix=-1;
static unsigned ta1fmDiagGsvStrong=0,ta1fmDiagGsvReports=0;
static char ta1fmDiagLastGga[130]="(none)",ta1fmDiagLastGsv[130]="(none)";

static int ta1fmDiagFieldInt(const char *sentence, uint8_t field) {
  uint8_t f=0;
  const char *p=sentence;
  while(*p && f<field) {if(*p++==',') f++;}
  if(f!=field || !*p || *p==',' || *p=='*') return -1;
  return atoi(p);
}
static void ta1fmDiagCompletedLine(const char *line) {
  if(line[0]!='$') return;
  const char *star=strchr(line,'*');
  if(!star || strlen(star)!=3) { ta1fmDiagBad++; return; }
  uint8_t cs=0;
  for(const char *p=line+1;p<star;p++) cs^=(uint8_t)*p;
  const char *hex="0123456789ABCDEF";
  char a=hex[cs>>4],b=hex[cs&15];
  if(star[1]!=a || star[2]!=b) { ta1fmDiagBad++; return; }
  ta1fmDiagGood++;
  if(strlen(line)<6) return;
  const char *type=line+3;
  if(!strncmp(type,"GGA",3)) {
    ta1fmDiagGgaQuality=ta1fmDiagFieldInt(line,6);
    ta1fmDiagGgaUsed=ta1fmDiagFieldInt(line,7);
    ta1fmDiagGgaMs=millis();
    strncpy(ta1fmDiagLastGga,line,sizeof(ta1fmDiagLastGga)-1);
    ta1fmDiagLastGga[sizeof(ta1fmDiagLastGga)-1]=0;
  } else if(!strncmp(type,"GSV",3)) {
    int total=ta1fmDiagFieldInt(line,3);
    int page=ta1fmDiagFieldInt(line,2);
    if(total>=0 && page==1) {
      ta1fmDiagGsvSeen=total; ta1fmDiagGsvReports++;
    }
    ta1fmDiagGsvMs=millis();
    strncpy(ta1fmDiagLastGsv,line,sizeof(ta1fmDiagLastGsv)-1);
    ta1fmDiagLastGsv[sizeof(ta1fmDiagLastGsv)-1]=0;
  } else if(!strncmp(type,"GSA",3)) {
    ta1fmDiagGsaFix=ta1fmDiagFieldInt(line,2);
  } else if(!strncmp(type,"RMC",3)) ta1fmDiagRmcMs=millis();
}
static void ta1fmDiagByte(uint8_t b) {
  ta1fmDiagChars++;
  if(b=='\n'||b=='\r') {
    if(ta1fmDiagLen) {
      ta1fmDiagLine[ta1fmDiagLen]=0;
      ta1fmDiagCompletedLine(ta1fmDiagLine);
      ta1fmDiagLen=0;
    }
  } else if(b=='$') {ta1fmDiagLen=0;ta1fmDiagLine[ta1fmDiagLen++]='$';}
  else if(b>=32 && b<=126 && ta1fmDiagLen && ta1fmDiagLen<sizeof(ta1fmDiagLine)-1)
    ta1fmDiagLine[ta1fmDiagLen++]=(char)b;
  else if(b<32 || ta1fmDiagLen>=sizeof(ta1fmDiagLine)-1) ta1fmDiagLen=0;
}
// V1.1.5 BETA: NMEA-only automatic baud detection.
// The receiver is NEVER reconfigured. Scanning is nonblocking; LoRa and BLE
// continue running, even when no GNSS UART is connected.
static const uint32_t TA1FM_GNSS_BAUDS[] = {9600,4800,19200,38400,57600,115200};
static const uint8_t TA1FM_GNSS_BAUD_COUNT = sizeof(TA1FM_GNSS_BAUDS)/sizeof(TA1FM_GNSS_BAUDS[0]);
static uint8_t ta1fmGnssBaudIndex = 0;
static bool ta1fmGnssLocked = false;
static uint32_t ta1fmGnssBaudStarted = 0, ta1fmGnssGoodBaseline = 0;
static uint32_t ta1fmGnssLastValidAt = 0;
static const uint32_t TA1FM_GNSS_BAUD_TRY_MS = 3500UL;
static const uint32_t TA1FM_GNSS_STALE_NMEA_MS = 25000UL;
static void ta1fmGnssSelectBaud(uint8_t index) {
  ta1fmGnssBaudIndex = index % TA1FM_GNSS_BAUD_COUNT;
  Serial1.end();
  Serial1.begin(TA1FM_GNSS_BAUDS[ta1fmGnssBaudIndex]);
  ta1fmDiagLen=0; // a partial sentence from another baud must not count
  ta1fmDiagGgaMs=0; ta1fmDiagGgaQuality=-1; ta1fmDiagRmcMs=0;
  ta1fmGnssGoodBaseline=ta1fmDiagGood;
  ta1fmGnssBaudStarted=millis();
  ta1fmGnssLocked=false;
  consoleOut.print("[GNSS AUTO] Trying ");consoleOut.print(TA1FM_GNSS_BAUDS[ta1fmGnssBaudIndex]);
  consoleOut.println(" baud (passive NMEA)");
}
static void pollProbe3(int ch);
static void ta1fmSendCas(uint8_t cls,uint8_t id,const uint8_t *payload,uint8_t len);
static void gsvByte3(uint8_t b){
  if(gsvPos==0 && b!=0xBA)return;
  if(gsvPos==1 && b!=0xCE){gsvPos=(b==0xBA);return;}
  gsvFrame[gsvPos++]=b;
  if(gsvPos!=sizeof(gsvFrame))return;
  gsvPos=0;
  if(gsvFrame[2]!=4||gsvFrame[3]||gsvFrame[4]!=5||gsvFrame[6]!=6||gsvFrame[7]!=1||gsvFrame[5]>1)return;
  gsvWait=false;replyTo(gsvBle,gsvFrame[5]?"RSP|GSV ACK":"RSP|GSV NACK");
}
static void ta1fmGnssPollUart() {
  while(Serial1.available()) {
    const uint8_t b=(uint8_t)Serial1.read();
    if(gsvWait)gsvByte3(b);
    if(pendingProbe)pollProbe3(b);
    else {gps.encode((char)b);ta1fmDiagByte(b);}
  }
  const uint32_t now=millis();
  if(gsvWait && now-gsvAt>=500){gsvWait=false;replyTo(gsvBle,"RSP|GSV NO ACK");}
  if(pendingProbe){pollProbe3(-1);return;}
  if(ta1fmGnssLocked) {
    if(ta1fmDiagGood!=ta1fmGnssGoodBaseline) {
      ta1fmGnssGoodBaseline=ta1fmDiagGood;
      ta1fmGnssLastValidAt=now;
    }
    if((uint32_t)(now-ta1fmGnssLastValidAt)>=TA1FM_GNSS_STALE_NMEA_MS) {
      consoleOut.println("[GNSS AUTO] NMEA stream lost, rescan; FIX loss alone does NOT rescan");
      ta1fmGnssSelectBaud(ta1fmGnssBaudIndex);
    }
  } else {
    if((uint32_t)(ta1fmDiagGood-ta1fmGnssGoodBaseline)>=2UL) {
      ta1fmGnssLocked=true;
      ta1fmGnssGoodBaseline=ta1fmDiagGood;
      ta1fmGnssLastValidAt=now;
      consoleOut.print("[GNSS AUTO] LOCKED ");consoleOut.print(TA1FM_GNSS_BAUDS[ta1fmGnssBaudIndex]);
      consoleOut.println(" baud, valid checksum NMEA x2");
    } else if((uint32_t)(now-ta1fmGnssBaudStarted)>=TA1FM_GNSS_BAUD_TRY_MS) {
      ta1fmGnssSelectBaud((uint8_t)(ta1fmGnssBaudIndex+1));
    }
  }
}
static bool ta1fmGnssQualityOK() {
  if(!ta1fmGnssLocked) return false;
  // Do not accept old cached TinyGPS location from a previous baud.
  if(gps.location.age()>(uint32_t)(millis()-ta1fmGnssBaudStarted)) return false;
  // GNSS receiver may output RMC-only; when GGA exists, refuse stale/DR fix.
  if(ta1fmDiagGgaMs) {
    if((uint32_t)(millis()-ta1fmDiagGgaMs)>=10000UL) return false;
    if(ta1fmDiagGgaQuality<1 || ta1fmDiagGgaQuality>5) return false;
  }
  return true;
}
static void ta1fmGnssPrintBaud() {
  consoleOut.print("[GNSS AUTO] current=");consoleOut.print(TA1FM_GNSS_BAUDS[ta1fmGnssBaudIndex]);
  consoleOut.print(" locked=");consoleOut.print(ta1fmGnssLocked?"YES":"NO");
  consoleOut.print(" ageMs=");consoleOut.println(ta1fmGnssLocked ? millis()-ta1fmGnssLastValidAt : 0);
}
static void ta1fmDiagReport() {
  consoleOut.println("[GNSS DEBUG] Passive NMEA diagnostics");
  ta1fmGnssPrintBaud();
  consoleOut.print("[GNSS DEBUG] Observed bytes=");consoleOut.print(ta1fmDiagChars);
  consoleOut.print(" valid sentences=");consoleOut.print(ta1fmDiagGood);
  consoleOut.print(" checksum/format errors=");consoleOut.println(ta1fmDiagBad);
  consoleOut.print("[GNSS DEBUG] GGA fix quality=");consoleOut.print(ta1fmDiagGgaQuality);
  consoleOut.print(" used=");consoleOut.print(ta1fmDiagGgaUsed);
  consoleOut.print(" ageMs=");consoleOut.println(ta1fmDiagGgaMs?millis()-ta1fmDiagGgaMs:0);
  consoleOut.print("[GNSS DEBUG] GSA fix type=");consoleOut.println(ta1fmDiagGsaFix);
  consoleOut.print("[GNSS DEBUG] GSV satellites in last talker sentence=");
  consoleOut.print(ta1fmDiagGsvSeen);
  consoleOut.print(" GSV first-pages=");consoleOut.print(ta1fmDiagGsvReports);
  consoleOut.print(" ageMs=");consoleOut.println(ta1fmDiagGsvMs?millis()-ta1fmDiagGsvMs:0);
  consoleOut.println("[GNSS DEBUG] NOTE: GSV per talker; NOT the summed total across GNSS constellations.");
  consoleOut.print("[GNSS DEBUG] RMC ageMs=");consoleOut.println(ta1fmDiagRmcMs?millis()-ta1fmDiagRmcMs:0);
  consoleOut.print("[GNSS DEBUG] TinyGPS chars=");consoleOut.print(gps.charsProcessed());
  consoleOut.print(" passed=");consoleOut.print(gps.passedChecksum());
  consoleOut.print(" failed=");consoleOut.println(gps.failedChecksum());
  consoleOut.print("[GNSS RAW GGA] ");consoleOut.println(ta1fmDiagLastGga);
  consoleOut.print("[GNSS RAW GSV] ");consoleOut.println(ta1fmDiagLastGsv);
  if(!ta1fmDiagGsvMs) consoleOut.println("[GNSS DEBUG] GSV absent; receiver may have output disabled.");
}
static void ta1fmDiagEnableGsv() {
  if(!ta1fmGnssManualSelected && !ta1fmIsAtgm336h) {
    consoleOut.println("[GNSS DEBUG] GSV enable refused: confirm module via 'gnss model atgm336h' first.");
    return;
  }
  static const uint8_t gsv[4]={0x4E,0x03,0x01,0x00};
  consoleOut.println("[GNSS DEBUG] Enabling GSV output for confirmed/manually selected CAS receiver...");
  gsvWait=true;gsvBle=remoteCommand;gsvPos=0;gsvAt=millis();
  ta1fmSendCas(0x06,0x01,gsv,sizeof(gsv));
}
static bool ta1fmGnssConfigured = false;
static bool ta1fmGnssNavAck = false;
static uint32_t ta1fmGnssBytes = 0;
static uint32_t ta1fmGnssSentences = 0;
static uint32_t ta1fmGnssTxt = 0;
static char ta1fmGnssIdentity[85] = "UNKNOWN";

static void ta1fmGnssStatus() {
  consoleOut.print("[GNSS] Model: "); consoleOut.println(ta1fmGnssIdentity);
  ta1fmGnssPrintBaud();
  consoleOut.print("[GNSS] Manual ATGM selected: "); consoleOut.println(ta1fmGnssManualSelected ? "YES (RAM only)" : "NO");
  consoleOut.print("[GNSS] NMEA bytes seen during probe: "); consoleOut.println(ta1fmGnssBytes);
  consoleOut.print("[GNSS] Complete NMEA lines: "); consoleOut.println(ta1fmGnssSentences);
  consoleOut.print("[GNSS] Identity/TXT lines: "); consoleOut.println(ta1fmGnssTxt);
  consoleOut.print("[GNSS] Fix: "); consoleOut.println(gpsFix() ? "YES" : "NO");
  consoleOut.print("[GNSS] Satellites (GGA used): ");
  if (gps.satellites.isValid()) consoleOut.println(gps.satellites.value());
  else consoleOut.println("UNKNOWN");
  consoleOut.print("[GNSS] HDOP: ");
  if (gps.hdop.isValid()) consoleOut.println(gps.hdop.hdop(), 2);
  else consoleOut.println("UNKNOWN");
  consoleOut.print("[GNSS] ATGM336H configuration: ");
  consoleOut.println(ta1fmGnssConfigured ? "SENT (see ACK results)" : "SKIPPED");
  consoleOut.print("[GNSS] CAS NAVX acknowledged: "); consoleOut.println(ta1fmGnssNavAck ? "YES" : "NO");
}

static void ta1fmGnssConsume(char ch, char *line, uint8_t *used, bool *identified) {
  gps.encode(ch);
  ta1fmDiagByte((uint8_t)ch);
  ta1fmGnssBytes++;
  if (ch=='\n' || ch=='\r') {
    if (*used == 0) return;
    line[*used]='\0';
    (*used)=0;
    if (line[0]!='$') return;
    ta1fmGnssSentences++;
    if (strstr(line, "TXT") || strstr(line, "ATGM")) {
      ta1fmGnssTxt++;
      consoleOut.print("[GNSS RAW] "); consoleOut.println(line);
      if (strstr(line,"HW=ATGM336H") || strstr(line,"HW=ATGM332D")) {
        strncpy(ta1fmGnssIdentity, "ATGM336H/ATGM332D (CAS family)", sizeof(ta1fmGnssIdentity)-1);
        ta1fmGnssIdentity[sizeof(ta1fmGnssIdentity)-1]=0;
        *identified=true;
      }
    }
  } else if ((uint8_t)*used < 126 && ch>=32 && ch<=126) {
    line[(*used)++]=ch;
  } else if (ch=='$') {
    (*used)=0;
    line[(*used)++]=ch;
  } else {
    (*used)=0;
  }
}

static void ta1fmSendCas(uint8_t cls, uint8_t id, const uint8_t *payload, uint8_t len) {
  if (len > 48 || (len % 4)) return;
  uint8_t pkt[64]={0xBA,0xCE};
  pkt[2]=len; pkt[4]=cls; pkt[5]=id;
  uint32_t sum=((uint32_t)id<<24)+((uint32_t)cls<<16)+len;
  for(uint8_t i=0;i<len;i++) pkt[6+i]=payload[i];
  for(uint8_t i=0;i<len;i+=4)
    sum+=(uint32_t)payload[i] | ((uint32_t)payload[i+1]<<8) |
         ((uint32_t)payload[i+2]<<16) | ((uint32_t)payload[i+3]<<24);
  for(uint8_t i=0;i<4;i++) pkt[6+len+i]=(uint8_t)(sum>>(8*i));
  Serial1.write(pkt,len+10);
}

// Read incoming GNSS traffic while checking CAS ACK/NACK. We do not block indefinitely.
static int ta1fmCasAck(uint8_t cls,uint8_t id,uint32_t timeout) {
  uint8_t frame[14]={0};
  uint8_t pos=0;
  bool identified=false;
  char line[128]={0};
  uint8_t used=0;
  const uint32_t start=millis();
  while(millis()-start<timeout) {
    while(Serial1.available()) {
      uint8_t b=(uint8_t)Serial1.read();
      // NMEA text is still handed to TinyGPS++; binary frames are ignored by it.
      if (b<128) ta1fmGnssConsume((char)b,line,&used,&identified);
      if (pos==0) { if(b==0xBA) frame[pos++]=b; continue; }
      if (pos==1) { if(b==0xCE) frame[pos++]=b; else pos=(b==0xBA)?1:0; continue; }
      frame[pos++]=b;
      if(pos==14) {
        if(frame[2]==4 && frame[3]==0 && frame[4]==5 &&
            frame[6]==cls && frame[7]==id) {
          if(frame[5]==1) return 1;
          if(frame[5]==0) return -1;
        }
        pos=0;
      }
    }
    delay(1);
  }
  return 0;
}


static int ta1fmCasStep(const char *name,uint8_t cls,uint8_t id,const uint8_t *p,uint8_t len) {
  ta1fmSendCas(cls,id,p,len);
  int result=ta1fmCasAck(cls,id,500);
  consoleOut.print("[GNSS CAS] "); consoleOut.print(name); consoleOut.print(": ");
  consoleOut.println(result==1 ? "ACK" : result==-1 ? "NACK" : "NO ACK");
  return result;
}

// Called only after ATGM hardware identity or an explicit USB-only manual selection.
// No change is written into our firmware config/flash.
static void ta1fmApplyAtgm336hConfig() {
  // CAS CFG-NAVX from Meshtastic CAS receiver definitions (44 bytes).
  static const uint8_t navx[44] = {
    0x03,0x01,0x00,0x00,0x03,0x03,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x07,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00
  };
  static const uint8_t rate[4]={0xE8,0x03,0x00,0x00};
  static const uint8_t rmc[4]={0x4E,0x04,0x01,0x00};
  static const uint8_t gga[4]={0x4E,0x00,0x01,0x00};
  ta1fmGnssConfigured=false;
  ta1fmGnssNavAck=false;
  int navResult=ta1fmCasStep("NAVX GPS+BDS+GLO",0x06,0x07,navx,sizeof(navx));
  if (navResult != 1) {
    consoleOut.println("[GNSS TEST] NAVX unconfirmed: stop; no further configuration sent.");
    ta1fmGnssStatus();
    return;
  }
  ta1fmGnssNavAck=true;
  int rateResult=ta1fmCasStep("RATE 1Hz",0x06,0x04,rate,sizeof(rate));
  int rmcResult=ta1fmCasStep("NMEA RMC",0x06,0x01,rmc,sizeof(rmc));
  int ggaResult=ta1fmCasStep("NMEA GGA",0x06,0x01,gga,sizeof(gga));
  ta1fmGnssConfigured=(rateResult==1 && rmcResult==1 && ggaResult==1);
  consoleOut.println(ta1fmGnssConfigured ? "[GNSS TEST] All CAS steps acknowledged" :
                                    "[GNSS TEST] Some CAS steps NOT acknowledged");
  ta1fmGnssStatus();
}

static void ta1fmGnssManualAtgm336h() {
  consoleOut.println("[GNSS TEST] MANUAL ATGM336H selected by USB; physical module must be ATGM336H/AT6558.");
  consoleOut.println("[GNSS TEST] This selection is temporary; no receiver save/reset command sent.");
  ta1fmGnssManualSelected=true;
  strncpy(ta1fmGnssIdentity,"ATGM336H (MANUAL / NOT AUTO VERIFIED)",sizeof(ta1fmGnssIdentity)-1);
  ta1fmGnssIdentity[sizeof(ta1fmGnssIdentity)-1]=0;
  ta1fmApplyAtgm336hConfig();
}

static char probeBuf[128];
static uint8_t probeUsed=0,probeTries=0;
static uint32_t probeAt=0;
static void ta1fmProbeAtgm336h(){
  probeBle=remoteCommand;pendingProbe=true;probeUsed=0;probeTries=1;
  ta1fmGnssBytes=ta1fmGnssSentences=ta1fmGnssTxt=0;
  Serial1.print("$PCAS06,1*1A\r\n");probeAt=millis();
  consoleOut.println("[GNSS TEST] Model probe started");
}
static void pollProbe3(int ch){
  bool found=false;
  if(ch>=0)ta1fmGnssConsume((char)ch,probeBuf,&probeUsed,&found);
  if(!found && millis()-probeAt<1600)return;
  if(!found && probeTries<3){
    probeTries++;probeAt=millis();Serial1.print("$PCAS06,1*1A\r\n");return;
  }
  pendingProbe=false;
  if(found)ta1fmIsAtgm336h=true;
  remoteCommand=probeBle;usbCommand=!probeBle;
  consoleOut.println(found?"[GNSS TEST] ATGM family confirmed (IDENTITY ONLY; no auto config)":"[GNSS TEST] ATGM336H NOT confirmed; generic NMEA unchanged");
  ta1fmGnssStatus();consoleOut.finish();remoteCommand=usbCommand=false;
}

void setup() {
  rfBootAt=millis();
  Serial.begin(115200);
  delay(700);
  consoleOut.print("\n");consoleOut.print(FW_NAME);consoleOut.print(" ");consoleOut.print(FW_VERSION_FULL);consoleOut.println(" BLE DFU");
  consoleOut.println("AUTO: first saved callsign enables TX; a off preserves user choice.");

  pinMode(BTN_PIN, INPUT_PULLUP);
  // Boot-only recovery: if button is already held as device powers up,
  // hold it continuously for 3 seconds to toggle the display type.
  // A normal long press after boot remains 1.2 seconds.
  const bool bootHeld = digitalRead(BTN_PIN) == LOW;
  bool recoveryRequested = false;
  if (bootHeld) {
    uint32_t started = millis();
    while (digitalRead(BTN_PIN) == LOW && millis() - started < BOOT_RECOVERY_MS) {
      delay(5);
    }
    recoveryRequested = (digitalRead(BTN_PIN) == LOW && millis() - started >= BOOT_RECOVERY_MS);
  }
  // Mark boot-time press as handled: it must not open menus on release.
  buttonRaw = buttonStable = digitalRead(BTN_PIN);
  buttonChangedAt = millis();
  longHandled = bootHeld;
  pressBeganAt = millis();

  // Buzzer MUST NOT be driven until saved pin and whitelist are loaded.
  pinMode(GPS_PWR_PIN, OUTPUT);
  digitalWrite(GPS_PWR_PIN, GPS_PWR_ACTIVE_LEVEL);
  Serial1.begin(GPS_BAUD); // initial default; ta1fmGnssPollUart() confirms NMEA checksum

  Wire.begin(); // Kart varyanti: SDA=P1.04 / SCL=P0.11
  Wire.setClock(100000);
  analogReadResolution(12);
  analogReference(AR_INTERNAL_3_0);
  pinMode(VBAT_PIN, INPUT);
  delay(120);

  // Capture actual compiled defaults before loading either user slot.
  directSnapshot(factoryCfg);
  ta1fmPresetSnapshot(factoryPreset,1);
  loadConfig();
  ta1fmBuzzerInit();
  consoleOut.print("[BUZZER] Configured GPIO=");consoleOut.print((int)ta1fmBuzzerGPIO);
  consoleOut.print(" enabled=");consoleOut.print(ta1fmBuzzerEnabled?"YES":"NO");
  consoleOut.print(" OLED wake=");consoleOut.print(ta1fmOledMessageWake?"YES":"NO");
  consoleOut.print(" seconds=");consoleOut.println(ta1fmOledMessageSeconds);
  consoleOut.println("[APRS MSG] RAM ONLY, max 3; no persistent message storage");
  resetAutoTimers();
  if (recoveryRequested) {
    oledType = (oledType == 1) ? 2 : 1;
    consoleOut.println("Boot rescue: display driver toggled");
  }
  readBattery();
  oledAutoDetectOnNextInit = !recoveryRequested;
  initOled(oledType);
  // Intro is short; GPS keeps buffering in UART during LoRa startup.
  showIntro();
  const uint32_t introStarted = millis();
  probeBme();
  readBme();
  initLora();
  consoleOut.println("[GNSS AUTO] No automatic model probe or receiver configuration");
  ta1fmGnssBaudIndex=0;
  ta1fmGnssBaudStarted=millis();
  ta1fmGnssGoodBaseline=ta1fmDiagGood;
  while (millis() - introStarted < 3000UL) {
    ta1fmGnssPollUart();
    pollLora();
    delay(2);
  }
  bkRadio=loraInitialized?loraChip:0;
  bkDisplay=oledReady?oledType:0;
  bleStart();
  // First boot already saves the selected OLED driver. Never save twice.
  if (!configStorageOK) {
    ta1fmFirstBootAutoInit();
    if (recoveryRequested) {
      consoleOut.println(configStorageOK ? "[RECOVERY] First boot settings verified"
                                     : "[RECOVERY] First boot save FAILED");
    }
  } else if (recoveryRequested) {
    const bool saved = saveConfig();
    consoleOut.println(saved ? "[RECOVERY] OLED driver verified in flash"
                         : "[RECOVERY] OLED save FAILED - not verified");
  }
  oledLastWakeAt = millis();
  drawOled();
  consoleOut.print("USB: UNIVERSAL ");consoleOut.print(FW_VERSION_FULL);consoleOut.println(" | preset? | notify? | notify save GPIO ON OLED SECS | buzzer test | telem? | msg list | p");
}

void loop() {
  if(resetAt){
    blePoll();
    if((int32_t)(millis()-resetAt)>=0)NVIC_SystemReset();
    delay(1);return;
  }
  gatePoll();
  // Her dongude GPS verilerini bosalt; menu GPS'i durdurmaz.
  ta1fmGnssPollUart();
  pollButton();
  if (ta1fmOledDfuRebootAt &&
      (int32_t)(millis() - ta1fmOledDfuRebootAt) >= 0) {
    ta1fmOledDfuRebootAt=0;
    consoleOut.println("[DFU OLED] Entering AdaDFU (physical menu)");
    Serial.flush();
    enterOTADfu(); // Same core entry function as the proven USB/BLE DFU paths.
  }
  pollLora();
  ta1fmBuzzerPoll();
  pollRadioRecovery(!resetAt && !usbArm && !bleDfuArmedUntil && !bkActive && !bleDraftValid && !ta1fmPresetDraftActive && !bleDfuRebootAt && !ta1fmOledDfuRebootAt && page!=PAGE_OLED_CONFIRM);
  pollDigi();
  pollFixedDigiBeacon();
  ta1fmPollAutoAck(); // ACK of incoming RF packets has first priority
  ta1fmPollMessageTx(); // outgoing ID/ACK/retry, before regular AUTO
  ta1fmTelemPollDefinitions(); // manual meta packets, obey shared TX guard
  if(!ta1fmHasPendingAutoAck() && !ta1fmMsgTxIsQueued()) pollAutoBeacon();
  blePoll();
  if(resetAt)return;
  const uint32_t now = millis();

  static bool discardUSB=false;
  static bool hadUsb=false;
  bool nowUsb=(bool)Serial;
  if(hadUsb&&!nowUsb){clearSession(false);usbLineLen=0;discardUSB=false;}
  hadUsb=nowUsb;
  unsigned usbBudget=96;
  while (usbBudget-- && Serial.available()) {
    char ch = (char)Serial.read();
    if(discardUSB){if(ch=='\r'||ch=='\n')discardUSB=false;continue;}
    if (ch == '\r' || ch == '\n') {
      if (usbLineLen) {
        usbLine[usbLineLen] = 0;
        runCommand(usbLine,false);
        if(resetAt){usbLineLen=0;return;}
        usbLineLen = 0;
      }
    } else if (ch>=32 && ch<=126 && usbLineLen < sizeof(usbLine) - 1) {
      usbLine[usbLineLen++] = ch;
    } else {
      usbLineLen = 0; discardUSB=true;
      consoleOut.println("[USB] Command too long");
    }
  }

  if (page == PAGE_OLED_CONFIRM && now - oledConfirmStarted >= oledConfirmWindowMs) {
    initOled(previousOledType);
    pendingOledType = previousOledType;
    returnToMenu();
    oledPreviewFromUsb = false;
    consoleOut.println("[OLED] ONIZLEME SURESI DOLDU; eski surucuye donuldu");
    oledUsbReport();
  }
  if (page != PAGE_MAIN && page != PAGE_OLED_CONFIRM && now - lastUserAction >= MENU_TIMEOUT_MS) {
    page = PAGE_MAIN;
    oledLastWakeAt = now;
  }
  if (now - lastBattery >= 5000) { lastBattery = now; readBattery(); }
  if (now - lastBme >= 3000) { lastBme = now; readBme(); }
  if (now - lastBmeProbe >= 30000) { lastBmeProbe = now; probeBme(); }
  ta1fmOledNoticePoll(now);
  pollOledStandby(now);
  if (now - lastDraw >= 500) { lastDraw = now; drawOled(); }
  const bool currentGpsFix=gpsFix();
  if(!gpsLogInitialized || currentGpsFix!=lastGpsFixLogged){
    gpsLogInitialized=true;
    lastGpsFixLogged=currentGpsFix;
    consoleOut.println(currentGpsFix ? "[GPS] FIX OK" : "[GPS] FIX WAIT/LOST");
  }
  if (now - lastLog >= 60000UL) {
    lastLog = now;
    consoleOut.print("GPS fix="); consoleOut.print(currentGpsFix);
    consoleOut.print("  uydu="); consoleOut.print(gps.satellites.isValid() ? gps.satellites.value() : 0);
    consoleOut.print("  PIL~"); consoleOut.print(batteryV, 2);
    consoleOut.print("V  BME="); consoleOut.print(bmeReady ? "VAR" : "YOK");
    if (bmeValuesOK) {
      consoleOut.print(" C="); consoleOut.print(tempC, 1);
      consoleOut.print(" RH="); consoleOut.print(humidity, 1);
      consoleOut.print(" hPa="); consoleOut.print(pressureHPa, 1);
    }
    consoleOut.println();
  }
}
