# TA1FM nRF52 Tracker — V1.3.2 BETA5.1
## USB ve BLE seri komut referansı

Kaynak: BETA5.1 firmware komut işleyicileri. Bu liste kaynak kod incelemesine dayanır; donanım üzerinde tüm komutlar test edilmemiştir.

### Kullanım ve güvenlik
USB seri monitöründe CR veya LF satır sonu kullanılabilir. Komut adları küçük harfle yazılır. Kalıcı değişikliklerde `confirm ` öneki gerekir. BLE üzerinden kalıcı yazmadan önce `cfg enable on` gönderilir; izin süreli olup yazma sonrasında kapanabilir. USB yapılandırma işlemleri (cfg begin/set/save) ve aşamalı DFU için de kayıt izni açılır. `confirm c TA1FM-6` çağrı işaretini kaydeder; `c?` gösterir. `WRITE|VERIFIED` doğrulanmış yazma anlamına gelir. Diğer protokol komutlarının kendi ACK yanıtları vardır. `|` seçenek ayırıcıdır, gönderilmez. CALL, TEXT, NUM gibi yer tutucular gerçek değerlerle değiştirilir.

### Bilgi ve teşhis (USB/BLE)
| Komut | İşlev |
|---|---|
| `help` | USB'de tam liste; BLE'de yönlendirme |
| `p`, `?` | Durum ve yardım; BLE çıktısı bağlantı tamponuyla sınırlı olabilir |
| `ping`, `info`, `version?`, `live?` | Bağlantı, cihaz, sürüm ve canlı durum |
| `c?` | Çağrı işareti Göster |
| `radio?`, `r`, `chip?`, `power?` | RF sayaçları, RX durumu, çip ve güç |
| `b`, `g` | BME280 ve GPS durumu |
| `battery?`, `battery factor?` | Pil ve kalibrasyon |
| `flash?`, `cfg?` | Flash ve yapılandırma bilgileri |
| `gnss?`, `gnss baud?`, `gnss debug`, `gnss probe` | GNSS teşhis ve sorgulama |
| `gnss gsv on` | GSV teşhisi (BLE izin gerektirir) |
| `logs?`, `logs on`, `logs off` | BLE log akışı; USB logları açık kalır |

### Kalıcı ayarlar (USB/BLE)
Aşağıdaki komutlarda onay öneki açıkça gösterilmiştir.

| Komut | İşlev |
|---|---|
| `confirm c CALLSIGN` | Çağrı ve SSID Kaydeder |
| `confirm a on` / `confirm a off` | Otomatik beacon |
| `confirm f smart` / `confirm f fixed` | Konum modu |
| `confirm i 1/3/5/10/15` | Sabit konum aralığı, dakika; tek değer girilir |
| `confirm k 1/3/5` | Park bekleme süresi, dakika |
| `confirm x off/15/30/60` | WX aralığı, dakika |
| `confirm z off/15/30/60` | Status aralığı, dakika |
| `confirm j off/each/15/30/60` | Comment aralığı |
| `confirm smart 600,90,45,30,20,15` | Altı SmartBeacon aralığı, saniye |
| `smart?` | SmartBeacon ayarları |
| `confirm motion on/off` | İlk hareket beacon seçimi |
| `confirm batt on/off` | Beacon pil voltajı |
| `confirm comment TEXT`, `confirm status TEXT` | Metin ayarları |
| `comment?`, `status?` | Metin sorgusu |
| `confirm symbol />`, `confirm parksymbol /P` | Hareket ve park sembolleri (iki karakter) |
| `confirm s car/walker/house` | Hazır sembol |
| `confirm power 1..22` | TX gücü dBm; tek değer |
| `confirm chip sx1262/sx1268` | Çip seçimi; yeniden başlatma gerekir |
| `confirm battery factor 1.73` | Kalibrasyon (1.0–5.0) |
| `confirm u` | UTC / UTC+3 geçişi |
| `confirm ble on/off`, `ble?` | BLE ayarı ve durum |
| `confirm mode tracker/digi`, `mode?`, `digi?` | Çalışma modu ve Digi bilgileri |
| `confirm digi lat NUM`, `confirm digi lon NUM` | Sabit Digi koordinatları |
| `confirm digi beacon 10/15/30/60` | Digi beacon dakika |
| `confirm digi path 1/2` | Digi path seçimi |

### OLED
`oled?`, `oled wake`, `oled sh1106`, `oled ssd1306`, `confirm oled confirm`, `oled cancel`, `confirm sleep 0..6` (tek değer). Önce sürücüyü önizle, görüntü doğruysa onayla. BLE önizlemesi izin gerektirir.

### RF gönderim ve mesajlaşma
`t` konum, `w` WX, `v` status gönderir (uygun çalışma koşulları gerekir).

- `msg send CALL TEXT`, `msg send2 CALL TEXT`, `msg send3 CALL TEXT`: mesaj ve deneme sayısı.
- `msg status`, `msg inbox`, `msg live`, `msg hello`, `msg cancel`: durum, gelen kutusu, canlı bilgi, protokol ve iptal.
- `msg?`, `msg list`, `msg clear`, `msg flash?`: yardım, RAM gelen kutusu, temizleme ve saklama bilgisi.
- `msg preview CALL TEXT`, `msg preview`, `msg send`: eski önizleme/kullanım yolları; hedef ve metinli send biçimi tercih edilir.
- `testmsg`, `testmsg CALL TEXT`, `msg testack CALL ID`: yerel test/simülasyon; gerçek RF teslim onayı değildir. BLE testleri izin gerektirir.

### Bildirim ve telemetri
- `notify?`, `confirm notify save GPIO ON OLED SECS`: kalıcı bildirim. GPIO -1/6/8/33/34/39; ON ve OLED 0/1; SECS 15/30/60. GPIO -1 ile buzzer etkinleştirilemez.
- `buzzer?`, `buzzer on`, `buzzer off`, `buzzer test`: çalışma anı ayarları.
- `telem?`, `telem on`, `telem off`, `telem defs`, `telem cancel`: RAM telemetri kontrolü ve tanım paketleri.

### Panel protokolleri (USB/BLE)
- `cfg lock?`, `cfg lock`, `cfg enable on`, `cfg enable off`, `cfg begin`, `set KEY VALUE`, `confirm cfg save`, `cfg cancel`.
- set anahtarları: bleEnabled, stationMode, digiBeaconMin, digiPath, digiLat, digiLon, callsign, auto, positionMode, fixedMin, parkSymbol, chip, symbol, wx, statusMin, commentMin, parkMin, comment, status, txPower, smart, smartMotion, beaconBattery, oledSleep, oledDriver. chip değerleri bu protokolde SX1262/SX1268 şeklinde büyük harflidir.
- `preset?`, `preset get 0..3`, `preset begin CALL LEN`, `preset part INDEX CHUNK`, `confirm preset commit`, `preset cancel`: hazır mesaj işlem protokolü.
- `bk4 read`, `bk4 begin SEQ CRC`, `bk4 part OFFSET HEX`, `confirm bk4 save`, `bk4 cancel`: yedekleme/geri yükleme protokolü. Panel kullanımı önerilir; sıra, CRC ve parça doğrulaması gerekir.

### Sistem
- `confirm reboot`: yeniden başlatma.
- `confirm factory reset`: fabrika ayarlarına dönüş; mevcut ayarları siler.
- `dfu arm`, `dfu cancel`, `confirm dfu go`: aşamalı DFU; önce `cfg enable on`, ardından arm, 15 saniye içinde onay.
- Yalnız USB: `confirm dfu`, `confirm flash init`, `gnss model atgm336h`. Flash init ve GNSS manuel yapılandırma rutin kullanım için değildir.

### RF kurtarma
`radio?` alanları: READY, TX_OK, TX_ERR, LAST_ERR, STREAK, RX_RETRY, REINIT, REINIT_OK, UNVERIFIED, SUPPRESSED. Sayaçlar RAM'dedir, resetle sıfırlanır. Üç ardışık TX hatası veya RX kurtarma başarısızlıkları radyo yeniden başlatmayı tetikleyebilir. Sistem reseti son çaredir; en az 10 dakika çalışma ve o açılışta başarılı TX koşulları aranır. İlk hatanın nedeni henüz doğrulanmamıştır.
