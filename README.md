# TA1FM nrf52 Tracker — USB + BLUETOOTH Kontrol Paneli

## ✅ Güncel kararlı sürüm: V1.3.2 STABLE — 25 Aralık 2026

**[🌐 Güncel USB/BLUETOOTH Kontrol Panelini Aç](https://ta1fm.github.io/TA1FM-nrf52-Aprs-Tracker-Configurator/)**

**[📦 V1.3.2 STABLE Release — İndir](https://github.com/TA1FM/nRF52-Lora-Aprs-Tracker-Digi/releases/tag/v1.3.2)** · [Sürüm notları](https://github.com/TA1FM/nRF52-Lora-Aprs-Tracker-Digi/tree/main/TA1FM_V1.3.2_STABLE) · [Firmware Deposu](https://github.com/TA1FM/nRF52-Lora-Aprs-Tracker-Digi)

Yeni panel V1.3.2 STABLE ve BETA6 ile BLE PIN eşleştirmesi ve FRAME1 veri bütünlüğü protokolünü destekler. Park sembolü overlay, BK4 JSON yedekleme, BME280/BMP280 desteği ve diğer ayarlar korunur.

Önceki firmware için [V1.3.2 BETA5.3 arşiv panelini](https://ta1fm.github.io/TA1FM-nrf52-Aprs-Tracker-Configurator/BETA/TA1FM_Tracker_Control_Panel_v1.3.2_BETA5.3.html) kullanın.

## Panel Özellikleri

- **Tek USB/BLE bağlantısı:** Sekmeler arasında bağlantı korunur.
- **Durum / Sistem:** GPS, LoRa, BLE, pil, sayaçlar ve cihaz durumu.
- **APRS / GPS / Radyo:** SMART/FIXED beacon, Tracker/DIGI, sembol, SX1262/SX1268 ve RF ayarları.
- **Mesajlar:** Gönderim ve ACK durumu, gelen kutusu, hazır mesajlar ve tarayıcı oturumu boyunca gönderim geçmişi.
- **OLED / Bildirim:** Ekran, uyku, mesajla uyandırma ve isteğe bağlı buzzer.
- **Telemetri:** Pil ve isteğe bağlı BME280 / BMP280 ölçümleri; sensör yoksa pil telemetrisi korunur.
- **DFU:** Uyumlu cihazı BLE DFU moduna alma; firmware ZIP aktarımı **Nordic DFU uygulamasıyla** yapılır.
- **Ayarlar:** Okuma, kaydetme ve JSON ayar yedeği.

## Bağlantı

**USB:** Chrome/Edge'de paneli açın, Arduino Seri Monitör'ü kapatın, cihazın USB COM portuna bağlanın ve ayarları okuyun.

**BLE:** HTTPS üzerinden Web Bluetooth destekleyen tarayıcı kullanın. `nRF52_Lora_Tracker` cihazına bağlanın. Değişiklikleri kaydetmeden önce **Kaydetme Açık** iznini etkinleştirin. İlk eşleştirmede OLED/USB konsolundaki PIN'i işletim sisteminin eşleştirme penceresine girin (varsayılan 123456); PIN'i değiştirmeniz önerilir. PIN değişikliğinde Windows'ta eski cihaz eşleşmesini silmeniz gerekebilir.

**APRS mesaj geçmişi:** Cihazda yalnızca son 3 gelen mesaj RAM'de tutulur; güç kesilince silinir. Web panelinin gönderim geçmişi de tarayıcı oturumuyla sınırlıdır.

## Belgeler

- [Türkçe kurulum](https://github.com/TA1FM/nRF52-Lora-Aprs-Tracker-Digi/blob/main/KURULUM_TR.md)
- [Türkçe kullanım](https://github.com/TA1FM/nRF52-Lora-Aprs-Tracker-Digi/blob/main/KULLANIM_TR.md)
- [Türkçe seri konsol komutları](https://github.com/TA1FM/nRF52-Lora-Aprs-Tracker-Digi/blob/main/SERI_KONSOL_KOMUT_REHBERI_TR.md)
- [English installation](https://github.com/TA1FM/nRF52-Lora-Aprs-Tracker-Digi/blob/main/INSTALL_EN.md)
- [English user guide](https://github.com/TA1FM/nRF52-Lora-Aprs-Tracker-Digi/blob/main/USER_GUIDE_EN.md)

