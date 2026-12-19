# TA1FM nrf52 Tracker — USB + BLUETOOTH Kontrol Paneli

## ✅ Kararlı firmware: v1.3.1  (28 Kasım 2026)

## 🧪 Güncel panel: v1.3.2 BETA5.3 uyumluluk güncellemesi (19 Aralık 2026)

- Park sembolü overlay desteği (BETA5.2 / BETA5.3), ör. `P>`.
- Noktalı firmware sürümleri için BK4 JSON yedekleme ve geri yükleme doğrulaması.
- BME280 / BMP280 sensör açıklamaları (otomatik algılama firmware tarafından yapılır).
- Eski firmware için normal `/` ve `\` park sembolleri korunur; overlay yalnızca destekli sürümlerde yazılır.

[Firmware BETA5.3 dosyaları](https://github.com/TA1FM/nRF52-Lora-Aprs-Tracker-Digi#-güncel-beta-v132-beta53--19-aralık-2026)

**[🌐 Güncel USB/BLUETOOTH Kontrol Panelini Aç](https://ta1fm.github.io/TA1FM-nrf52-Aprs-Tracker-Configurator/)**


**[📦 v1.3.1 STABLE Release ve Firmware indirmeleri](https://github.com/TA1FM/nRF52-Lora-Aprs-Tracker-Digi/releases/)** · [Firmware Deposu](https://github.com/TA1FM/nRF52-Lora-Aprs-Tracker-Digi) · [v1.3.0 sürüm notları](https://github.com/TA1FM/nRF52-Lora-Aprs-Tracker-Digi/blob/main/RELEASE_NOTES_V1_3_0_STABLE.md)

## Panel Özellikleri

- **Tek USB/BLE bağlantısı:** Sekmeler arasında bağlantı korunur.
- **Durum / Sistem:** GPS, LoRa, BLE, pil, sayaçlar ve cihaz durumu.
- **APRS / GPS / Radyo:** SMART/FIXED beacon, Tracker/DIGI, sembol, SX1262/SX1268 ve RF ayarları.
- **Mesajlar:** Gönderim ve ACK durumu, gelen kutusu, hazır mesajlar ve tarayıcı oturumu boyunca gönderim geçmişi.
- **OLED / Bildirim:** Ekran, uyku, mesajla uyandırma ve isteğe bağlı buzzer.
- **Telemetri:** Pil ve isteğe bağlı BME280 / BMP280 ölçümleri (BMP280 desteği firmware BETA5.3 ile); sensör yoksa pil telemetrisi korunur.
- **DFU:** Uyumlu cihazı BLE DFU moduna alma; firmware ZIP aktarımı **Nordic DFU uygulamasıyla** yapılır.
- **Ayarlar:** Okuma, kaydetme ve JSON ayar yedeği.

## Bağlantı

**USB:** Chrome/Edge'de paneli açın, Arduino Seri Monitör'ü kapatın, cihazın USB COM portuna bağlanın ve ayarları okuyun.

**BLE:** HTTPS üzerinden Web Bluetooth destekleyen tarayıcı kullanın. `nRF52_Lora_Tracker` cihazına bağlanın. Değişiklikleri kaydetmeden önce **Kaydetme Açık** iznini etkinleştirin; bu, güçlü bir güvenlik doğrulaması değildir.

**APRS mesaj geçmişi:** Cihazda yalnızca son 3 gelen mesaj RAM'de tutulur; güç kesilince silinir. Web panelinin gönderim geçmişi de tarayıcı oturumuyla sınırlıdır.

## Belgeler

- [Türkçe kurulum](https://github.com/TA1FM/nRF52-Lora-Aprs-Tracker-Digi/blob/main/KURULUM_TR.md)
- [Türkçe kullanım](https://github.com/TA1FM/nRF52-Lora-Aprs-Tracker-Digi/blob/main/KULLANIM_TR.md)
- [Türkçe seri konsol komutları](https://github.com/TA1FM/nRF52-Lora-Aprs-Tracker-Digi/blob/main/SERI_KONSOL_KOMUT_REHBERI_TR.md)
- [English installation](https://github.com/TA1FM/nRF52-Lora-Aprs-Tracker-Digi/blob/main/INSTALL_EN.md)
- [English user guide](https://github.com/TA1FM/nRF52-Lora-Aprs-Tracker-Digi/blob/main/USER_GUIDE_EN.md)

