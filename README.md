# CPR Saat

CPR eğitim düzeneği için ESP32 tabanlı bir bileklik prototipi. Saatteki QMI8658, ivmeölçer ve jiroskop verilerinden basış derinliğini ve dakikadaki basış sayısını (BPM) tahmin eder. Ayrı bir ESP32'ye bağlı VL6180X, sünger deneylerinde optik referans sağlar.

## Dosyalar

| Yol | İçerik |
| --- | --- |
| [Saat yazılımı V2.3](firmware/CPR_Saat_QMI8658_V2_3/) | QMI8658, basış algılama, derinlik ve BPM |
| [VL6180X yazılımı](firmware/CPR_VL6180X_USB/) | Zaman damgalı optik mesafe okumaları |
| [PowerShell araçları](araclar/) | İki kartı eşleştirme, ham kayıt alma ve cetvelle mesafe kontrolü |
| [Önceki Arduino sürümleri](firmware/deneysel/) | Yönelim, WFLC, kayıt ve önceki saat deneyleri |
| [Python analizleri](analiz/) | NumPy ile harmonik analiz ve WFLC kayıt incelemesi |

V2.2 sünger testinde ilk seri ve aradan sonraki ilk basış yakalandı. V2.3'ün ilk basış derinliği düzeltmesi önceki ham kayıtlar üzerinde değerlendirildi. V2.3 için fiziksel test sonucu henüz kayda geçmedi.

## Arduino IDE kurulumu

- Saat için **ESP32S3 Dev Module**, **USB CDC On Boot Enabled**, **Hardware CDC and JTAG**, **UART0 / Hardware CDC**, **16 MB Flash**, **OPI PSRAM** ve **115200 Upload Speed** kullan. Saatin QMI8658'i SDA GPIO47 ve SCL GPIO48 üzerinden okunur.
- Optik referans kartında **ESP32 Dev Module** ve **Adafruit VL6180X** kütüphanesini kullan. Bağlantılar SDA GPIO21 ve SCL GPIO22. Ölçüm kodunda mevcut offset değeri 40.
- İki kartı USB ile bağla. Karşılaştırma programında saat **COM6**, VL6180X **COM5** olarak ayarlı. Windows başka port atadıysa PowerShell dosyasındaki iki portu düzenle.

## Sünger testi

Arduino Seri Monitörü kapalıyken depo klasöründen çalıştır.

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File ".\araclar\CPR_Iki_ESP_Karsilastir.ps1" -Kayit
```

Saati bileğinde yaklaşık bir saniye sabit tut. Eşleme tamamlandıktan sonra HAZIR ve kayıt mesajlarını bekle. Birkaç bas-bırak yap, kısa ara ver ve tekrar başla. Ctrl+C ile bitir. Ham kayıt aracın klasöründe oluşur.

Cetvelle 3 ve 6 cm hareketi optik sensörle kontrol etmek için önce karşılaştırma programını durdur ve şu komutu çalıştır.

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File ".\araclar\CPR_Cetvel_Kontrol.ps1" -HareketMm 60
```
