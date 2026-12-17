# Evrensel OBD Adaptör — Prototip Malzeme Listesi (Rev 0, breadboard)

Amaç: Kart çizmeden önce firmware'i breadboard üzerinde yazıp araçta test etmek.
Fiyatlar yaklaşık (AliExpress, USD). Türkiye'de Robotistan / Direnc.net / Özdisan'da da çoğu bulunur.

## 1. Ana parçalar

| # | Parça | Adet | ~Fiyat | Not |
|---|---|---|---|---|
| 1 | ESP32 DevKitC (ESP32-WROOM-32E, USB-C, CH340 veya CP2102) | 2 | 2×5 $ | **ESP32-S3 / C3 / C6 değil.** Klasik Bluetooth sadece düz ESP32'de var. 2. adet masada araç (ECU) simülatörü olarak kullanılacak. |
| 2 | SN65HVD230 CAN modülü (3.3V) | 3 | 3×1.5 $ | HS-CAN (6/14), MS-CAN (3/11), 1 adet simülatör için. **Üzerindeki 120 Ω SMD direnci sökülecek** (araç ağı zaten sonlandırılmış). |
| 3 | TJA1055T/3 çip (SO-14) | 2 | 2×2 $ | Fiat B-CAN (1/9, 50 kbps, fault-tolerant). **"/3" sürümü olmalı** (3.3V lojik uyumlu). Modül olarak satılmaz. |
| 4 | L9637D çip (SO-8) | 2 | 2×1 $ | K-line. |
| 5 | SOP-8 ve SOP-14 → DIP adaptör kartı seti | 1 set | 2 $ | TJA1055 ve L9637'yi breadboard'a takmak için. |
| 6 | OBD2 16 pin **erkek** uç, açık kablolu (pigtail) | 2 | 2×4 $ | **16 pinin hepsi kablolu olanı seçin.** Ucuzların çoğunda sadece 4–6 pin bağlı. |
| 7 | Mini step-down modül (MP1584 veya Mini-360, giriş 28V'a kadar) | 2 | 2×1 $ | 12V → 5V. **Araca bağlamadan önce çıkışı multimetreyle 5.0V'a ayarlayın.** |

## 2. Koruma ve pasif parçalar

| # | Parça | Adet | ~Fiyat | Not |
|---|---|---|---|---|
| 8 | 1.5KE24A TVS diyot (bacaklı) | 3 | 1 $ | 12V hattında gerilim sıçraması (load dump) koruması. |
| 9 | 1N5822 veya SS34 Schottky diyot | 3 | 1 $ | Ters polarite koruması. |
| 10 | Bıçak sigorta yuvası + 1A sigorta | 1+5 | 2 $ | OBD pin 16 (+12V) hattına. |
| 11 | Direnç seti 1/4W (10 Ω – 1 MΩ) | 1 set | 3 $ | Özellikle 510 Ω (K-line pull-up), 1 kΩ, 4.7 kΩ (TJA1055 RTH/RTL), 10 kΩ, 120 Ω (masa testi). |
| 12 | Seramik kondansatör seti (100 nF dahil) + 100 µF/25V elektrolitik | 1 set | 3 $ | Her çipin besleme ayağına 100 nF. |
| 13 | LED seti + 330 Ω | 1 set | 1 $ | Durum ışıkları. |

## 3. Montaj

| # | Parça | Adet | ~Fiyat |
|---|---|---|---|
| 14 | Breadboard 830 delik | 2 | 2×2 $ |
| 15 | Jumper kablo seti (E-E, E-D, D-D) | 1 | 3 $ |
| 16 | Erkek pin header şerit | 5 | 1 $ |
| 17 | USB-C veri kablosu (sadece şarj kablosu olmasın) | 2 | 2 $ |
| 18 | 12V 2A adaptör + DC jak (masada araç yerine) | 1 | 4 $ |

## 4. Test / güvenlik (şiddetle önerilir)

| # | Parça | Adet | ~Fiyat | Not |
|---|---|---|---|---|
| 19 | USB izolatör modülü (ADUM3160) | 1 | 8 $ | Laptop USB'si ile araç şasesi arasında toprak döngüsünü keser; laptopu ve aracı korur. |
| 20 | 8 kanal 24 MHz lojik analizör (PulseView/sigrok ile) | 1 | 8 $ | CAN ve K-line sinyallerini görmek için. Hata ayıklamada çok zaman kazandırır. |

## 5. Alet (yoksa)

| Alet | ~Fiyat | Not |
|---|---|---|
| Ayarlı havya (Pinecil, TS101 veya 60W ayarlı istasyon) | 15–30 $ | SOIC çipleri adaptöre lehimlemek için ince uç. |
| Lehim teli 0.6 mm + flux + lehim fitili | 5 $ | Fitil, modüllerdeki 120 Ω direnci sökmek için. |
| Multimetre | 10 $ | Step-down ayarı ve kablo kontrolü için. |
| Cımbız, yan keski, makaron | 5 $ | |

## Toplam (yaklaşık)

- Parçalar (1–18): ~60 $
- Test/güvenlik (19–20): ~16 $
- Aletler (yoksa): ~35–50 $

## Prototipte bilerek yapılmayanlar

- **K-line pin seçimi röleyle değil, jumper ile** yapılacak (7 / 1 / 3 / 8 / 12). Röleler son PCB'de olacak.
- **Fiat B-CAN pin sırası (1 = H / 9 = L)** araç bazında multimetre/lojik analizörle doğrulanacak.

## Uyarılar

- Step-down modülü 5V'a ayarlanmadan ESP32'ye bağlamayın; 12V gelirse ESP32 yanar.
- Araçta test ederken laptop ya pilde olsun ya da USB izolatör kullanılsın.
- Airbag/ABS ünitesine bağlıyken kontağı ya da aküyü kesmeyin.
