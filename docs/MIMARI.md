# Evrensel OBD Adaptör — Mimari

## Hedef

Tek kart; Ford, Fiat/Alfa/Jeep, VAG (VW/Skoda/Seat/Audi) ve diğer markalarda tüm erişilebilir ünitelere
hazır programlarla (MultiECUScan, AlfaOBD, FORScan, Car Scanner, Carista) Android, iPhone ve PC'den erişim.

## Karar: ELM327 çipi yok

Kart ELM327 komut setini (v1.5) ESP32 üzerinde kendi firmware'imizle konuşur. Programlar kartı ELM327 sanar.
Kullanıcının elindeki gerçek/klon ELM327 **referans cihaz** olarak kullanılır: aynı komutları ikisine de gönderip
cevapları karşılaştırırız (`tools/` altında karşılaştırma betiği gelecek). Kartın içine bağlanmaz; klon PIC
çipi hem kapalı hem eksik komutludur ve pin yönlendirmesine izin vermez.

## Donanım blokları

```
 OBD pin 16 (+12V) ─ sigorta ─ ters polarite ─ TVS ─ buck 5V ─ LDO 3.3V
                                                  └─ VBAT bölücü → ADC (ATRV)

               ┌── TJA1051  ── pin 6/14  HS-CAN 500/250k  (tüm markalar, VAG, motor)
 ESP32 TWAI ───┼── TJA1051  ── pin 3/11  MS-CAN 125k      (Ford, Mazda)
 (GPIO matrix) └── TJA1055/3 ─ pin 1/9   FT-CAN 50k       (Fiat/Alfa/Jeep B-CAN)

 ESP32 UART2 ──── 2N7002 + 510 Ω ── pin 7 (+ SW3 DIP: 1 / 3 / 8 / 12)   K-line (eski VAG, eski Fiat)

 ESP32 GPIO/RMT ─ LM317 + PNP/2N7002 ── pin 2 / 10   J1850 PWM (eski Ford) / VPW (GM)

 ESP32 UART0 ──── CH340 ── USB-C (PC)
 ESP32 radyo ──── Klasik BT SPP (Android), BLE (iPhone), WiFi (hepsi)
```

Her pin çiftinin kendi transceiver'ı var; bus tarafında analog anahtar yok. ESP32'nin tek CAN denetleyicisi
GPIO matrisi ile seçilen transceiver'a bağlanır, diğerleri bekleme modunda tutulur.

## Otomatik hat seçimi

Programın istediği CAN hızına göre:

| Hız | Hat | Pinler |
|---|---|---|
| ≥ 250 kbps | HS | 6/14 |
| 95–249 kbps | MS | 3/11 |
| < 95 kbps | FT | 1/9 |

Elle sabitlemek için özel komut: `ATBUS 0` (otomatik), `ATBUS 1` (HS), `ATBUS 2` (MS), `ATBUS 3` (FT).

## Firmware katmanları

```
firmware/
  components/elmcore/   Platformdan bağımsız C: ELM327 komutları, ISO-TP, hat seçimi.
                        PC'de test edilir (test/host).
  main/                 ESP32'ye özel: TWAI sürücüsü, hat seçimi GPIO, UART/USB, Bluetooth.
  test/host/            elmcore için PC testleri (sahte ECU ile).
```

`elmcore` donanıma sadece `elm_io_t` geri çağırmaları üzerinden dokunur. Böylece aynı çekirdek ileride
STM32 tabanlı Rev 2'ye taşınabilir.

## Durum

| Parça | Durum |
|---|---|
| ELM327 komut çekirdeği (CAN) | Yazıldı, PC testleri var |
| ISO-TP (tek/çok çerçeve, FC) | Yazıldı, PC testleri var |
| ESP32 TWAI + hat seçimi | Yazıldı, derleniyor; donanımda test edilmedi |
| USB (UART0) | Yazıldı, donanımda test edilmedi |
| Klasik Bluetooth SPP | Yazıldı, donanımda test edilmedi |
| BLE (iPhone, FFF0 ve FFE0 düzenleri) | Yazıldı, derleniyor; donanımda test edilmedi |
| WiFi (SoftAP `UniOBD`, 192.168.0.10:35000) | Yazıldı (`main/link_wifi.c`), 11 dBm TX sınırı ile derleniyor; donanımda test edilmedi |
| K-line: ISO 9141-2 (3), KWP 5-baud (4), KWP hızlı init (5) | Yazıldı, PC testleri var (`elm_kline.c`, `main/kline_uart.c`); donanımda test edilmedi |
| J1850 PWM (1) / VPW (2) | Yazıldı: çekirdek `elm_j1850.c` (CRC-8, ATSP1/2, ATTA, ATIFR, otomatik arama CAN → J1850 → K-line), sürücü `main/j1850.c` (RMT alma, bit-bang gönderme, PWM IFR). PC testleri ve simülatör (`focus01`, `vpw`) var; donanımda test edilmedi, bit zamanlaması osiloskopla doğrulanmalı |
| VAG KW1281 (2005 öncesi VAG modülleri) | Yazıldı: arıza okuma/silme, ölçüm grupları, Login (`VWL`), Soft Coding (`VWR`, `0x10`) ve Adaptasyon (`VWAR`/`VWAT`/`VWAS`, `0x21`/`0x22`/`0x2A`) + web arayüzü (`app/index.html`) |
| Uyku / uyanma (park hâlinde akü koruma) | Yazıldı (`main/power.c`): 10 dk boşta → derin uyku, 8 s'de bir akü kontrolü, BOOT ile uyanma; donanımda ölçülmedi |
| STN1170 komut uyumluluğu (FORScan otomatik hat) | Yazıldı (`elm_stn.c`): `STI`, `STDI`, `STP 33/53/63` (HS/MS/FT otomatik geçiş), `STPR`, `STFAP`, `STFCP`, `STPX`; PC testleri var |
| KiCad kart (JLCPCB) | Rev A hazır: `hardware/jlcpcb/` (76×66 mm, 107 parça, 3 fiducial, büyük 2.54 mm `SW3`) |
| Kutu (3D baskı) | `hardware/enclosure/` (FreeCAD betiği, parmak erişimli ön anahtar açıklığı, STL, STEP) |

## Derleme

ESP-IDF 6.1.1 proje yolunda boşluk kabul etmiyor. `firmware/build.ps1` kaynakları
`%USERPROFILE%\obd-fw-build` klasörüne kopyalayıp orada derler (`.\build.ps1 upload` ile karta yükler).
Çekirdek testleri: `sh firmware/test/host/run.sh`.

Eski TWAI sürücüsü (`driver/twai.h`) IDF 6'da kullanımdan kalkıyor; uyarı şimdilik kapalı,
yeni `esp_twai.h` API'sine geçiş yapılacak.

## Gerçek ELM327 ile doğrulanacak davranışlar

Datasheet'ten net olmayan ve referans cihazla karşılaştırılacak noktalar:

- `ATSH` ayarlıyken ve `ATCRA` yokken varsayılan alım filtresi (şu an: 11-bit 7E8–7EF, 29-bit 18DAF1xx).
- Boşluk açıkken satır sonunda boşluk olup olmadığı.
- `ATH1` ile tek çerçevede doldurma (padding) baytlarının gösterilip gösterilmediği.
- `ATCAF0` iken otomatik flow control gönderilip gönderilmediği.

## KW1281 komutları (VAG, ELM327'de yok)

`VW` ile başlayan satırlar çekirdekte `elm_kw1281.c`'ye gider. Bağlantı açıkken ELM komutlarıyla karışmaz.

| Komut | İş | Cevap |
|---|---|---|
| `VWC hh` | Modül hh'ye 5 baud ile bağlan (10400, 9600, 4800 sırayla) | `KW1281 <baud>`, her kimlik bloğu için `ID <metin>`, ya da `NO RESPONSE` |
| `VWD` | Arıza kodlarını oku | `DTC hhhh ee` satırları ya da `NO DTC` |
| `VWX` | Arıza kodlarını sil | `OK` |
| `VWG hh` | Ölçüm grubu hh | `GRP hh` + 4 × (formül a b) ya da `NO DATA` |
| `VWB tt [dd..]` | Ham blok gönder | Her cevap bloğu için `BLK tt dd..` |
| `VWE` | Oturumu kapat | `OK` |

Hatalar: `NOT CONNECTED`, `CONNECTION LOST`, `STOPPED`. Boşta adaptör 250 ms'de bir ACK bloğu ile oturumu canlı tutar.

Web uygulaması: `app/index.html`. Chrome/Edge'de USB (Web Serial, 38400), Android ve PC'de Bluetooth (Web Bluetooth, FFF0), simülatöre WebSocket (`obdsim passat98` → `ws://127.0.0.1:35001`). iPhone Safari Web Serial ve Web Bluetooth'u desteklemediği için iPhone'da yalnız standart OBD uygulamaları (Car Scanner vb.) çalışır.

## K-line ayrıntıları

- Bağlantı: 5-baud init (adres `ATIIA`, varsayılan 33) ISO 9141-2 mi KWP mi olduğuna anahtar baytlardan karar verir
  (KB2 = 8F → KWP). Bulunamazsa hızlı init (25 ms düşük / 25 ms yüksek + StartCommunication `81`) denenir.
- Otomatik aramada önce CAN, sonra K-line denenir. `ATSP A3..A5` ile önce K-line.
- Gönderilen her bayt alıcıdan geri okunur (tek kablolu hat); uyuşmazsa `BUS ERROR`.
- Varsayılan başlıklar: ISO `68 6A F1`, KWP `C1 33 F1` (KWP'de uzunluk biçim baytına yazılır: `C2 33 F1 01 00 E7`).
- Keep-alive: boşta her `ATSW` × 20 ms'de (varsayılan 2.92 s) ISO `68 6A F1 01 00`, KWP `C1 33 F1 3E`; `ATWM` ile değişir,
  `ATSW00` kapatır. 5 s sessizlikten sonra bir sonraki istek yeniden init yapar (`BUS INIT: ...OK`).
- Desteklenen komutlar: `ATSI`, `ATFI`, `ATIIA`, `ATIB10/48/96`, `ATSW`, `ATWM`, `ATKW`, `ATKW0/1`.

Gerçek ELM327 ile karşılaştırılacaklar: hızlı init'te StartCommunication başlığı (ATSH etkisi), H1'de checksum gösterimi,
checksum hatasında çıktı biçimi (`<DATA ERROR`), keep-alive cevaplarının gizlenmesi.

Donanım notu: RX bölücü 27 k / 10 k (Rev A). K hattı ~9.2 V üstü '1', ~3 V altı '0' okunur.
