# Evrensel OBD Adaptör — Kart Tasarımı Rev A

Durum: KiCad şeması hazır (`kicad/obd_adapter.kicad_sch`, ERC 0 hata / 0 uyarı). PCB yerleşimi sıradaki adım.
Şema `gen/obd_adapter.py` ile üretilir; değişiklik orada yapılıp `python gen/obd_adapter.py` çalıştırılır.
Parça numaraları JLCPCB/LCSC stoğundan 2026-12-15 tarihinde sorgulandı (`bom.csv`).

## Genel

- 2 katman, 1.6 mm FR-4, 76 × 66 mm, 4 köşede M2.5 montaj deliği (kutu: `hardware/enclosure`). JLCPCB tek yüz montaj (economic/standard).
- Araç bağlantısı: kart kenarında 2×8 2.54 mm pad (OBD pin numarasıyla aynı sıra). Araca 16 telli
  OBD2 erkek pigtail kablo lehimlenir. JLCPCB'de PCB'ye takılan OBD erkek soket yok; kablo bu yüzden.
- PC bağlantısı ve programlama: USB-C (CH340C + otomatik reset).
- ESP32 anten bölgesi kart kenarında, altında bakır yok.

## 1. Güç

```
OBD16 ─ F1 (500 mA / 60 V PTC) ─ D1 SS34 (ters polarite) ─┬─ VBAT_P
                                                          ├─ D2 SMBJ22A (TVS) ─ GND
                                                          ├─ 22 µF/50 V + 100 nF
                                                          ├─ U1 LMR51420 buck → +5V (5.08 V)
USB VBUS ─ D4 SS34 ─ +5V   (araçta buck 5.08 V > VBUS−0.4 V: D4 ters kutuplanır)
+5V ─ U2 AP2112K-3.3 ─ +3V3     (Iq ~55 µA; AMS1117 ~5 mA idi)
+5V ─ Q5 AO3401A ─ +5V_CAN (TJA1051 x2)        ┐ BUS_PWR (GPIO12, R9 100 k pull-down)
VBAT_P ─ Q7 AO3401A ─ VJ_IN (J1850 LM317)      ┘ Q6 / Q8 2N7002 ile açılır
```

- Uyku: firmware (`main/power.c`) araç park hâlinde ve 10 dk kullanılmazsa BUS_PWR'ı kapatıp ESP32'yi
  derin uykuya alır. 8 s'de bir uyanıp aküyü ölçer: ≥ 13.2 V (motor çalışıyor) ya da uykuya girerkenki
  değerden ±0.2 V fark (kontak açıldı, kapı açıldı) → tam uyanır. BOOT düğmesi de uyandırır.
  Sadece USB'den besleniyorsa (akü < 6 V) uyumaz.
- GPIO12 açılış (strapping) pini: açılışta düşük olmalı → R9 pull-down; düşük = bus gücü kapalı.
- Q7 Vgs = −VBAT × 47 k / 147 k: TVS en kötü kırpmasında (35.5 V) −11.4 V (AO3401A sınırı ±12 V).
- Uykuda kalan tüketiciler: buck Iq, AP2112, ESP32 derin uyku, TJA1055 uyku, VBAT bölücü (~0.1 mA),
  CH340C (3V3'te; USB yokken akımı ölçülmeli). Hedef < 1 mA; ilk kartta ölçülecek.

- LMR51420 girişi 36 V'a kadar çalışır, mutlak sınır 38 V (TPS54202 28 V'ta kalıyordu).
  D2 SMBJ22A (Littelfuse, C224015) en kötü 35.5 V'ta kırpar; SMBJ26A 42.1 V'ta kırptığı için U1'i korumuyordu.
  Bedeli: 24 V takviye aküsünde TVS iletime geçer (VBR min 24.4 V) ve F1 500 mA PTC atar; soğuyunca kendiliğinden döner.
- FB bölücü 68 k / 9.1 k, Vref 0.6 V → 5.08 V. Buck çıkışında diyot yok; TJA1055 VCC sınırı aşılmaz.
- EN, 100 k ile VIN'e bağlı (datasheet: EN boşta kalırsa entegre kapalı; EN ≤ VIN+0.3 V).
- Kart araçta değilken USB'den beslenir (CAN/K-line çalışmaz, sadece firmware yükleme ve masa testi).
- OBD pin 4 ve 5 (şase ve sinyal toprağı) ikisi de GND.

## 2. Akü gerilimi ölçümü (ATRV)

`VBAT_P ─ 100 k ─┬─ GPIO32 (ADC1)` / `┴─ 22 k ─ GND`, ADC girişinde 100 nF ve BAT54S ile 3V3/GND'ye kıskaç
(TVS 35.5 V'ta kıstırırken ADC'yi korur). Ölçüm aralığı 0–17 V.

## 3. HS-CAN — OBD pin 6 / 14

- U3 TJA1051T/3: VCC = +5V, VIO = +3V3, TXD ← GPIO4, RXD → GPIO34, S ← GPIO18 (yüksek = sadece dinle).
- CANH → pin 6, CANL → pin 14. ESD: PESD1CAN. **Sonlandırma direnci yok** (araç ağı zaten sonlandırılmış).

## 4. MS-CAN — OBD pin 3 / 11 (Ford)

- U4 TJA1051T/3: TXD ← GPIO13, RXD → GPIO35, S ← GPIO19. Gerisi HS-CAN ile aynı.

## 5. FT-CAN — OBD pin 1 / 9 (Fiat B-CAN, 50 kbps)

- U5 TJA1055T/3: VCC = +5V, BAT = VBAT_P, TXD ← GPIO14, RXD → GPIO36, EN ← GPIO27, STB_N ← GPIO26,
  ERR_N → GPIO39 (10 k pull-up 3V3).
- EN ve STB_N'de 100 k pull-down: açılışta transceiver uykuda kalır.
- RTH / RTL sonlandırma: 2.2 kΩ (datasheet sınırı 500 Ω – 16 kΩ).
- /3 sürümünde RXD ve ERR çıkışları için 3V3'e 4.7 k pull-up (R16, R17).
- CANH → pin 1, CANL → pin 9 varsayılan. Ters bağlı araç için SW4 sürgülü anahtar (C&K JS202011JCQN,
  C221665, DPDT): sürgü 1/4 ayağı tarafında (sol, "NORMAL") H→1 L→9; sağda ("TERS") H→9 L→1.
  Sürgü yönü ile kontak eşleşmesi ilk kartta multimetreyle doğrulanmalı.
- WAKE kullanılmıyor: datasheet önerisiyle BAT'a bağlı.

## 6. K-line — ayrık devre (L9637 yerine)

L9637'nin lojik eşiği 5 V'a göre; 3.3 V ESP32 ile doğrudan uyumlu olduğundan emin değilim. Bunun yerine
tamamı JLCPCB temel parçası olan ayrık devre:

- TX: GPIO17 (UART2 TX, yazılımda ters çevrilir) → 2N7002 kapısı; drain → K hattı.
- Pull-up: VBAT_P ─ 1N4148WS ─ 510 Ω ─ K (ISO 9141 tester pull-up).
- RX: K ─ 27 k ─┬─ GPIO16 (UART2 RX), `┴─ 10 k ─ GND`, 3V3'e 1N4148WS kıskaç.
  Oran 0.27: K > ~9.2 V '1' (ESP32 VIH 2.47 V), K < ~3 V '0' (VIL 0.83 V). 33 k ile '1' eşiği ~10.6 V idi.
- L hattı (pin 15): ikinci 2N7002 + 510 Ω pull-up, TX ← GPIO25 (sadece 5-baud init için).
- K hattı pin 7'ye sabit. Diğer pinler için 4'lü SMD DIP anahtar SW3 (KingTek DSHP04TSGET, C40736),
  sahada lehim gerekmez. Anahtar 1 → pin 1, 2 → pin 3 (Ford MS-CAN H ile ortak), 3 → pin 8 (BMW K2),
  4 → pin 12. Normal kullanımda hepsi KAPALI; pin 1 Fiat B-CAN, pin 3 Ford MS-CAN ile ortak olduğundan
  açık unutulursa o hatlar bozulur.

## 6b. SAE J1850 — OBD pin 2 / 10 (Ford PWM, GM VPW)

1998–2004 Ford (Focus 1, Mondeo 3 …) PWM 41.6 kbps, pin 2 (Bus+) ve 10 (Bus−), 5 V diferansiyel.
GM ve bazı Amerikan araçları VPW 10.4 kbps, sadece pin 2, ~7 V.

- Bus+ seviyesi: U8 LM317 (C347367), VBAT_P'den. R60 220 Ω / R61 1.2 k → 8.1 V (VPW).
  J_VSEL (GPIO23) yüksek → Q60 R62 1.8 k'yı R61'e paralel bağlar → 5.3 V (PWM). C61 10 µF çıkış.
- Bus+ sürücü: Q61 MMBT3906 (emiter VJ), taban 10 k pull-up + 2.2 k → Q62 2N7002 ← GPIO21 (J_TXP).
  Kolektör → D60 1N4148WS (bus yüksekken geri besleme yok) → R67 22 Ω (0805) → pin 2.
  Bus'ta ~7.3 V (VPW) / ~4.5 V (PWM). R68 10 k pin 2 yükü (J1850 düğüm yükü).
- Bus− sürücü (sadece PWM): Q63 2N7002 ← GPIO22 (J_TXM), R70 22 Ω → pin 10 (aktif = aşağı çeker).
- Alıcı: pin 2 → R71 22 k → Q64 MMBT3904 tabanı (R72 10 k GND'ye) → kolektör R73 10 k 3V3'e → GPIO33.
  Eşik ~2.1 V, çıkış ters (bus aktifken düşük). 12 V'a dayanır. PWM'de sadece Bus+ okunur.
- ESD: D61 PESD1CAN pin 2 / 10.
- Tüm sürücü kapıları 100 k ile GND'ye: açılışta bus serbest.
- Yazılım: `main/j1850.c` — alma RMT ile (darbe genişliği), gönderme çekirdek 1'de kesmeler kapalıyken
  bit-bang, PWM IFR (in-frame response) RMT kesmesinden gönderilir.

## 7. ESP32 ve USB

- U6 ESP32-WROOM-32E-N4. EN: 10 k pull-up + 1 µF. BOOT (GPIO0) ve RESET butonları.
- GPIO15 10 k pull-down: ROM açılış yazıları UART0'a basılmaz (PC tarafında ELM akışı temiz kalır).
- GPIO2 → LED (durum).
- USB-C: CC1/CC2 5.1 k pull-down, USBLC6-2SC6 ESD, CH340C (3V3 beslemeli, V3 = VCC).
- Otomatik reset: UMH3N çift transistör, DTR/RTS → EN/GPIO0. JP_AR lehim köprüsüyle kapatılabilir
  (bir PC programı portu açarken kartı resetlerse diye).

## GPIO özeti

| GPIO | Görev | GPIO | Görev |
|---|---|---|---|
| 1 / 3 | UART0 TX/RX → CH340 | 26 | FT STB_N |
| 2 | LED | 27 | FT EN |
| 4 | HS TXD | 32 | VBAT ADC |
| 13 | MS TXD | 34 | HS RXD |
| 14 | FT TXD | 35 | MS RXD |
| 16 | K RX | 36 | FT RXD |
| 17 | K TX | 39 | FT ERR_N |
| 18 | HS S (silent) | 25 | L TX |
| 19 | MS S (silent) | 0 / EN | BOOT / RESET |
| 21 | J1850 Bus+ TX | 22 | J1850 Bus− TX |
| 23 | J1850 5 V / 8 V seçimi | 33 | J1850 RX (ters) |

## Bilerek dışarıda bırakılanlar (Rev A)

- CAN FD, DoIP (Ethernet) — ESP32 desteklemiyor; Rev 2 (STM32G4) konusu.
- GM single-wire CAN (pin 1, 33.3 kbps) — Fiat B-CAN ile aynı pin; ihtiyaç olursa Rev B.

## Üretim çıktıları (Rev A, 2026-12-15)

Yeniden üretme sırası (`hardware/gen` içinde):

1. `python obd_adapter.py` → şema; ardından KiCad CLI ile ERC + netlist (`kicad/obd_adapter.net`)
2. `"C:/Program Files/KiCad/10.0/bin/python.exe" make_pcb.py place`
3. `"C:/Program Files/KiCad/10.0/bin/python.exe" make_pcb.py route` (Freerouting, ~3 dk; `--reuse-ses` mevcut sonucu içe aktarır). `route` her zaman `place` sonrası çalışmalı (GND dolgusu yol çiziminden sonra eklenir).
4. `python export_jlc.py` → `jlcpcb/gerbers.zip`, `jlcpcb/bom.csv`, `jlcpcb/cpl.csv`
5. Kutu: `"C:/Program Files/FreeCAD 1.0/bin/freecadcmd.exe" ../enclosure/make_enclosure.py` → `enclosure/kutu_alt.stl`, `kutu_ust.stl`, `kutu.step`

Durum: ERC 0/0, DRC 0 hata / 0 ayak izi uyarısı; yalnız J1 (USB-C) silk çizgisi kart kenarını aşıyor (2 uyarı, kenar konnektörü için beklenen).
Kart 76×66 mm, 2 katman, iki yüzde GND dolgusu + dikiş via'ları (ESD ve regülatör yanları öncelikli), 3 adet F.Cu fiducial, güç hatları 0.50 mm (`Power` netclass), min. delik 0.2 mm (ESP32 termal via'ları), kenar mesafesi 0.5 mm.
Montaj: 107 parça üstte (`C31` VBUS decoupling dahil, tüm parçalarda MPN tanımlı); J2 (OBD kablo pedleri) ve JP5 (otomatik reset köprüsü, fabrikadan kapalı) monte edilmez.
Anahtar paneli: alt kenarda SW3 (K-hattı ek pin) ve SW4 (B-CAN yönü), yanlarında ne işe yaradıkları serigrafiyle yazılı.
Pasiflerin hepsi JLCPCB temel (basic) parça (`gen/jlc_passives.csv`).

Sipariş öncesi kontrol: JLCPCB önizlemesinde parça dönüşleri (özellikle SOT-23, SOIC, SOT-223, USB-C, ESP32 modülü) — KiCad ile JLC arasında dönüş farkı olabilir; yanlış görüneni CPL'de düzelt. TJA1055T/3 (C2998207) stoğu düşük, sipariş anında kontrol et.
