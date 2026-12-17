# UniOBD — Kullanım Kılavuzu

Kendi OBD adaptörümüz. ELM327 çipi yok; ESP32 ELM327 v1.5 gibi davranır. Bu yüzden Car Scanner,
Torque, AlfaOBD, MultiECUScan, FORScan gibi programlar onu normal bir ELM327 sanır.

## Klasörler

| Klasör | İçinde ne var |
|---|---|
| `hardware/jlcpcb/` | JLCPCB'ye yüklenecek dosyalar: `gerbers.zip`, `bom.csv`, `cpl.csv` |
| `hardware/kicad/` | KiCad proje dosyaları (şema ve PCB) |
| `hardware/enclosure/` | 3D baskı kutu: `kutu_alt.stl`, `kutu_ust.stl` (ve `kutu.step`) |
| `hardware/TASARIM.md` | Donanım tasarım notları |
| `firmware/` | ESP32 yazılımı |
| `firmware/test/sim/` | Bilgisayarda çalışan sanal araç (simülatör) |
| `app/index.html` | Kendi web uygulamamız (eski VAG araçlar için gerekli) |
| `docs/MIMARI.md` | Teknik ayrıntılar, komut listesi |

---

## 1. Kartı sipariş etmek (JLCPCB)

1. jlcpcb.com → PCB siparişi → `hardware/jlcpcb/gerbers.zip` yükle.
2. "PCB Assembly" aç, üst yüz (Top).
3. BOM olarak `bom.csv`, konum (CPL) olarak `cpl.csv` yükle.
4. Parça önizlemesinde parçaların yönüne (özellikle entegreler, diyotlar, LED) bak; ters duran varsa orada döndür.
5. TJA1055 (Fiat B-CAN çipi) stoğu az olabilir: stok yoksa bekle ya da önceden ayırt.

Kart gelince **elle lehimlenecekler**:
- OBD2 erkek kablo (pigtail) → J2 pedleri. Ped numarası = OBD pin numarası (1→1, 6→6, 16→16 …).
  En az şunlar: 4 ve 5 (şase), 16 (+12 V), 6/14 (CAN), 7 (K-line). Fiat için 1/9, Ford için 3/11,
  eski Ford (J1850) için 2/10, 15 (L-line). En kolayı 16 telin hepsini lehimlemek.
- JP5 lehim köprüsü fabrikadan kapalı gelir (otomatik reset). Sadece bir PC programı portu açınca
  kart resetleniyorsa kesilir. Başka lehim işi yok.

### K-line pin anahtarı (SW3)

Kartın üst ortasında, ESP32'nin solunda 4'lü küçük siyah anahtar. Üstünde 1–4 numaraları ve ON yazar;
ucu sivri bir şeyle (kalem ucu, kürdan) itilir. K hattı her zaman pin 7'dedir; anahtar onu ek olarak
başka bir pine de bağlar.

| Anahtar | K hattını bağladığı pin | Ne zaman ON |
|---|---|---|
| 1 | Pin 1 | Eski Fiat/Alfa/Lancia, modül pin 1'de K kullanıyorsa (AlfaOBD söyler) |
| 2 | Pin 3 | Eski Fiat/Alfa, modül pin 3'te ise. **Ford'da asla** (pin 3 Ford gövde hattı) |
| 3 | Pin 8 | BMW E-serisi (E46, E39 …) gövde modülleri; eski Fiat pin 8 |
| 4 | Pin 12 | Eski Fiat/Alfa, modül pin 12'de ise |

Kartın üstünde, anahtarın hemen yanında her satırın ne işe yaradığı yazılıdır.

**Normalde hepsi OFF.** İş bitince tekrar OFF yap: açık unutulursa yeni Fiat'ın (pin 1) veya Ford'un
(pin 3) gövde hattı bozulur ve o modüller bulunamaz.
Aynı anda birden fazla anahtarı ON yapma (AlfaOBD özellikle istemedikçe).

### B-CAN yön anahtarı (SW4)

SW4, K-line anahtarının sağındaki sürgülü anahtardır. Kartın üstünde yanında "B-CAN PIN 1/9" ve
"< NORMAL / TERS >" yazar. Fiat/Alfa/Lancia gövde hattının (B-CAN, pin 1 ve 9) yönünü seçer.

- Normalde sürgü **sola (NORMAL)**.
- AlfaOBD / MultiECUScan gövde modüllerini (Body Computer, kapılar…) hiç bulamıyorsa sağa (TERS) alıp
  tekrar dene. Bulamazsa tekrar NORMAL'e al.
- Yanlış konum bir şeye zarar vermez, sadece o modüllerle konuşulamaz.

### Kutu (3D baskı)

1. `hardware/enclosure/kutu_alt.stl` ve `kutu_ust.stl` dosyalarını bastır (PLA veya araç içi sıcaklık için
   PETG; %20 doluluk, 0.2 mm katman; üst kapak ters çevrilip düz yüzü tabla üstüne gelecek şekilde).
2. OBD kablosunu sol duvardaki yarım deliklerden geçir (kablo iki yarım arasında sıkışır); kablo içeride
   bir düğüm ya da kablo bağı ile çekmeye karşı tutturulsun. Telleri J2 pedlerine lehimle.
3. Kartı alt kutudaki 4 ayağın üstüne koy, üst kapağı kapat.
4. 4 adet **M2.5 × 10 mm** sac vidası (yıldız başlı) alttan tak: alt kutu → kart → üst kapaktaki ayaklar.
5. Üstte: anahtar paneli penceresi (SW3, SW4 ve yazıları görünür), LED deliği, BOOT ve RESET delikleri.
   Altta (ön yüzde): USB-C ağzı.

Kutu ölçüsü: 81 × 71 × 16.6 mm.

## 2. Yazılımı karta yüklemek (bir kez, sonra güncellemelerde)

1. Kartı USB-C ile bilgisayara tak (araca takılı olması gerekmez).
2. PowerShell'de:

```powershell
cd "C:\Users\Asus\Desktop\Elm327 test\firmware"
```

```powershell
.\build.ps1 upload
```

3. Yükleme başlamazsa: kartta **BOOT** düğmesini basılı tut, **RESET**'e bas bırak, sonra BOOT'u bırak; komutu tekrar çalıştır.

Sadece derlemek için: `.\build.ps1`

## 3. Araca bağlamak

1. Kontak kapalıyken OBD kablosunu aracın OBD soketine tak (genelde direksiyon altı).
2. Kontağı aç (motor çalışması gerekmez). Kart aküden beslenir, LED yanar.
3. Telefon / bilgisayardan bağlan (aşağıda).
4. İş bitince kontağı kapat. Kart takılı kalabilir: 10 dakika kullanılmazsa ve motor çalışmıyorsa
   kendiliğinden uykuya geçer (LED söner, aküden çok az akım çeker).

### Uyku ve uyanma

- Motor çalıştırılınca kart kendiliğinden uyanır (birkaç saniye içinde).
- Kontak açılınca ya da kapı açılınca da genelde uyanır (akü gerilimi değişir). Uyanmazsa:
  kutunun üstündeki **BOOT** deliğine ince bir uçla (kürdan, ataş) bas, kart hemen uyanır.
- Bir uygulama bağlıyken kart uyumaz.
- Sadece USB kabloyla bilgisayara bağlıysa (araçta değilse) hiç uyumaz.

### Hangi cihaz nasıl bağlanır

| Cihaz | Bağlantı | Ayar |
|---|---|---|
| Android | Bluetooth klasik | Telefon ayarlarından "UniOBD" ile eşleş (şifre sorarsa **1234**). Uygulamada bağlantı türü: Bluetooth, cihaz: UniOBD |
| iPhone | Bluetooth LE | Telefon ayarlarından eşleştirme **yapma**. Uygulama içinden (ör. Car Scanner → Bağlantı → Bluetooth LE) "UniOBD" seç |
| Bilgisayar | USB kablo | Aygıt Yöneticisi'nde "USB-SERIAL CH340 (COMx)" görünür. Programda o COM portu, hız **38400** |
| Bilgisayar | Bluetooth | Windows'ta "UniOBD" ile eşleş; yeni bir COM portu oluşur, programda onu seç |

Kart Wi-Fi kullanmaz (Wi-Fi sadece simülatörde var).

## 4. Hangi araçta hangi program

| Araç | Ne kullanılır |
|---|---|
| 2001+ benzinli / 2004+ dizel her marka (standart arıza kodu, canlı veri) | Car Scanner, Torque vb. ya da kendi web uygulamamız ("Yeni araçlar" sekmesi) |
| Fiat / Alfa / Lancia (gövde, ABS, airbag, gizli özellikler) | AlfaOBD veya MultiECUScan. Fiat için lehim modu **gerekmez**, B-CAN kartta var |
| Ford (BCM, gizli özellikler) | FORScan. MS-CAN kartta var, anahtar gerekmez |
| 1998–2004 Ford (Focus 1, Mondeo 3 …) ve eski GM | Car Scanner, Torque, FORScan. J1850 PWM/VPW kartta var, otomatik bulunur |
| VAG 2013+ (Golf 7, Passat B8 …) | Car Scanner, OBDeleven benzeri ELM uyumlu programlar |
| VAG 1990–2004 (ör. 1998 Passat) | **Sadece kendi web uygulamamız**, "Eski VAG" sekmesi |

Bilinen sınırlar:
- 2018+ Fiat/Jeep (FCA "Secure Gateway"): okuma olur, silme/kodlama kilitli.
- 2020+ VAG (SFD kilidi): kodlama kilitli.
- Eski VAG'da kodlama (gizli özellik) henüz yok; arıza okuma/silme ve ölçüm grupları var.

## 5. Kendi web uygulamamız

Dosya: `app/index.html`. Bilgisayarda veya Android'de **Chrome** (ya da Edge) ile açılır.
**iPhone'da çalışmaz** (Safari, USB ve Bluetooth bağlantısına izin vermiyor).

Açmak için en kolayı: dosyaya çift tıkla → Chrome'da açılır.
Bluetooth bazen dosyadan açılınca çalışmaz; o zaman yerel sunucu ile aç:

```powershell
cd "C:\Users\Asus\Desktop\Elm327 test\app"; & "$env:LOCALAPPDATA\Programs\Python\Python312\python.exe" -m http.server 8090
```

Sonra Chrome'da `http://127.0.0.1:8090` adresine git.

Kullanım:
1. Üstte **USB kablo** veya **Bluetooth** düğmesine bas, listeden kartı seç. Sağ üstte yeşil nokta = bağlı.
2. **Yeni araçlar**: "Araca bağlan" → "Arıza kodlarını oku / sil", "VIN", "Canlı veri".
3. **Eski VAG**: listeden modül seç (01 Motor, 03 ABS, 17 Gösterge …) → "Modüle bağlan"
   (2–8 sn sürer) → arıza kodları, silme, ölçüm grubu (numara yaz, "Oku" ya da "Sürekli").
   Başka modüle geçmeden önce "Modülü kapat".
4. Bir sorun olursa en alttaki "Kayıt" bölümünü aç; gönderilen/gelen her şey orada.

Arıza silme: kontak açık, motor kapalı olsun. Sorun giderilmediyse kod geri gelir.

## 6. Kart olmadan denemek (simülatör)

Bilgisayarda sanal bir araç çalıştırır. Telefon aynı Wi-Fi'deyken ona Wi-Fi ELM327 gibi bağlanır.

Git Bash'te çalıştır:

```
cd "/c/Users/Asus/Desktop/Elm327 test/firmware"
sh test/sim/build.sh                 # sadece kod değiştiyse
./build-host/obdsim.exe fiat         # ya da: ford, iso9141, kwp, passat98, focus01 (J1850 PWM), vpw
```

- Ekrana bilgisayarın IP adresi yazılır (ör. 192.168.1.124, port 35000).
- Telefonda Car Scanner → Bağlantı → **Wi-Fi**, IP ve port 35000.
- Web uygulamasında "Simülatör" düğmesi (adres `ws://127.0.0.1:35001`). Eski VAG denemesi için profil `passat98` olmalı.
- Ekranda `>` gelen komut, `<` verilen cevaptır. Kapatmak için Ctrl+C.
- Telefon bağlanamazsa: Windows güvenlik duvarı obdsim.exe'ye izin vermeli (bir kez sorar).

## 7. Sorun giderme

| Belirti | Bak |
|---|---|
| LED yanmıyor | Kontak açık mı? OBD pin 16 (+12 V) ve 4/5 (şase) kablosu doğru mu? |
| "UNABLE TO CONNECT" | Kontak açık mı? Araç çok eskiyse standart OBD olmayabilir; VAG ise "Eski VAG" sekmesini dene |
| Fiat gövde modülleri yok | Programda "B-CAN / 50 kbps" seçili mi? Pin 1 ve 9 kabloda var mı? SW3 anahtarları OFF mu? |
| Ford BCM yok | FORScan'de "MS-CAN" otomatik; pin 3 ve 11 kabloda var mı? SW3 anahtarları OFF mu? |
| Eski VAG "cevap vermedi" | Kontak açık mı, modül numarası doğru mu? Pin 7 (K) kabloda var mı? |
| iPhone kartı görmüyor | Telefon ayarlarından eşleştirme yapma; uygulama içinden Bluetooth LE ile bağlan |
| Yükleme (upload) başlamıyor | BOOT + RESET sırası (bölüm 2) |

## 8. Henüz yapılmayanlar

- Kartın sipariş edilmesi ve gerçek araçta ilk deneme.
- Eski VAG (KW1281) modüllerinde kodlama / uyarlama.
- 2005–2014 VAG (TP2.0) gövde modüllerine tam erişim.
- CAN FD / DoIP (2020+ bazı araçlar) — bu donanımla yok.
- J1850 (eski Ford/GM) yazıldı ama gerçek araçta denenmedi; ilk denemede sorun çıkarsa kayıt (log) gerekir.
