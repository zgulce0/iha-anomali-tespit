# Demo: simülasyon kontrol paneli

`exporter/demo_panel.py` hocalara canlı göstermek içindir. Panel **saldırganı ve arızayı** temsil eder; izleme
sisteminin parçası değildir. Operatör ekranları (8088, /ops, /harita) ve Telegram panelden habersizdir: olanı kendi
dedektörleriyle bulurlar.

## Çalıştırma

1. Sistem: `OPTIK=1 scripts/baslat.sh`
2. Panel (ikinci terminal): `venv/bin/python exporter/demo_panel.py` → tarayıcıda http://localhost:8090
3. Yan yana: panel, http://localhost:8088/ops, telefonda Telegram.

Panel simülatöre 14553 kapısından bağlanır; toplu_test.py, manevra_ucus.py, demo_ariza.py ile aynı anda çalışmaz.

## Kullanım

- KALKIŞ → araç 11 m'ye çıkar (model 9 m altında karar vermiyor; barometre arızası bitince araç ~1 m alçalıyor, pay için 11), kare rotaya (3 m/s) başlar. DÜZ GİDİŞ-DÖNÜŞ: 5 m/s, 150 m. İNİŞ.
- Şalterler (ya da klavyede 1–9): motor 3, batarya, GPS sıçrama, GPS yavaş kayma, GPS tutarlı kayma, GPS yükseklik,
  barometre, mesafe sensörü, jamming. 0: hepsini geri al. Şalter simülatör ayarı onaylayınca iner.
- GPS saldırıları kendiliğinden kapanır (sıçrama 25 sn, yavaş kayma 40 sn, tutarlı kayma 30 sn, yükseklik 25 sn).
  Neden: Kalman'ın alarmı son belirtiden 30 sn sonra kapanır; saldırı daha uzun açık kalırsa önce sarı "GPS konumu
  doğrulanamıyor" çıkar, kapatılınca GPS'in geri dönüşü yeni bir kırmızı alarm açar.
- Aynı anda birden fazla şalter açılabilir (karışık saldırı: ekranda "AYNI ANDA" satırı, Telegram'da iki ayrı olay).
- Panel kapanırken (Ctrl+C) açık şalterlerin hepsi geri alınır.

## 22 Aralık denemesi (SITL)

Kalkış, kare rota, sırayla 7 adım: motor 3 · GPS sıçrama · barometre · motor 3 + GPS sıçrama · batarya · jamming ·
GPS yavaş kayma. Hepsi yakalandı ve Telegram'a doğru başlıkla gitti; motor 3 + GPS sıçramada iki ayrı olay.
Alarmın başladığı an (şalterden sonra): motor 3 ~3 sn, GPS sıçrama ~1 sn, barometre ~1 sn, batarya ~2 sn,
jamming ~0 sn, GPS yavaş kayma ~21 sn.

## Hız sınırı (düz uçuş testi, 22 Aralık)

- 5 m/s'ye kadar düz (300 m) ve çapraz uçuşta hiçbir dedektörde yanlış alarm yok.
- 7,5 m/s ve üstünde SITL'in kamerası (optical flow) hızı %7–13 düşük ölçtü; GPS–kamera kontrolü yanlış alarm verdi.
  Düzeltme: kameranın ölçtüğü hız 6 m/s'nin üstündeyse kontrol "izlenmiyor" der (`MAKS_KAMERA_HIZI`). Tekrar uçuşta
  yanlış alarm yok.
- 10 m/s komutunda (araç ~8,7 m/s'ye çıktı) arıza modelinin skoru sınırın %70–89'una çıktı; alarm yok ama pay az.
  Model 1–5 m/s uçuşlarla eğitildi. Demoda 5 m/s'nin üstüne çıkılmamalı.

## Saldırı bitince alarm ne kadar sürer (23 Aralık, panelden ölçüldü)

Şalter kapandıktan (ya da kendiliğinden kapandıktan) sonra operatör ekranının "Her şey normal"e dönmesi:

| Saldırı | Önce | Sonra | Neden uzundu |
|---|---|---|---|
| GPS sıçraması | 31 sn | ~6 sn | GPS'in geri dönüşü de "yeni sıçrama" sayılıp Kalman kilidini 30 sn uzatıyordu |
| GPS yavaş kayma | ~30 sn | ~11 sn | aynı (geri dönüş sıçraması) |
| GPS yükseklik | ~30 sn | ~8 sn | aynı (yükseklik Kalman'ı) |
| Mesafe sensörü 2 katı | 25 sn | ~7 sn | yükseklik üçgeni, sensörün düzelmesini 20 sn'lik değişim penceresinde "değişim" olarak görüyordu |
| Barometre −10 m | ~33 sn | ~8 sn | üçgen (aynı neden) + araç yeni yüksekliğine geçerken Kalman'ın kısa süreli büyük yenilikleri |
| GPS tutarlı kayma | >60 sn | ~5 sn | kamera kontrolünün 30/60 sn ortalamaları bitmiş saldırıyı içinde taşıyordu |
| GPS jamming | ~10 sn | ~10 sn | değişmedi: sinyal 10 sn sağlıklı kalınca kapanır (kesik kesik bozulmayı tek olay saymak için) |

Kural: sensör saldırıdan önceki seviyesine dönerse, bu dönüş yeni bir saldırı sayılmaz. Kalman: dönüşten sonra alarm
5 sn içinde kapanır (yeni belirti olmazsa). Üçgen: dönüşten sonraki 25 sn o kenarlarda değişim yerine sıçrama
öncesi seviyeden uzaklığa bakılır. Kamera: alarm, onu açan pencere ve daha kısa pencereler eşiğin altına inince kapanır.
Bedeli: dönüşten sonraki 25 sn içinde aynı sensöre gelen YAVAŞ bir kayma, sıçramanın %30'unu (10 m'de 3 m) aşmadıkça
üçgende görünmez. Telegram'da her saldırı yine 1 ALARM + 1 BİTTİ (7 saldırıda ölçüldü). BİTTİ mesajı ekrandan
~15 sn sonra gelir (olay, kanıt bittikten 10 sn sonra kapanır + Alertmanager).

Ek düzeltmeler: mesafe arızasında ve jamming'de kamera kontrolü "izlenmiyor" der ve sebebini yazar (önceden
gidip geliyordu); jamming cümlesi o olaydaki en düşük uydu sayısını yazar; tutarlı kaymanın yönü kuzey (panel
"doğu" yazıyordu); KALKIŞ araç zaten havadaysa da 11 m'ye çıkarır.

### Yavaş kaymanın dönüşü (24 Aralık)

İvmeölçer sabit hızla kayan bir GPS hatasını göremez (ivme yok) ve mutlak konumu ölçmez; Kalman filtresi yavaş
kaymanın bir kısmını kendi konum tahminine karıştırır. Kayma alarm gelmeden biterse (ya da kaymanın üstüne sıçrama
bitince) GPS'in gerçek konuma geri sıçraması filtreye "açıklanamayan sıçrama" gibi görünüyordu: 30 sn kırmızı alarm,
ardından GPS doğruyken sarı "doğrulanamıyor". Şimdi filtre yanında GPS hızıyla ilerletilen bir konum tutuluyor
(olay yokken filtre konumuna 60 sn'de yaklaşır, olay sürerken yaklaşmaz). GPS bu konumdan en az 3 m uzakken sıçrayıp
ona yaklaşırsa (kalan < 7,3 m) dönüş sayılır. GPS hızını da bozan saldırıda (tutarlı kayma) bu konum geçersiz sayılır.

Panelden ölçüm (her biri 1–2 kez): kayma 12. / 18. sn'de kapatıldı → alarm yok, sarı yok (önce: 30 sn kırmızı +
sarı). Kaymanın üstüne sıçrama → 15,6 sn'de alarm, dönüşten 7 sn sonra biter (önce: 32 sn + sarı). Tam kayma (40 sn),
tek sıçrama, tutarlı kayma, motor 3 + GPS: değişmedi, hepsi 1 ALARM + 1 BİTTİ. Bedel: tam bu konuma düşen yeni bir
saldırı sıçraması o an alarm açmaz (sıçrama ≥ 7 m olunca GPS'i bu konumdan uzaklaştırır, yaklaştıramaz).

### Jamming (24 Aralık)

- Jamming sürerken yükseklik üçgeni de "izlenmiyor (GPS jamming)" der: GPS yüksekliği güvenilmez, iki sensörle
  (barometre-mesafe) hangisinin yanlış olduğu söylenemez. Kamera kontrolü ve Kalman da bu sırada duruyor.
- Panel jamming'i 15 sn sonra kendisi kapatır.
- ArduPilot GPS'e güvenemeyince kendi güvenlik kuralıyla iniş moduna geçiyordu (bazen 5 sn'de, bazen hiç). Bu bizim
  sistemimizin değil ArduPilot'un davranışı; panel açıkken ArduPilot'un EKF güvenlik inişi kapalıdır
  (FS_EKF_THRESH = 0), panel Ctrl+C ile kapanınca varsayılana (0,8) döner. Gerçek uçuşta açık olmalı. Yine de
  ArduPilot kendisi LAND/RTL'ye geçerse panel bunu mesaj satırında açıklar.
- "AYNI ANDA" satırı o an açık olan kanıta göre yazılır (önce: olay barometreyle başlayıp mesafeyle sürünce satır
  "BAROMETRE", üçgen "MESAFE" diyordu).

### İki yükseklik sensörü birden (24 Aralık)

Yükseklik üçgeni normalde çoğunluk kuralıyla karar verir: iki sensör uyuşuyorsa üçüncüsü yanlıştır. Üçten ikisi aynı
anda bozulunca bu kural çalışmaz (önce: barometre + mesafe → ekran ve Telegram "GPS ŞÜPHELİ · YÜKSEKLİK" dedi, oysa
GPS doğruydu; şalterler kapanınca 20 sn sarı "kaynak belli değil" kaldı). Eklenen sıçrama kuralı: bir drone yarım
saniyede 3 m yükselip alçalamaz (6 m/s; ArduCopter'ın varsayılan tırmanma hızı 2,5 m/s). Bir sensörün okuması bu kadar
hızlı değiştiyse o sensör kendi başına sıçramıştır. Tam iki sensör sıçradıysa ikisi birden suçlanır.

Panelden ölçüm: 7+8 → "BAROMETRE VE MESAFE SENSÖRÜ ŞÜPHELİ"; 6+7 → "GPS ŞÜPHELİ · YÜKSEKLİK" + AYNI ANDA
"BAROMETRE ŞÜPHELİ"; 6+8 → "GPS ŞÜPHELİ · YÜKSEKLİK" + AYNI ANDA "MESAFE SENSÖRÜ ŞÜPHELİ". Hepsi şalter kapandıktan
6–8 sn sonra biter. Tek sensör saldırıları değişmedi; 60 sn temiz düz uçuşta hiçbir sensör "sıçradı" sayılmadı.
Sınır: iki sensör aynı anda YAVAŞÇA kayarsa sıçrama yok, yine "kaynak belli değil" der.
