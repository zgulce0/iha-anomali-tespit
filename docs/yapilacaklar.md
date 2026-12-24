# Yapılacaklar (finale kadar)

Finaller 28 Aralık 2026'da başlıyor. Sıra: belirsiz ve büyük iş önce, rapor her hafta biraz.
Ekran ve demo ne yapılacağını önermez ve düğme koymaz (in, eve dön, bekle): karar ve tepki 2. dönemin işi.
Ekran ne olduğunu ve hangi bilgiye güvenilemeyeceğini söyler, kararı operatör kendisi verir.

## 1. hafta (8–14 Aralık)
- [x] Arıza modeli v2: manevralı uçuşlarla eğitim (`exporter/manevra_ucus.py`, `analiz/model_egit.py --manevra`)
- [x] Hangi motor: çift kuralı; rüzgâr seçeneği; 3 saniye onay kuralı (canlı: 14/14 arıza, 0 yanlış alarm)
- [x] Alarm açıkken irtifa 9 m altına düşerse alarm sönmesin (canlı doğrulandı)
- [x] Optical flow: SITL'de sanal kamera ve mesafe sensörü (`OPTIK=1 scripts/baslat.sh`, `SIM_TERRAIN 0`)
- [x] Optical flow: kamera hızı ile GPS hızını karşılaştıran test (`analiz/kamera_gps_karsilastir.py`)
- [x] İvmeölçer ile "GPS mi kamera mı?" kararı (`analiz/kamera_imu_karsilastir.py`)
- [x] Canlı GPS–kamera kontrolü: ekran, Telegram, Grafana (`exporter/kamera_tespit.py`); canlı GPS saldırısıyla doğrulandı
- [x] Ekrandan "Güvenli bir yerde in" önerileri kaldırıldı
- [x] Mor anomali iğnesi (8 Aralık demo 8, v1 modeli): v2 ile kayboldu. 9 Aralık demo 3 ve 8'de GPS dönüşünden sonraki
      1 dakikada en yüksek model skoru 0,56 ve 0,17 (sınır 1,0); alarm yok
- [x] Operasyon haritası /ops (10 Aralık): three.js, internetsiz; KTÜN çevresi OpenStreetMap'ten (174 bina, 38'inin
      yüksekliği tahmini; 91 yol). Canlıda spoof_demo 3 ve 8 ile denendi
- [x] Ekranda tek GPS şeridi: Kalman ve kamera kontrolü aynı şeritte, ikisinin durumu ayrı satırda; biri kapanınca
      başlık değişmiyor (hem /ops hem :8088). Tespit ve Telegram değişmedi
- [x] /ops hız gösterimi: 3 sn ortalama, 0,25 m/s altı "duruyor" (9 Aralık 3 uçuş, drone dururken 3 sn ortalamada
      en çok 0,21 m/s)
- [ ] Her şeyi baştan anlamak (temelden: konum sensörleri, ArduPilot konumu nasıl hesaplar, sahte GPS ona nasıl etki eder)
- [ ] Rapor: "Temel kavramlar" bölümü (İHA, otopilot, konum sensörleri, MAVLink, SITL, GPS saldırıları, arızalar,
      sistemin genel resmi; görsellerle). Kullanıcı her şeyi anladıktan sonra yazılacak.
- [ ] Saldırı 1, 4, 7'de drone gerçekte ne kadar kayıyor (demo çıktısından); sonra ekrana "ArduPilot sahte GPS'i
      takip ediyor / etmiyor" satırı (eşik ölçüme göre)
- [ ] Bugünkü değişiklikleri commit etmek

## 2. hafta (15–21 Aralık)
- [x] Cesium harita: takip kamerası 110 m geriden ve 35° eğik, güneş gölgesi (sabit saat 14.00), kenar yumuşatma,
      menüye "Operasyon (koyu)" seçeneği
- [ ] Cesium: eski ve yeni görünüm yan yana ekran görüntüsü (rapor ve sunum için)
- [x] Cesium Google görünümündeki çizgiler (karolar kendi üstüne gölge düşürüyordu): karolar artık sadece gölge alıyor
- [ ] /ops ekran görüntüleri (normal, saldırı, saldırı sonrası) rapor ve sunum için
- [ ] Optical flow ile yeni toplu test uçuşu ve analiz; karışık saldırılar da bu teste konacak
  (sıçrama + kayma üst üste, yatay + yükseklik birlikte, kayma sırasında sıçrama, arıza sırasında GPS saldırısı)
- [ ] Demo için ArduPilot sürüklemesini kapatma seçeneği (önce denenecek: `AHRS_EKF_TYPE`). Önce ölçülecek;
      ana demo takip açık kalır (gerçekçi olan bu), kapalı hali ayrı ve etiketli gösterim olabilir
- [ ] Harita: sarı uyarı açıkken "sistemin tahmini" notu çıkarsın; "GPS DÜZELDİ" panelinde yanlış "en büyük hata" özeti
- [ ] Yükseklik için de sarı uyarı (kalıcı yükseklik sıçraması)
- [ ] Grafana panosunu yeni dosyadan yeniden içe aktarmak (GPS–kamera panelleri)
- [ ] Rapor: tespit bölümü (modeller, testler, sınırlar nereden geliyor, ölçümler)

## 3. hafta (22–27 Aralık)
- [ ] Demo hikâyesi: görev uçuşu (rota), saldırgan paneli, operatör ekranı (düğme yok; operatör ekranı okur)
- [ ] Operatör ekranı "ileri seviye" (v3 taslağı): /ops bunun çoğunu yapıyor; kalan: görev özeti ve rota.
      Düğme yok.
- [ ] İnternetsiz çalışan harita yedeği: /ops bunu karşılıyor; final bilgisayarında internetsiz denenecek
- [ ] Sunum ve doküman güncellemesi: sarı uyarı, hız notu, GPS–kamera–ivmeölçer kararı, bu ayın bulguları
- [ ] Rapor: kalan bölümler; demo provası

## Zaman kalırsa
- [ ] Mesafe sensörü – barometre yükseklik karşılaştırması

## Bekleyen kararlar
- GPS güven puanı (öneri: gerek yok)
- Daire uçuşu için "belirsiz" alarm kuralı

## 2. döneme
- Karar ve tepki mekanizması (otomatik), operatör düğmeleri
- Operatörün "kontrol ettim" düğmesiyle sarı uyarıyı kaldırması
- Haritayla görsel konum bulma: gerçek kamera görüntüsüyle, yavaş saldırıda hangi kaynağın kandırıldığını bulmak için
- Gerçek uçuş kaydı analizi; drone üzerinde çalışma; Pixhawk masa testi (isteğe bağlı)
- Çoklu drone
- MAVLink saldırıları ve mesaj imzalama; sistemin kendi güvenliği
- Öğrenen model karşılaştırması
- GPS konum değişimini kameranın gördüğü hareketle karşılaştıran dedektör (yavaş konum kaymasını daha erken görmek için)
- 5 m/s üstü hızlar için arıza modeli eğitimi ve kamera kontrolü
- (Gazebo kullanılmayacak.)

## Bilinen sınırlar (raporda yazılacak)
- 22 Aralık zorlama testinde bulunanlar ve yapılan düzeltmeler: `docs/zorlama_testi.md`
- Telegram: bir saldırı = bir olay = bir mesaj (olay kararı exporter'da): `docs/olay_bildirimi.md`
- Demo paneli ve düz uçuş (hız sınırı) testi: `docs/demo.md`; 5 m/s üstü test edilmedi / sınırlı
- Her şey simülasyonda; SITL'deki kamera ve ivmeölçer gerçek cihazlardan temiz
- 0,1 m/s ve altındaki tutarlı GPS kayması çoğunlukla yakalanmıyor (0,2 m/s: optical flow ile ortanca 41 sn)
- Yavaş saldırıda GPS mi kamera mı kandırıldı ayırt edilemiyor ("kaynak belli değil")
- GPS ile kamera birlikte ve tutarlı kandırılırsa GPS–kamera kontrolü yakalamaz
- Kamera saldırısı canlıda denenemiyor (SITL'de ayarı yok); sadece kayda eklenerek denendi
- GPS–kamera alarmı saldırı bittikten sonra ~60 sn daha açık kalıyor (60 sn'lik pencere; 10 Aralık demo 8'de 48 sn)
- Kalman, tutarlı kaymada belirtiyi sadece ilk anda görür; kırmızısı 30 sn'de kapanır (saldırı sürse de). Ekranda
  GPS şeridi kamera kontrolüyle açık kalır, Kalman satırı sarıya döner
- ArduPilot her saldırıyı takip etmez: yükseklikte barometreyi kullanır, ani sıçramayı "GPS Glitch" diye reddeder;
  yavaş ve tutarlı kaymada drone'u gerçekten sürükler (10 Aralık demo 8: ~22–30 m)
- /ops: binaların bir kısmının yüksekliği tahmini; kamera konisinin açısı ölçülmedi (sadece gösterim)
- "GPS sıçrayıp kaldı" ile "fark edilmemiş kaymadan sonra GPS doğruya döndü" ayırt edilemiyor (B durumu)
- Konum sıçramasının dönüşünde kırmızı alarm yine açılıyor (bilerek: kaçırmaktansa fazladan alarm)
- Arıza modeli v2: en hafif batarya arızası (12,5 V) artık yakalanmıyor; AUTO modu denenmedi;
  rüzgâr sadece 6 m/s ile denendi; yük/ağırlık değişimi denenmedi
