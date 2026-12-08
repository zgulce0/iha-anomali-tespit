# Yapılacaklar (finale kadar)

Finaller 28 Aralık 2026'da başlıyor. Sıra: belirsiz ve büyük iş önce, rapor her hafta biraz.

## 1. hafta (8–14 Aralık)
- [ ] Optical flow: SITL'de sanal kamera ve mesafe sensörünü açmak, mesajları görmek (`OPTIK=1 scripts/baslat.sh`, `analiz/optik_bak.py`)
- [ ] Optical flow: kamera hızı ile GPS hızını karşılaştıran yeni test
- [ ] Mor anomali iğnesi: GPS dönüşünden ~2 sn sonra arıza modeli alarm verdi (demo 8, 8 Aralık), nedenini bul
- [ ] Rapor: "Temel kavramlar" bölümü (ArduPilot, MAVLink, SITL, MAVProxy, GPS, spoofing, jamming; görsellerle)

## 2. hafta (15–21 Aralık)
- [ ] Optical flow ile yeni toplu test uçuşu ve analiz; karışık saldırılar da bu teste konacak
  (sıçrama + kayma üst üste, yatay + yükseklik birlikte, kayma sırasında sıçrama)
- [ ] Demo için ArduPilot sürüklemesini kapatma seçeneği (önce denenecek: `AHRS_EKF_TYPE`)
- [ ] Harita: sarı uyarı açıkken "sistemin tahmini" notu çıkarsın; "GPS DÜZELDİ" panelinde yanlış "en büyük hata" özeti
- [ ] Yükseklik için de sarı uyarı (kalıcı yükseklik sıçraması)
- [ ] Rapor: tespit bölümü (modeller, testler, sınırlar nereden geliyor, ölçümler)

## 3. hafta (22–27 Aralık)
- [ ] Demo hikâyesi: görev uçuşu (rota), saldırgan paneli, operatör kararı (Bekle / Eve dön / İn düğmeleri; karar operatörde)
- [ ] Operatör ekranı "ileri seviye": harita + durum tek ekranda, GPS ve kamera hızı yan yana, güven durumu, eylem düğmeleri, olay zaman çizelgesi, görev özeti
- [ ] İnternetsiz çalışan basit harita yedeği (final salonunda internet olmayabilir)
- [ ] Sunum ve doküman güncellemesi: sarı uyarı, hız notu, ayırt edilemeyen durum (B), bu ayın bulguları
- [ ] Rapor: kalan bölümler; demo provası

## Zaman kalırsa
- [ ] MAVLink saldırıları (küçük kapsam)

## Bekleyen kararlar
- GPS güven puanı (öneri: gerek yok)
- Çevrimdışı harita (öneri: basit yedek, 3. hafta)
- Daire uçuşu için "belirsiz" alarm kuralı

## 2. döneme
- Karar ve tepki mekanizması (otomatik)
- Operatörün "kontrol ettim" düğmesiyle sarı uyarıyı kaldırması

## Bilinen sınırlar (raporda yazılacak)
- 0,2 m/s tutarlı kayma yakalanmıyor (hız testi sınırın altında kalıyor) → optical flow
- "GPS sıçrayıp kaldı" ile "fark edilmemiş kaymadan sonra GPS doğruya döndü" ayırt edilemiyor (B durumu) → optical flow
- Konum sıçramasının dönüşünde kırmızı alarm yine açılıyor (bilerek: kaçırmaktansa fazladan alarm)
