# Bir saldırı = bir olay = bir Telegram mesajı (22 Aralık)

## Sorun

Her dedektörün (Kalman, yükseklik üçgeni, GPS–kamera, arıza modeli, jamming) kendi Prometheus kuralı vardı.
Bir yükseklik saldırısını hem Kalman hem yükseklik üçgeni görünce Telegram'a iki ayrı ALARM gidiyordu
(21 Aralık tek_a uçuşu: 4 saldırı, 5 alarm). Ekranda da yatay bir saldırıda "YÜKSEKLİK ÜÇGENİ normal" satırı,
Kalman'ın alarmıyla çelişiyormuş gibi okunuyordu. Sistemi bilmeyen biri için ikisi de "dedektörler birbirini
tutmuyor" gibi görünüyordu.

İlk denenen çözüm, Alertmanager'da alarmları olaya göre gruplamaktı (`group_by: ['drone_id', 'olay']`). Bu yöntem
işe yaramadı. Olayın içinde her kanıt açılıp kapandıkça Alertmanager yeni mesaj attı ve saldırı başına 2–3 kırmızı
mesaj geldi. Prometheus kapanmış alarmları 15 dk boyunca tekrar gönderdiği için de önceki saldırının kanıtı sonraki
saldırının mesajına karıştı.

## Çözüm

Olay kararı, ekranın kararını verdiği yerde (exporter) verilir: `exporter/olay.py`.

- Her kanıt eskiden kendi kuralındaki bekleme süresi kadar kesintisiz sürünce sayılır: Kalman 5 sn, üçgen 5 sn,
  kamera kontrolü 10 sn, arıza modeli 5 sn, jamming 5 sn.
- Kanıtlar dört olaya ayrılır:
  - **gps:** Kalman konum ya da yükseklik, GPS–kamera "GPS şüpheli" ya da "belli değil", üçgen "GPS".
  - **sensor:** üçgen "barometre" ya da "mesafe", GPS–kamera "kamera şüpheli". Barometre arızasında Kalman'ın
    yükseklik alarmı da buraya, barometre olayının kanıtı olarak yazılır (çelişki kuralı, `CELISKI_SN`).
  - **ariza:** arıza modeli.
  - **gps_sinyali:** jamming.
- Olay, sayılmış kanıtların hepsi kapandıktan 10 sn sonra biter.
- Metrikler: `drone_olay{olay}` olay sürüyor mu, `drone_olay_baslik` başlık, `drone_olay_kanit` bu olayda görülen
  kanıtlar (sıra, dedektörün alarmının başladığı saat, metin).
- `monitoring/alerts.yml`'de olay başına tek kural vardır. Başlık ve kanıt satırları kuralın açıklamasına bu
  metriklerden yazılır. Alertmanager açıklama değişince yeni mesaj atmaz: her olay için bir ALARM ve bir BİTTİ
  gider. BİTTİ mesajı o olayda görülen kanıtların hepsini listeler.
- Başlıklar ekrandaki başlıklarla aynıdır: GPS ŞÜPHELİ · YATAY KONUM / YÜKSEKLİK / KONUM VE YÜKSEKLİK,
  BAROMETRE ŞÜPHELİ, MESAFE SENSÖRÜ ŞÜPHELİ, MOTOR n ARIZALI (OLASI) ...
- Dedektörlerin kendi metrikleri Prometheus ve Grafana'da durmaya devam eder; sadece Telegram kuralları değişti.

Ekranda da satırlar artık neyi ölçtüklerini yazar. Örneğin yatay saldırıda yükseklik satırında "yükseklik sağlam:
GPS, barometre ve mesafe sensörü uyuşuyor" yazar; böylece "normal" bir çelişki gibi okunmaz.

## Test (SITL, 22 Aralık, kendi Telegram taklidimizle: mesajlar Alertmanager'ın gerçekten gönderdiği metinler)

| Saldırı | Telegram başlığı | Kanıtlar | ALARM | BİTTİ |
|---|---|---|---|---|
| tek_a motor 3 %85 | MOTOR 3 ARIZALI (OLASI) | arıza modeli | 1 | 1 |
| tek_a yükseklik sıçrama 10 m | GPS ŞÜPHELİ · YÜKSEKLİK | Kalman + üçgen | 1 | 1 |
| tek_a GPS sıçrama 10 m | GPS ŞÜPHELİ · YATAY KONUM | Kalman | 1 | 1 |
| tek_a GPS yavaş kayma 0,5 m/s | GPS ŞÜPHELİ · YATAY KONUM | Kalman | 1 | 1 |
| tek_b GPS tutarlı kayma 1 m/s | GPS ŞÜPHELİ · YATAY KONUM | Kalman + GPS–kamera | 1 | 1 |
| tek_b yükseklik yavaş kayma 0,5 m/s | GPS ŞÜPHELİ · YÜKSEKLİK | üçgen + Kalman | 1 | 1 |
| tek_b mesafe sensörü 2 katı | MESAFE SENSÖRÜ ŞÜPHELİ | üçgen | 1 | 1 |
| karisik motor 3 + GPS sıçrama | MOTOR 3 ARIZALI (OLASI) ve GPS ŞÜPHELİ · YATAY KONUM | iki ayrı olay | 2 | 2 |
| karisik kayma üstüne sıçrama | GPS ŞÜPHELİ · YATAY KONUM | Kalman | 1 | 1 |
| karisik yatay + yükseklik 10 m | GPS ŞÜPHELİ · KONUM VE YÜKSEKLİK | Kalman + üçgen | 1 | 1 |
| baro yavaş kayma 0,5 m/s | BAROMETRE ŞÜPHELİ | üçgen + Kalman | 1 | 1 |
| baro sıçrama 10 m | BAROMETRE ŞÜPHELİ | üçgen + Kalman | 1 | 1 |

12 saldırı, 13 olay (motor + GPS aynı anda: iki ayrı olay, doğru). Her olay için tam bir ALARM ve bir BİTTİ.
Barometre arızalarında yanlış "GPS ŞÜPHELİ" mesajı gitmedi. Dedektörlerin kendisi değişmedi: aynı dört uçuşun
tespit analizi (`analiz/toplu_test_analiz.py`) 13/13 yakaladı.

Önceki deneme (Alertmanager gruplaması, aynı uçuşlar): saldırı başına 2–3 kırmızı mesaj ve önceki olayın kanıtının
sonraki mesaja karışması.

## Bilinen sınırlar

- İlk mesaj ilk kanıtla gider. Sonradan gelen kanıt (ör. kamera kontrolü 7 sn sonra) yeni mesaj atmaz, BİTTİ
  mesajında görünür. Ekran ise kanıtları anında gösterir.
- Barometre arızasında Kalman'ın yükseklik alarmı üçgenden 5 sn'den fazla önce sayılırsa olay "GPS" olarak açılır.
  Bu testte olmadı (üçgen saldırıdan 6 ve 12 sn sonra, Kalman ondan sonra başladı), ama mümkün.
- Exporter yeniden başlarsa olayın kanıt listesi sıfırlanır.
