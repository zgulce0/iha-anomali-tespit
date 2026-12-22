# Zorlama testi ve düzeltmeler (21–22 Aralık 2026)

Sistemi, kullanıcının bilgisayarından bağımsız ikinci bir ortamda baştan kurup zorladık: aynı ArduPilot sürümü
(4b26f2663d, SITL), aynı repo (c173b73), aynı Prometheus kuralları ve Alertmanager zamanlaması. Telegram yerine
Alertmanager'ın gönderdiği her bildirimi kaydeden yerel bir alıcı kullanıldı (token yok). Ekran görüntüleri başsız
(headless) Chrome ile alındı. Senaryoların beklentileri uçuşlardan önce yazıldı.

## 1. Tekrar üretim

5 uçuş (tek_a, tek_b, karisik, baro, temiz): 13/13 saldırı ve arıza yakalandı, tespit süreleri kullanıcının
20 uçuşuyla en fazla 0,5 sn farklı (ör. yavaş yükseklik kayması: üçgen 6,0 sn, Kalman 24,0 sn), üçgen 7/7 doğru
sensör. Barometre uçuşunda Telegram yerine geçen alıcıya sadece "Barometre şüpheli" gitti.

## 2. Zorlama senaryoları

| # | Senaryo | Beklenen | Sonuç |
|---|---|---|---|
| Z1 | GPS yüksekliği +10 m ve barometre -10 m birlikte | Üçgen "belli değil" ya da GPS; GPS mesajı gitmeli | Üçgen 51 sn "belli değil" (sarı); çelişki kuralı devreye girmedi; GPS spoofing bildirimi gitti |
| Z2 | Barometre -10 m, 10. sn'de üstüne yatay GPS +10 m | Çelişki kapanmalı, GPS mesajı gitmeli | Kalman yatayı da görünce çelişki 11. sn'de kapandı (bildirim, aşağıdaki Alertmanager sorunu yüzünden gitmedi) |
| Z3 | Barometre arızası biter bitmez (15 sn sonra) GPS yükseklik saldırısı | Üçgen GPS demeli, GPS mesajı gitmeli | Üçgen 6,5 sn'de GPS'e geçti, çelişki kapandı |
| Z4 | Mesafe sensörü menzil dışı (barometre -35 m ile yükseltme) | Yanlış kırmızı yok | **Sonuçsuz**: ilk denemede test betiğinin düşme koruması uçuşu durdurdu, ikincisinde drone yükselmedi |
| Z5 | GPS tamamen kesik 20 sn | Çökme yok, jamming görünmeli | Jamming alarmı 0,5 sn'de; ArduPilot EKF failsafe ile indi |
| Z6 | İki barometre tamamen kesik 20 sn | Çökme yok, yanlış alarm yok | Çökme ve yanlış alarm yok; barometre son değerde donduğu ve drone yüksekliği değişmediği için üçgen bir şey görmedi |
| Z7 | Uçuş ortasında exporter 15 sn kapanıp açılır | Üçgen o uçuşta kapalı kalır (tasarım) | Öyle oldu; sonraki barometre arızasında Kalman GPS'i suçladı ve GPS spoofing bildirimi gitti |
| Z8 | Arıza sırasında Prometheus 60 sn kapalı | Hiçbir yer göstermez (zafiyet adayı) | Doğrulandı: arıza hiç bildirilmedi, hiçbir yerde uyarı yoktu |
| Z9 | Uzun temiz uçuş, 1-30 m yükseklik manevrası, rüzgâr 10 m/sn | Kırmızı yanlış alarm olmamalı | Model 17 kısa yanlış alarm (1-5,5 sn, ekranda; Telegram'a 0), kamera 2 yanlış alarm (1'i Telegram'a gitti); Kalman ve üçgen 0 |
| Z10 | Exporter'ın portuna tek tek bozuk mesaj (NaN, 0, eksi basınç; mesafe 0 / 65535; GPS 0,0; NaN tutum ve akış) | Çökme yok, kalıcı bozulma yok | Çökme yok. **İki kalıcı bozulma**: NaN optik akış kamera-ivmeölçer kontrolünü uçuş sonuna kadar NaN bıraktı; zaman damgası ileri sıçramış tek GPS mesajı Kalman alarmını ~8 dk açık tuttu (iniş ve sonraki uçuşa taştı) |

## 3. Bildirim zinciri: Alertmanager gruplaması

`alertmanager.yml`'de `group_by` yoktu: bütün alarmlar tek grupta toplanıyor, grup dakikada bir gönderiyordu.

| | Eski ayar | Yeni ayar (`group_by: ['alertname','karar']`, `group_interval: 10s`) |
|---|---|---|
| Prometheus'ta kırmızıya dönen alarm | 34 | 7 |
| ALARM bildirimi giden | 21 (13 hiç gitmedi) | 7 |
| Gecikme | 5-45 sn | 5 sn |
| BİTTİ bildirimi | aynı alarm için 8 kereye kadar | her alarm için 1 |

Neden: 25-55 sn süren bir alarm, dakikalık iki gönderimin arasına düşünce gönderim anında zaten bitmiş oluyor.

(Aynı gün sonra: gruplama `['drone_id', 'olay']` oldu ve Telegram kuralları olay başına teke indi; bkz. `docs/olay_bildirimi.md`.)
Ayrı bir denemede (aynı alarm dizisi, üç ayar) eski ayarla 6 alarmdan 1'i, yeni ayarla 6'sı da 5 sn'de gitti.

## 4. Yapılan düzeltmeler (22 Aralık)

| Düzeltme | Dosya | Doğrulama |
|---|---|---|
| Alertmanager gruplama | `monitoring/alertmanager.yml.example` (kullanıcı kendi `alertmanager.yml`'sine 2 satır ekler) | Yukarıdaki tablo |
| "Exporter kapalı" alarmı (sadece araç son 2 dk havadaysa) | `monitoring/alerts.yml` | promtool testi; canlıda exporter havada kapatılınca 26 sn'de bildirim |
| "Drone bağlantısı koptu" alarmı (sadece araç son 2 dk havadaysa) | `monitoring/alerts.yml` | promtool testi; canlıda MAVProxy kapatılınca 27 sn'de bildirim |
| Bildirim zinciri gözcüsü: Prometheus / Alertmanager kapalı ya da gönderim hatalıysa ekranda "TELEGRAM ÇALIŞMIYOR" | `exporter/bildirim_izle.py`, ekranlar | Canlıda Prometheus kapatılınca ekran 5 sn'de kırmızı, açılınca 7 sn'de yeşil |
| Geçersiz mesajlar işlenmez, sayılır (NaN/sonsuz, eksi/sıfır basınç, 3D fix'te 0,0 konum, GPS zaman sıçraması) | `exporter/exporter.py` (`drone_invalid_messages`) | Z10 tekrarı: kalıcı bozulma yok, 7 mesaj reddedildi; normal uçuşta reddedilen mesaj 0 |
| Her yeni uçuşta (motorlar çalışınca) Kalman ve açık alarm kilidi sıfırlanır | `exporter/spoof_tespit.py`, `exporter.py` | Z10 tekrarı |

## 5. Bilinen sınırlar (raporda yazılacak)

- Uçuş ortasında exporter yeniden başlarsa üçgen o uçuşta kapalı kalır; bu sırada bir barometre arızasında Kalman
  GPS'i suçlar ve Telegram'a "GPS spoofing" gider.
- Prometheus ya da Alertmanager kapalıyken Telegram'a hiçbir şey gidemez; bunu sadece operatör ekranı gösterir.
- 10 m/sn rüzgâr (model 6 m/sn ile eğitildi): modelden kısa yanlış alarmlar (ekranda), kamera kontrolünden yanlış alarm.
- Kamera kontrolü yaklaşık 10 m için ayarlı; 20-39 m'de yanlış alarm verebiliyor.
- Barometre tamamen kesilip son değerde donarsa üçgen bunu görmez (drone yüksekliği değişmedikçe zararsız).
- MAVLink'te kimlik doğrulama yok: geçerli değerli sahte mesajlar reddedilmez (MAVLink imzalama 2. dönem).
- Bağlantı kesildiğinde sağ paneldeki dedektör satırları son durumlarını ("NORMAL") göstermeye devam ediyor;
  üstteki kutu "BAĞLANTI YOK" diyor.
