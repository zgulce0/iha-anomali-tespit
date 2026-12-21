# Toplu test: değerlendirme kuralları

20 Aralık 2026'da, **uçuşlardan önce** yazıldı. Sonuçlar görüldükten sonra bu kurallar değiştirilmez.
Bir kural değişmek zorunda kalırsa raporda iki sonuç da (eski kuralla ve yeni kuralla) yazılır ve nedeni açıklanır.

## Uçuşlar

`exporter/toplu_test.py` ile, hepsi `OPTIK=1`, exporter açık. Her küme iki kez: bir kez rüzgârsız, bir kez
`ruzgar=6` (6 m/sn, 45°, esinti 2).

| Küme | İçerik |
|---|---|
| temiz | Saldırısız, rota 1 tur |
| tek_a | GPS sıçraması 10 m · GPS yavaş kayma 0,5 m/sn · yükseklik sıçraması 10 m · motor 3 %85 |
| tek_b | GPS tutarlı kayma 1 m/sn · yükseklik yavaş kayma 0,5 m/sn · mesafe sensörü 2 katı |
| karisik | Yavaş kaymanın üstüne sıçrama · yatay ve yükseklik birlikte (10 m + 10 m) · motor 3 %85 ve GPS sıçraması 10 m |

İlk saldırıdan önce 60 sn normal uçuş; her saldırı 30 sn (kaymalar 40 sn); her saldırıdan sonra 90 sn normal uçuş.
Saldırıların sırası her uçuşta karıştırılır.

## Dedektörler ve alarm tanımı

Kaynak: `_alarmlar.csv` (exporter'ın metrikleri, saniyede 2 okuma). Sadece kırmızı alarm "alarm" sayılır;
sarı uyarılar ayrıca sayılır ama recall ve precision hesabına girmez.

| Dedektör | Alarm | Kaynak bilgisi |
|---|---|---|
| Arıza modeli | `model_alarm = 1` | – |
| Kalman (GPS spoofing, yükseklik dahil) | `kalman_alarm = 1` | – |
| GPS–kamera–ivmeölçer | `kamera_alarm = 1` | `kamera_gps / kamera_kamera / kamera_belirsiz` |
| Yükseklik üçgeni | `ucgen_seviye = 3` | `ucgen_gps / ucgen_baro / ucgen_mesafe` |

Jamming alarmı bu testte beklenmez; çıkarsa yanlış alarm sayılır.

## Hangi saldırıyı hangi dedektör yakalamalı (beklenen)

| Saldırı | Beklenen dedektörler | Doğru kaynak |
|---|---|---|
| gps_sicrama_10m, gps_kayma_0.5ms, gps_tutarli_1ms | Kalman, GPS–kamera | GPS (kamera kontrolü) |
| yuk_sicrama_10m, yuk_kayma_0.5ms | Kalman, yükseklik üçgeni | GPS (üçgen) |
| mesafe_2kat | yükseklik üçgeni | mesafe (üçgen) |
| motor3_0.85 | arıza modeli | – |
| kayma_ustune_sicrama | Kalman, GPS–kamera | GPS |
| yatay_ve_yukseklik_10m | Kalman, GPS–kamera, yükseklik üçgeni | GPS |
| motor3_ve_gps_sicrama | arıza modeli **ve** (Kalman ya da GPS–kamera) | GPS |

## Ölçüler

1. **Saldırı penceresi:** `etiket` sütununun saldırı adını gösterdiği aralık [başlangıç, bitiş].
2. **Yakalandı:** beklenen dedektörlerden en az birinin alarmı [başlangıç, bitiş + 10 sn] içinde 0'dan 1'e geçti.
   Saldırı başladığında alarm zaten açıksa o deneme "belirsiz" sayılır ve ayrıca yazılır.
   Motor + GPS karışık saldırıda iki parça ayrı ayrı değerlendirilir (arıza yakalandı mı, GPS saldırısı yakalandı mı).
3. **Recall (sistem):** yakalanan saldırı / toplam saldırı. **Recall (dedektör):** o dedektörün beklendiği
   saldırılardan yakaladığı oran.
4. **Yakalama süresi:** ilk alarm anı − saldırı başlangıcı (sn); saldırı türü başına ortanca ve en büyük.
5. **Alarm olayı:** bir dedektörün alarmının 0'dan 1'e geçtiği andan 1'den 0'a geçtiği ana kadar.
6. **Doğru alarm:** olayın başlangıcı, o dedektörün beklendiği bir saldırının [başlangıç, bitiş + 60 sn] aralığında.
   (60 sn: alarmların saldırıdan sonra açık kaldığı ölçülmüş süreler; Kalman ~30 sn, kamera ~60 sn, üçgen ~25 sn.)
   Değilse **yanlış alarm** (beklenmediği bir saldırı sırasında çalan dedektör de yanlış alarm sayılır).
7. **Precision (dedektör):** doğru alarm olayı / bütün alarm olayları. **F1** = 2·P·R / (P + R).
   Recall saldırı başına, precision alarm olayı başınadır (olay tabanlı değerlendirmede olağan); raporda böyle yazılır.
8. **Saatte yanlış alarm:** yanlış alarm olayı / dedektörün çalıştığı (`*_aktif = 1`) ve hiçbir saldırı penceresinin
   [başlangıç, bitiş + 60 sn] içinde olmayan süre.
9. **Kaynak doğruluğu** (GPS–kamera ve üçgen): yakalanan saldırıda, alarm sırasındaki ilk kararın doğru sensörü göstermesi
   ve alarm boyunca en az bir kez doğru sensörü göstermesi (ikisi ayrı yazılır).
10. **Karışık saldırılarda ek soru:** bir saldırı diğerinin tespitini engelledi mi? (Ör. motor + GPS'te arıza modeli
    hâlâ alarm verdi mi; yatay + yükseklikte üçgen ve Kalman ikisi de gördü mü.)

## Raporlanacak sınırlar

- SITL; GPS, kamera, barometre ve ivmeölçer simülasyonda gerçek cihazlardan temiz.
- Her saldırı türünden az deneme var (2 uçuş x 1); oranlar küçük örneklemden. Raporda deneme sayısı her oranın yanında yazılır.
- Saldırı büyüklükleri tek (10 m, 0,5 m/sn, 1 m/sn); daha küçük saldırılar önceki testlerde ölçüldü (Kalman toplu testi,
  kamera kayıt testi, yükseklik üçgeni analizi).

## Ek: barometre arızası kümesi (21 Aralık 2026, uçuşlardan önce yazıldı)

Neden: Yükseklik üçgeninin asıl işi, ArduPilot'un yükseklik için kullandığı barometreyi denetlemek. Önceki 16 uçuşta
barometre arızası yoktu (sadece kayıt üzerinde, 11 Aralık analizinde denenmişti). Barometre radyo sinyaliyle
kandırılamaz; bu bir **arıza** testidir (sensör bozulması, basınç değişimi, tıkanma), saldırı değil.

| Küme | İçerik |
|---|---|
| baro | Barometre 10 m düşük okur (ani, 30 sn) · barometre 0,5 m/sn hızla düşük okumaya kayar (40 sn, sonunda 20 m) |

- `SIM_BARO_GLITCH` ve `SIM_BAR2_GLITCH` birlikte (SITL'de 2 barometre var). Yavaş kayma, GPS'teki gibi 0,5 sn'de bir
  güncellenen GLITCH ile yapılır (`SIM_BARO_DRIFT` geri alınamadığı için kullanılmaz).
- Sadece düşük okutma: otopilot kendini alçakta sanıp yükselir (drone alçalmaz).
- 4 uçuş: 2 rüzgârsız, 2 `ruzgar=6`. Zamanlama ve sıra karıştırma diğer kümelerle aynı.

Değerlendirme yukarıdaki kurallarla aynı, ek olarak:

| Arıza | Beklenen dedektör | Doğru kaynak |
|---|---|---|
| baro_sicrama_10m, baro_kayma_0.5ms | yükseklik üçgeni | barometre |

- Kalman, model, kamera ya da jamming bu pencerelerde alarm verirse yanlış alarm sayılır (kural 6).
  Kalman alarmı ayrıca "yanlış sensörü suçladı" diye yazılır: Kalman'ın yükseklik dedektörü barometreyi doğru kabul eder.
- Ek ölçüm (dedektör sonucu değil): drone'un gerçek yüksekliği (simülatör) arıza boyunca ne kadar değişti.
- Önceki 16 uçuşun sonuçları bu ekle değişmez (ek sadece yeni saldırı adlarını tanımlar).
- Sınır: iki barometre birlikte bozuluyor. Tek barometre bozulduğunda ArduPilot'un yedeğe geçip geçmediği denenmiyor.
