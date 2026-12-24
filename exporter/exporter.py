from pymavlink import mavutil
from prometheus_client import start_http_server, Gauge
import math
import os
import time
from collections import deque
from datetime import datetime

from anomali_model import MahalanobisModeli, AnomaliDedektoru
from aciklama import Aciklayici
from ekran import EkranDurumu, sunucu_baslat
from spoof_tespit import SpoofIzleyici, spoofing_aciklama, kayik_aciklama
from harita import HaritaDurumu, mesafe_m
from bildirim_izle import GOZCU as BILDIRIM_GOZCUSU
from olay import OlayIzleyici
from kamera_tespit import KameraIzleyici, kamera_aciklama, kamera_ozet, gps_birlesik, GK_ESIK, PENCERE_AD, KARARLAR
from spoof_tespit import basinc_yukseklik
from yukseklik_tespit import (YukseklikUcgeni, yukseklik_aciklama, yukseklik_ozet, KENARLAR as YUK_KENARLAR,
                              KENAR_AD as YUK_KENAR_AD, KARAR_BASLIK as YUK_BASLIK, ESIK as YUK_ESIK, KONTROLLER as YUK_KONTROLLER,
                              KONTROL_AD as YUK_KONTROL_AD)

# --- Prometheus metriklerini tanımla ---

batarya_voltaji = Gauge('drone_battery_voltage', 'Batarya voltajı (V)', ['drone_id'])
batarya_yuzdesi = Gauge('drone_battery_remaining', 'Kalan batarya yüzdesi', ['drone_id'])
irtifa = Gauge('drone_altitude', 'Yerden irtifa (m)', ['drone_id'])
yer_hizi = Gauge('drone_groundspeed', 'Yer hızı (m/s)', ['drone_id'])
gps_uydu = Gauge('drone_gps_satellites', 'GPS uydu sayısı (numSV)', ['drone_id'])
gps_hdop = Gauge('drone_gps_hdop', 'GPS yatay doğruluk (HDOP)', ['drone_id'])
gps_fix = Gauge('drone_gps_fix_type', 'GPS fix tipi (0-1 = fix yok, 3+ = 3D fix)', ['drone_id'])
gps_jamming = Gauge('drone_gps_jamming_alarm', 'GPS jamming alarmı (1=jamming şüphesi)', ['drone_id'])
baglanti_durumu = Gauge('drone_connected', 'Bağlantı durumu (1=bağlı, 0=değil)', ['drone_id'])

# GPS spoofing (kendi Kalman filtremiz, exporter/spoof_tespit.py)
spoof_alarm = Gauge('drone_gps_spoofing_alarm', 'GPS spoofing alarmı (1=spoofing şüphesi)', ['drone_id'])
spoof_aktif = Gauge('drone_gps_spoofing_active', 'Spoofing izlemesi çalışıyor mu (1=evet, 0=kapı kapalı)', ['drone_id'])
spoof_nis = Gauge('drone_gps_spoof_nis', 'GPS konum yeniliği NIS, son 5 sn en yüksek (chi-kare, sınır 9.21)', ['drone_id'])
spoof_nis_v = Gauge('drone_gps_spoof_nis_vel', 'GPS hız yeniliği NIS, son 5 sn en yüksek (chi-kare, sınır 27.63, tek ölçüm)', ['drone_id'])
spoof_kayma = Gauge('drone_gps_spoof_drift_m', 'Kestirilen GPS sapması, son 5 sn en yüksek (m, sınır ~7.3)', ['drone_id'])
spoof_nis_z = Gauge('drone_gps_spoof_nis_alt', 'GPS yükseklik yeniliği NIS, son 5 sn en yüksek (chi-kare 1 sd, sınır 6.63)', ['drone_id'])
# Sarı uyarı: GPS sıçraması geri alınmadı (m; 0 = uyarı yok). Telegram kuralı YOK, sadece ekran ve Grafana.
spoof_kayik = Gauge('drone_gps_spoof_unreverted_m', 'Geri alınmamış GPS sıçraması ya da hesaplanan kayma (m, 0=yok; sarı uyarı, sınır ~7.3)', ['drone_id'])
spoof_kayik_v = Gauge('drone_gps_spoof_drift_rate_ms', 'Sarı uyarı: GPS hızındaki açıklanamayan değişim (m/s, 0=yok)', ['drone_id'])
# 22 Aralık: geçersiz değerli (NaN, sonsuz, 3D fix'te 0,0 konum) ya da zamanı tutarsız mesajlar işlenmez, sayılır
gecersiz_mesaj = Gauge('drone_invalid_messages', 'Reddedilen MAVLink mesajı sayısı (exporter açıldığından beri): '
                       'NaN/sonsuz değer, 3D fix ile 0,0 konum, GPS zaman damgası sıçraması', ['drone_id', 'tur'])
# 22 Aralık: olay kararı (exporter/olay.py). Telegram kuralları bunlara bakar: her olay için 1 ALARM + 1 BİTTİ.
olay_g = Gauge('drone_olay', 'Olay sürüyor mu (1=evet). olay: gps, sensor, ariza, gps_sinyali', ['drone_id', 'olay'])
olay_baslik_g = Gauge('drone_olay_baslik', 'Sürmekte olan olayın başlığı (etikette)', ['drone_id', 'olay', 'baslik'])
olay_kanit_g = Gauge('drone_olay_kanit', 'Bu olayda görülen kanıtlar (etikette; 1=sürüyor, 0=kapandı)',
                     ['drone_id', 'olay', 'sira', 'saat', 'metin'])
spoof_celiski = Gauge('drone_gps_spoofing_alt_conflict', "Kalman'ın sadece yükseklik alarmı ile yükseklik üçgeni çelişiyor: "
                      "üçgen son 30 sn içinde kırmızıda 'barometre' dedi (1=evet; ekran ve Telegram barometreyi gösterir, "
                      "GPS olayı açılmaz)", ['drone_id'])
spoof_fark_z = Gauge('drone_gps_spoof_alt_diff_m', 'Kestirilen GPS-barometre yükseklik farkı (mutlak), son 5 sn en yüksek (m, sınır ~11.7)', ['drone_id'])

# Anomali modeli (Mahalanobis): normal uçuştan ne kadar uzak?
anomali_skor = Gauge('drone_anomaly_score', 'Modelin skoru: mesafe / alarm eşiği (1.0 = sınır, üstü anomali)', ['drone_id'])
anomali_alarm = Gauge('drone_anomaly_alarm', 'Donanım anomali alarmı (1=alarm)', ['drone_id'])
anomali_aktif = Gauge('drone_anomaly_active', 'Model şu an karar veriyor mu (1=evet, 0=kapı kapalı)', ['drone_id'])
# Alarm sırasında arızanın türü. 5 seri her zaman var; alarmdayken sadece biri 1, diğerleri 0.
anomali_tur = Gauge('drone_anomaly_type', 'Arıza türü (1=alarm şu an bu türde, 0=değil)', ['drone_id', 'tur'])
TURLER = ['batarya', 'motor1', 'motor2', 'motor3', 'motor4']

# GPS - kamera - ivmeolcer karsilastirmasi (exporter/kamera_tespit.py). Kamera yalnizca OPTIK=1 ile acilan
# sistemde vardir; yoksa 'aktif' 0 kalir ve alarm verilmez.
kamera_aktif = Gauge('drone_flow_active', 'GPS-kamera karşılaştırması çalışıyor mu (1=evet, 0=kamera yok ya da koşul sağlanmıyor)', ['drone_id'])
kamera_fark = Gauge('drone_flow_gps_diff_ratio', 'GPS-kamera hız farkı / eşik, pencere başına (1.0 = sınır)', ['drone_id', 'pencere'])
kamera_gi = Gauge('drone_flow_gps_imu_change', 'GPS hız değişimi ile ivmeölçer farkı, 2 sn (m/s, sınır 0.24)', ['drone_id'])
kamera_ki = Gauge('drone_flow_cam_imu_change', 'Kamera hız değişimi ile ivmeölçer farkı, 3 sn (m/s, sınır 0.80)', ['drone_id'])
kamera_alarm = Gauge('drone_flow_alarm', 'GPS hızı ile kamera hızı uyuşmuyor (1=alarm)', ['drone_id'])
# Alarm sırasında karar: 3 seri her zaman var, alarmdayken sadece biri 1.
kamera_karar = Gauge('drone_flow_suspect', 'GPS-kamera alarmında karar (1=şu an bu karar): gps / kamera / belirsiz', ['drone_id', 'karar'])

# Yükseklik üçgeni: GPS yüksekliği - barometre - mesafe sensörü (exporter/yukseklik_tespit.py). Sadece mesafe
# sensörü olan sistemde (OPTIK=1). Kırmızı kararlar (gps / baro / mesafe) Telegram'a gider; 'belli_degil' sarı,
# 'mesafe_gecersiz' bilgi: ikisi sadece ekranda.
yuk_aktif = Gauge('drone_alt_check_active', 'Yükseklik üçgeni çalışıyor mu (1=evet, 0=yerde / hazır değil / mesafe sensörü yok)', ['drone_id'])
yuk_karar = Gauge('drone_alt_check_suspect', 'Yükseklik üçgeni alarmında karar (1=şu an bu karar): gps / baro / mesafe / belli_degil / mesafe_gecersiz', ['drone_id', 'karar'])
yuk_seviye = Gauge('drone_alt_check_level', 'Yükseklik üçgeni alarm seviyesi: 0=yok, 1=bilgi, 2=sarı, 3=kırmızı (Telegram yalnız 3)', ['drone_id'])
yuk_oran = Gauge('drone_alt_check_ratio', 'Yükseklik üçgeni kenarı: en zor kontrolün değeri / eşik (1.0 = sınır)', ['drone_id', 'kenar'])
YUK_KARARLAR = ('gps', 'baro', 'mesafe', 'gps+baro', 'gps+mesafe', 'baro+mesafe', 'belli_degil', 'mesafe_gecersiz')

DRONE_ID = 'sitl_1'

# v2: hover modeli manevrali ucuslarla da egitildi (analiz/model_egit.py --manevra). v2 dosyasi yoksa v1 kullanilir.
_MODEL_KLASOR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'model')
MODEL_YOLU = os.path.join(_MODEL_KLASOR, 'mahalanobis_v2.json')
if not os.path.exists(MODEL_YOLU):
    MODEL_YOLU = os.path.join(_MODEL_KLASOR, 'mahalanobis_v1.json')
# Eğitim verisi saniyede bir kaydedilmişti; model canlıda da saniyede bir bakar.
KARAR_PERIYODU_SN = 1.0

# "Defter": her değerin SON bilinen hali. Mesajlar farklı zamanlarda geliyor
# (motorlar bir mesajda, batarya başka mesajda), her mesaj sadece kendi satırını
# günceller. Model karar verirken hepsine birlikte bakacak.
# None = henüz hiç gelmedi.
son = {'armed': None, 'irtifa': None, 'voltaj': None, 'akim': None,
       'm1': None, 'm2': None, 'm3': None, 'm4': None,
       'uydu': None, 'fix': None,   # uydu/fix: sadece operatör ekranı için
       'batarya': None, 'hiz': None}   # kalan batarya % ve yer hızı: sadece operatör ekranı için

# Jamming alarmı kilidi: simülatör jamming'li paketleri aralıklı gönderiyor
# (ölçüm: 120 saniyede 481 paketin 138'i şüpheli, yaklaşık %29). Tek pakete
# bakmak yerine, son şüpheli paketten sonra alarmı JAM_TUTMA_SN saniye
# boyunca açık tutuyoruz.
JAM_TUTMA_SN = 10

# 'hazir': GPS'ten ilk sağlıklı (3D fix ve yeterli uydu) paket gelene kadar
# False kalır. Açılışta GPS henüz kilitlenmemişken "fix yok, uydu yok" durumu
# jamming'den ayırt edilemez, o yüzden bu sürede kural alarm üretmez.
# 'son': son şüpheli paketin zamanı (time.monotonic ile), henüz yoksa None.
# time.monotonic geri sarmaz; WSL'in "time moved backwards" saat sıçramalarından
# etkilenmez (time.time etkilenirdi).
jam_durum = {'son': None, 'hazir': False}

# Spoofing alarmı son belirtiden sonra SPOOF_TUTMA_SN saniye açık kalır. Ani sıçramada saldırı sonrası
# sabit kalan kayma testlerde artık görünmez (filtre yeni konuma oturur); onu SARI uyarı gösterir
# (spoof.kayik(): GPS sıçraması geri alınmadı), GPS dönene ya da inişe kadar.
SPOOF_TUTMA_SN = 30
spoof = SpoofIzleyici(kilit_sn=SPOOF_TUTMA_SN)
spoof_durum = {'alarm': False, 'sonuc': None, 'kayik': None}
gps_bolum = {'bas': None, 'kal': False, 'kam': False}   # ekrandaki birleşik GPS alarmı (kamera_tespit.gps_birlesik)
kamera = KameraIzleyici()
kamera_durum = {'alarm': False, 'karar': None}

# Kalman'ın yükseklik testi barometreyi doğru kabul eder (spoof_tespit.IrtifaDedektor): barometre bozulunca
# GPS yüksekliğini suçlar (21 Aralık barometre testi: 8 arızanın 8'inde). Üçgen son CELISKI_SN içinde kırmızıda
# "barometre" dediyse ve Kalman'ın alarmı sadece yükseklikteyse ekran ve Telegram barometreyi gösterir;
# Kalman satırı barometre olayının kanıtı olur (olay.py). 30 sn: testte üçgenin kırmızısı Kalman'dan en çok 9,5 sn önce kapandı.
CELISKI_SN = 30.0
yuk_baro_son = {'an': None, 'ya': None}

# Mesaj geçerliliği (22 Aralık zorlama testi): tek bir NaN optik akış mesajı kamera-ivmeölçer kontrolünü uçuş
# sonuna kadar NaN bırakıyordu; zaman damgası ileri sıçramış tek bir GPS mesajı Kalman alarmını ~8 dk açık
# tutuyordu (alarm süresi GPS zamanıyla hesaplanıyor). Bu mesajlar işlenmez, drone_invalid_messages'te sayılır.
GPS_ZAMAN_GERI_SN = 1.0        # GPS zaman damgası bundan fazla geri giderse
GPS_ZAMAN_ILERI_SN = 5.0       # ya da bundan fazla ileri sıçrarsa mesaj reddedilir
GPS_ZAMAN_YENI_TABAN_N = 10    # art arda bu kadar (~2 sn) tutarsız mesaj gelirse yeni zaman tabanı kabul edilir
                               # (ör. otopilot yeniden başladı): Kalman tamamen sıfırlanır
gecersiz_sayac = {}
gps_zaman = {'son': None, 'atlama': 0}


def _sonlu(*degerler):
    return all(isinstance(v, (int, float)) and math.isfinite(v) for v in degerler)


def mesaj_gecerli(tip, m):
    """İşlenecek mesajın değerleri fiziksel olarak mümkün mü (sadece kesin imkânsızlar reddedilir)."""
    if tip == 'GPS_RAW_INT':
        return not (m.fix_type >= 3 and m.lat == 0 and m.lon == 0)
    if tip == 'SCALED_PRESSURE':
        return _sonlu(m.press_abs) and m.press_abs > 0
    if tip == 'ATTITUDE':
        return _sonlu(m.roll, m.pitch, m.yaw)
    if tip == 'OPTICAL_FLOW':
        return _sonlu(m.flow_comp_m_x, m.flow_comp_m_y)
    return True


def gecersiz_say(tur):
    gecersiz_sayac[tur] = gecersiz_sayac.get(tur, 0) + 1
    gecersiz_mesaj.labels(drone_id=DRONE_ID, tur=tur).set(gecersiz_sayac[tur])
    if gecersiz_sayac[tur] in (1, 10, 100, 1000):
        print(f"{datetime.now():%H:%M:%S} UYARI: geçersiz mesaj reddedildi ({tur}), toplam {gecersiz_sayac[tur]}", flush=True)


def gps_zamani_tutarli(t):
    """GPS_RAW_INT zaman damgası bir öncekiyle tutarlı mı. Tutarsızsa mesaj işlenmez; art arda
    GPS_ZAMAN_YENI_TABAN_N tutarsız mesaj gelirse yeni taban kabul edilir ve Kalman tamamen sıfırlanır."""
    s = gps_zaman['son']
    if s is None or s - GPS_ZAMAN_GERI_SN <= t <= s + GPS_ZAMAN_ILERI_SN:
        gps_zaman.update(son=t, atlama=0)
        return True
    gps_zaman['atlama'] += 1
    if gps_zaman['atlama'] >= GPS_ZAMAN_YENI_TABAN_N:
        print(f"{datetime.now():%H:%M:%S} UYARI: GPS zaman damgası yeni bir tabana geçti ({s:.1f} -> {t:.1f} sn); "
              f"Kalman sıfırlandı", flush=True)
        spoof.tam_sifirla()
        gps_zaman.update(son=t, atlama=0)
        return True
    return False

# Yükseklik üçgeni: her sensörün son değeri ve zamanı. Saniyede 10 kez, son değerlerle bir adım atılır.
# Bir değer bu süreden eskiyse yok sayılır (sensör kesildi): GPS 0,5 sn, barometre / mesafe / tutum 0,3 sn.
yuk = YukseklikUcgeni()
yuk_son = {'gps': (None, 0.0), 'baro': (None, 0.0), 'mesafe': (None, 0.0), 'tutum': ((None, None), 0.0)}
YUK_YAS = {'gps': 0.5, 'baro': 0.3, 'mesafe': 0.3, 'tutum': 0.3}
yuk_durum = {'p0': None, 'sonraki': 0.0, 'mesafe_goruldu': False, 'hata': None, 'alarm': None, 'seviye': None, 'd': None}
YUK_SEVIYE_NO = {None: 0, 'bilgi': 1, 'sari': 2, 'kirmizi': 3}
YUK_SEVIYE_AD = {'kirmizi': 'ALARMI', 'sari': 'UYARISI', 'bilgi': 'BİLGİSİ'}


# Prometheus değerleri birkaç saniyede bir okur; sıçrama anındaki yüksek NIS ise yarım saniye sürer.
# Anlık değer yazılırsa Grafana bu tepeleri kaçırır. Bu yüzden son TEPE_SN saniyenin en yükseği yazılır.
TEPE_SN = 5.0
spoof_gecmis = deque()      # (saat, nis, nis_v, sapma, nis_z, |fark_z|)


def spoof_yaz(sonuc, alarm):
    """sonuc None ise izleme kapalı (yerde, GPS sağlıksız ya da jamming var)."""
    spoof_aktif.labels(drone_id=DRONE_ID).set(0 if sonuc is None else 1)
    spoof_alarm.labels(drone_id=DRONE_ID).set(1 if alarm else 0)
    nan = float('nan')
    if sonuc is None:
        spoof_gecmis.clear()
        for g in (spoof_nis, spoof_nis_v, spoof_kayma, spoof_nis_z, spoof_fark_z):
            g.labels(drone_id=DRONE_ID).set(nan)
        return
    an = time.monotonic()
    spoof_gecmis.append((an, sonuc['nis'], sonuc['nis_v'], sonuc['sapma'], sonuc['nis_z'], abs(sonuc['fark_z'])))
    while spoof_gecmis and spoof_gecmis[0][0] < an - TEPE_SN:
        spoof_gecmis.popleft()
    spoof_nis.labels(drone_id=DRONE_ID).set(max(x[1] for x in spoof_gecmis))
    spoof_nis_v.labels(drone_id=DRONE_ID).set(max(x[2] for x in spoof_gecmis))
    spoof_kayma.labels(drone_id=DRONE_ID).set(max(x[3] for x in spoof_gecmis))
    spoof_nis_z.labels(drone_id=DRONE_ID).set(max(x[4] for x in spoof_gecmis))
    spoof_fark_z.labels(drone_id=DRONE_ID).set(max(x[5] for x in spoof_gecmis))


def anomali_yaz(skor, alarm, tur=None):
    """skor None ise model karar vermiyor (kapı kapalı): alarm yok, skor boş.
    tur: alarm varken arıza türü ('batarya', 'motor1'..'motor4'); alarm yoksa None."""
    anomali_aktif.labels(drone_id=DRONE_ID).set(0 if skor is None else 1)
    anomali_skor.labels(drone_id=DRONE_ID).set(float('nan') if skor is None else skor)
    anomali_alarm.labels(drone_id=DRONE_ID).set(1 if alarm else 0)
    for t in TURLER:
        anomali_tur.labels(drone_id=DRONE_ID, tur=t).set(1 if (alarm and t == tur) else 0)


KARAR_ADI = {'gps': 'GPS şüpheli', 'kamera': 'kamera şüpheli', 'belirsiz': 'kaynak belli değil'}


def kamera_yaz(d):
    """Her OPTICAL_FLOW adımında: Prometheus değerleri ve alarm başlangıç/bitiş/karar değişimi satırları."""
    nan = float('nan')
    kamera_aktif.labels(drone_id=DRONE_ID).set(1 if d['izleniyor'] else 0)
    oranlar = d.get('oranlar') or {}
    for n in GK_ESIK:
        v = oranlar.get(n)
        kamera_fark.labels(drone_id=DRONE_ID, pencere=PENCERE_AD[n]).set(nan if v is None else v)
    gi = (d.get('gi') or {}).get(20)
    kamera_gi.labels(drone_id=DRONE_ID).set(nan if gi is None else gi)
    kamera_ki.labels(drone_id=DRONE_ID).set(nan if d.get('ki') is None else d['ki'])
    kamera_alarm.labels(drone_id=DRONE_ID).set(1 if d['alarm'] else 0)
    for k in KARARLAR:
        kamera_karar.labels(drone_id=DRONE_ID, karar=k).set(1 if (d['alarm'] and d['karar'] == k) else 0)
    simdi = datetime.now()
    if d['alarm'] and not kamera_durum['alarm']:
        _, fark, n = d['tepe']
        print(f"{simdi:%H:%M:%S} GPS-KAMERA ALARMI BAŞLADI | {PENCERE_AD[n]} penceresi: fark {fark:.2f} m/s "
              f"(sınır {GK_ESIK[n]:.2f}) | karar: {KARAR_ADI[d['karar']]}", flush=True)
    elif d['alarm'] and d['karar'] != kamera_durum['karar']:
        print(f"{simdi:%H:%M:%S} GPS-kamera alarmı: karar {KARAR_ADI[d['karar']]} oldu", flush=True)
    elif kamera_durum['alarm'] and not d['alarm']:
        print(f"{simdi:%H:%M:%S} GPS-kamera alarmı bitti" + ("" if d['izleniyor'] else f" (izleme kesildi: {d['sebep']})"),
              flush=True)
    kamera_durum['alarm'], kamera_durum['karar'] = d['alarm'], d['karar']


def spoof_ozet():
    s_ = spoof_durum['sonuc']
    if not spoof.aktif or s_ is None:
        return 'spoof: izleme kapalı'
    return (f"spoof NIS {s_['nis']:.1f} hızNIS {s_['nis_v']:.1f} sapma {s_['sapma']:.1f} m "
            f"yükseklik NIS {s_['nis_z']:.1f} fark {s_['fark_z']:.1f} m"
            + (" ALARM" if spoof_durum['alarm'] else ""))


# Spoofing dedektörü ivmeölçeri (RAW_IMU) ve tutum açılarını (ATTITUDE) sık ister: iki GPS ölçümü
# arasındaki ivmenin ortalaması alınır. Seyrek gelirse ani bir sarsıntı yanlış ölçülür.
# Not: MAVProxy'de "set streamrate -1" yazılmazsa MAVProxy bu hızları kendi değeriyle ezer.
ISTENEN_HIZLAR = {27: 50, 30: 50, 24: 10,     # RAW_IMU, ATTITUDE: 50 Hz; GPS_RAW_INT: 10 Hz
                  29: 10,                     # SCALED_PRESSURE (barometre): yükseklik spoofing testi için
                  # Anomali modelinin girdileri: motor PWM, batarya, yer hızı. MAVProxy'de "set streamrate -1"
                  # iken (baslat.sh bunu ayarlıyor) bunlar istenmezse hiç gelmez ve model karar veremez.
                  36: 4, 147: 4, 74: 4,       # SERVO_OUTPUT_RAW, BATTERY_STATUS, VFR_HUD
                  33: 10, 164: 5,             # harita için: GLOBAL_POSITION_INT 10 Hz, SIMSTATE (gerçek konum, sadece SITL) 5 Hz
                  100: 10, 132: 10}           # GPS-kamera karşılaştırması: OPTICAL_FLOW, DISTANCE_SENSOR (OPTIK=1 ile)


def yuk_adim(an):
    """Yükseklik üçgeni: saniyede 10 adım, her sensörün son değeriyle. Üçgende bir hata olursa sadece üçgen
    kapanır; exporter'ın geri kalanı (model, Kalman, kamera, ekran) çalışmaya devam eder."""
    yuk_durum['sonraki'] = an + 0.1 if an - yuk_durum['sonraki'] > 1.0 else yuk_durum['sonraki'] + 0.1
    if yuk_durum['hata'] is not None:
        return
    nan = float('nan')
    try:
        if not yuk_durum['mesafe_goruldu']:
            d = {'hazir': False, 'sebep': 'mesafe sensörü yok (OPTIK=1 ile başlatılmalı)', 'karar': 'normal', 'alarm': None,
                 'kenarlar': {e: None for e in YUK_KENARLAR}, 'oranlar': {e: None for e in YUK_KENARLAR}}
        else:
            def taze(ad):
                v, t = yuk_son[ad]
                return v if (v is not None and an - t <= YUK_YAS[ad]) else None
            g, b, m, tt = taze('gps'), taze('baro'), taze('mesafe'), taze('tutum')
            roll, pitch = tt if tt is not None else (nan, nan)
            # Jamming sürerken GPS yüksekliği de güvenilmez: üçgene GPS verilmez, üçgen "izlenmiyor" der. İki sensörle
            # (barometre-mesafe) hangisinin yanlış olduğu söylenemez. 24 Aralık: önceden jamming sırasında üçgen
            # GPS'i kullanmayı sürdürüyordu; kamera ve Kalman ise duruyordu (ekranda tutarsız görünüyordu).
            jam = jam_durum['son'] is not None and (an - jam_durum['son']) < JAM_TUTMA_SN
            d = yuk.ornek(an, nan if (g is None or jam) else g, nan if b is None else b, nan if m is None else m,
                          roll, pitch)
            if jam:
                d = dict(d, hazir=False, sebep='GPS jamming şüphesi (GPS yüksekliği güvenilmez)', karar='normal',
                         ham_karar='normal', alarm=None)
            # üçgen mesafe sensörünü suçluyorsa kamera hızı da yanlıştır (optik akış x mesafe): kamera kontrolü
            # dursun. Her üçgen adımında (saniyede 10) bakılır ki kamera kendi yanlış alarmını açmadan dursun.
            if 'mesafe' in str(d.get('karar')) or 'mesafe' in str(d.get('ham_karar')):
                kamera.mesafe_supheli(an)
        yuk_durum['d'] = d
        yuk_yaz(d)
    except Exception as hata:               # üçgen kapanır, exporter durmaz
        yuk_durum['hata'] = f"{type(hata).__name__}: {hata}"
        yuk_durum['d'] = {'hazir': False, 'sebep': 'yazılım hatası, üçgen kapatıldı', 'karar': 'normal', 'alarm': None,
                          'kenarlar': {e: None for e in YUK_KENARLAR}, 'oranlar': {e: None for e in YUK_KENARLAR}}
        print(f"{datetime.now():%H:%M:%S} HATA: yükseklik üçgeni kapatıldı ({yuk_durum['hata']}); "
              "diğer kontroller çalışmaya devam ediyor.", flush=True)
        try:
            yuk_yaz(yuk_durum['d'])
        except Exception:
            pass


def yuk_yaz(d):
    """Prometheus değerleri, /ops verisi ve alarm başlangıç/değişim/bitiş satırları."""
    nan = float('nan')
    yuk_aktif.labels(drone_id=DRONE_ID).set(1 if d.get('hazir') else 0)
    a = d.get('alarm')
    for k in YUK_KARARLAR:
        yuk_karar.labels(drone_id=DRONE_ID, karar=k).set(1 if (a and a['karar'] == k) else 0)
    yuk_seviye.labels(drone_id=DRONE_ID).set(YUK_SEVIYE_NO[a['seviye'] if a else None])
    for e in YUK_KENARLAR:
        v = (d.get('oranlar') or {}).get(e)
        yuk_oran.labels(drone_id=DRONE_ID, kenar=e).set(nan if v is None else v)
    onceki, onceki_sev = yuk_durum['alarm'], yuk_durum['seviye']
    simdi = datetime.now()
    ya = yukseklik_aciklama(d) if a else None
    if a and onceki is None:
        print(f"{simdi:%H:%M:%S} YÜKSEKLİK ÜÇGENİ {YUK_SEVIYE_AD[a['seviye']]} BAŞLADI | {ya['baslik']} | aşan kenarlar: "
              f"{', '.join(YUK_KENAR_AD[e] for e in a['kenarlar_asti']) or '-'}", flush=True)
    elif a and (a['karar'] != onceki or a['seviye'] != onceki_sev):
        print(f"{simdi:%H:%M:%S} Yükseklik üçgeni: {ya['baslik']}"
              + (" (sarıdan KIRMIZIYA yükseldi)" if a['seviye'] == 'kirmizi' and onceki_sev != 'kirmizi' else ''), flush=True)
    elif not a and onceki is not None:
        print(f"{simdi:%H:%M:%S} Yükseklik üçgeni alarmı bitti", flush=True)
    yuk_durum['alarm'] = a['karar'] if a else None
    yuk_durum['seviye'] = a['seviye'] if a else None
    harita_yuk['veri'] = dict(d, aciklama=ya,
                             esik={f"{e}_{o}": YUK_ESIK[(e, o)] for e in YUK_KENARLAR for o in YUK_KONTROLLER})


harita_yuk = {'veri': None}      # /ops için son durum (main() harita nesnesine bağlar)
OLAY = OlayIzleyici(olay_g, olay_baslik_g, olay_kanit_g, DRONE_ID)      # Telegram olay kararı (olay.py)


def yuk_aciklama_guvenli():
    d = yuk_durum['d']
    return yukseklik_aciklama(d) if (d and d.get('alarm')) else None


def yuk_sensor_bilgisi(ya, kalman=None, ucgen_acik=True):
    """Barometre ya da mesafe sensörü şüpheli: ekrandaki kırmızı alarm sözlüğü (GPS alarmıyla aynı yer).
    kalman: Kalman'ın yükseklik alarmı da açıksa (çelişki, bkz. CELISKI_SN) onun açıklaması; ucgen_acik=False ise
    üçgen kapandı ama son CELISKI_SN içinde barometre dedi."""
    if kalman is not None:
        u_satir = 'alarm: ' + ya['baslik'].lower() if ucgen_acik else 'kapandı; az önce barometreyi gösterdi'
        k_satir = "alarm: GPS yüksekliği ile barometre uyuşmuyor; üçgen hatanın barometrede olduğunu gösteriyor"
        b = yuk_sensor_bilgisi(ya)
        b['cumle'] = ya['cumle'] + (" Kalman da GPS yüksekliği ile barometrenin uyuşmadığını görüyor; hangisinin "
                                    "yanlış olduğunu üçgen ayırıyor.")
        b['kontroller'] = [['YÜKSEKLİK ÜÇGENİ', u_satir], ['KALMAN', k_satir]]
        b['cipler'] = [['YÜKSEKLİK ÜÇGENİ', u_satir], ['KALMAN', k_satir]] + b['cipler'][1:]
        return b
    return {'tur': 'sensor', 'baslik': ya['baslik'], 'kisa': ya['kisa'], 'cumle': ya['cumle'],
            'oneri': ({'et': 'NOT', 'metin': 'GPS ile mesafe sensörü birbiriyle uyuşuyor. Ekrandaki irtifa barometreden '
                                             'geliyor; irtifa değerine güvenme.',
                       'alt': 'ArduPilot yüksekliği barometreden alıyor (EK3_SRC1_POSZ = 1); bu sensör uçuşu doğrudan etkiler.'}
                      if ya['karar'] == 'baro' else
                      {'et': 'NOT', 'metin': 'GPS yüksekliği sıçramadı; barometre ve mesafe sensörü sıçradı. Ekrandaki '
                                             'irtifa barometreden geliyor; irtifa değerine güvenme.',
                       'alt': 'İki sensör birden: üç sensörden ikisi bozukken karar sıçrama kuralıyla verilir.'}
                      if ya['karar'] == 'baro+mesafe' else
                      {'et': 'NOT', 'metin': 'GPS ile barometre birbiriyle uyuşuyor.',
                       'alt': 'Bu kurulumda ArduPilot mesafe sensörünü yükseklik için kullanmıyor (EK3_RNG_USE_HGT = -1).'}),
            'anons': ya['baslik'] + '.',
            'kontroller': [['YÜKSEKLİK ÜÇGENİ', 'alarm: ' + ya['baslik'].lower()]],
            'cipler': [['YÜKSEKLİK ÜÇGENİ', 'alarm: ' + ya['baslik'].lower()], ['AŞAN KENARLAR',
                       ', '.join(YUK_KENAR_AD[e] for e in ya['kenarlar_asti'])]],
            'sure_sn': int(ya['sure_sn'])}


def yuk_sari_bilgisi(ya):
    """SARI (Telegram'a gitmez): kaynak belli değil, ya da sensör adı var ama fark yavaş oluşmuş (sadece mutlak seviye)."""
    belli = ya['karar'] == 'belli_degil'
    return {'baslik': ya['baslik'], 'kisa': ya['kisa'], 'cumle': ya['cumle'],
            'alt': ('Sarı uyarı; Telegram\'a gönderilmez. Sensör adı veren karar çıkarsa kırmızı alarm olur.' if belli else
                    'Sarı uyarı; Telegram\'a gönderilmez. Fark ani ya da hızlı değişirse aynı olay kırmızıya yükselir.'),
            'oneri': {'et': 'NOT', 'metin': ('Yükseklik sensörleri uyuşmuyor; hangisinin bozuk olduğu belli değil.' if belli else
                                             'Fark yavaş oluştu; sensörün kendi hatası da olabilir, yavaş bir saldırı da.'),
                      'alt': 'Sarı uyarı, Telegram\'a gönderilmez.'},
            'cipler': [['YÜKSEKLİK ÜÇGENİ', 'kaynak belli değil' if belli else 'sarı uyarı: ' + ya['baslik']], ['AŞAN KENARLAR',
                       ', '.join(YUK_KENAR_AD[e] for e in ya['kenarlar_asti'])]]}


def mesaj_hizlarini_iste(baglanti):
    for msg_id, hz in ISTENEN_HIZLAR.items():
        baglanti.mav.command_long_send(baglanti.target_system, baglanti.target_component,
                                       mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                       msg_id, int(1e6 / hz), 0, 0, 0, 0, 0)


def main():
    # Prometheus'un okuyacağı /metrics endpoint'ini başlat (port 8000)
    start_http_server(8000)
    print("Exporter başladı: http://localhost:8000/metrics")

    print("SITL'e bağlanılıyor...")
    baglanti = mavutil.mavlink_connection('udpin:127.0.0.1:14551')
    baglanti.wait_heartbeat()
    print(f"Bağlantı kuruldu! Sistem ID: {baglanti.target_system}")
    mesaj_hizlarini_iste(baglanti)
    son_istek = time.monotonic()
    seyrek_sayac = 0
    baglanti_durumu.labels(drone_id=DRONE_ID).set(1)

    print("Veri okunuyor ve Prometheus metriklerine yazılıyor... (Ctrl+C ile durdur)")
    son_yazdirma = time.monotonic()

    try:
        dedektor = AnomaliDedektoru(MahalanobisModeli.yukle(MODEL_YOLU))
        print("Anomali modeli yüklendi:", os.path.normpath(MODEL_YOLU), flush=True)
    except (OSError, ValueError, KeyError) as hata:
        dedektor = None
        print(f"UYARI: anomali modeli yüklenemedi ({hata}); sadece jamming kuralı çalışacak.")
    # Operatör ekranı (salt okunur web sayfası): http://localhost:8088/
    ekran = None
    harita = HaritaDurumu()
    harita.yukseklik_kaynak = harita_yuk
    if dedektor is not None:
        ekran = EkranDurumu(Aciklayici(dedektor.model), DRONE_ID, os.environ.get('GRAFANA_PANEL_URL', ''))
        _, ekran_port = sunucu_baslat(ekran, harita=harita)
        print(f"Operatör ekranı: http://localhost:{ekran_port}/   3B harita: http://localhost:{ekran_port}/harita")
    BILDIRIM_GOZCUSU.baslat()           # Prometheus / Alertmanager / Telegram zinciri gözcüsü (ekranda gösterilir)
    sonraki_karar = time.monotonic()
    onceki_alarm = False
    son_tur = None          # son verilen kararda alarmın türü (karar verilemezken alarm tutulursa kullanılır)
    model_ozet = 'model: henüz karar yok'

    while True:
        mesaj = baglanti.recv_match(blocking=True, timeout=5)

        if mesaj is None:
            # 5 saniye içinde hiç veri gelmediyse, bağlantı kopmuş olabilir
            baglanti_durumu.labels(drone_id=DRONE_ID).set(0)
            anomali_yaz(None, False)  # veri yokken model de karar veremez
            if ekran is not None:
                ekran.baglanti_yok(datetime.now())
            continue

        baglanti_durumu.labels(drone_id=DRONE_ID).set(1)
        tip = mesaj.get_type()
        if not mesaj_gecerli(tip, mesaj):
            gecersiz_say(tip)
            continue
        if tip == 'GPS_RAW_INT' and mesaj.time_usec and not gps_zamani_tutarli(mesaj.time_usec / 1e6):
            gecersiz_say('GPS_RAW_INT_zaman')
            continue
        if tip in ('SIMSTATE', 'GPS_RAW_INT', 'GLOBAL_POSITION_INT', 'ATTITUDE'):
            harita.mesaj(mesaj)

        if tip == 'BATTERY_STATUS':
            if mesaj.voltages[0] != 65535:  # sentinel değeri hatırlıyoruz
                batarya_voltaji.labels(drone_id=DRONE_ID).set(mesaj.voltages[0] / 1000.0)
                son['voltaj'] = round(mesaj.voltages[0] / 1000.0, 3)
            batarya_yuzdesi.labels(drone_id=DRONE_ID).set(mesaj.battery_remaining)
            son['batarya'] = None if mesaj.battery_remaining == -1 else mesaj.battery_remaining
            # akım: santiamper (cA) gelir, -1 = bilinmiyor
            son['akim'] = None if mesaj.current_battery == -1 else round(mesaj.current_battery / 100.0, 2)

        elif tip == 'GLOBAL_POSITION_INT':
            irtifa.labels(drone_id=DRONE_ID).set(mesaj.relative_alt / 1000.0)
            son['irtifa'] = round(mesaj.relative_alt / 1000.0, 2)

        elif tip == 'VFR_HUD':
            yer_hizi.labels(drone_id=DRONE_ID).set(mesaj.groundspeed)
            son['hiz'] = round(mesaj.groundspeed, 2)

        elif tip == 'HEARTBEAT':
            # Yer istasyonunun (GCS) kalp atışını sayma, sadece drone'unkini
            if mesaj.type != mavutil.mavlink.MAV_TYPE_GCS:
                yeni_armed = 1 if (mesaj.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) else 0
                if yeni_armed == 1 and son['armed'] == 0:
                    # yeni uçuş: önceki uçuştan kalan Kalman alarmı ve durumu taşınmasın (22 Aralık)
                    spoof.tam_sifirla()
                son['armed'] = yeni_armed

        elif tip == 'SERVO_OUTPUT_RAW':
            # 4 motorun PWM değeri (1000 = durgun, 2000 = tam güç)
            son['m1'] = mesaj.servo1_raw
            son['m2'] = mesaj.servo2_raw
            son['m3'] = mesaj.servo3_raw
            son['m4'] = mesaj.servo4_raw

        elif tip == 'GPS_RAW_INT':
            uydu = mesaj.satellites_visible
            gps_uydu.labels(drone_id=DRONE_ID).set(0 if uydu == 255 else uydu)
            son['uydu'] = 0 if uydu == 255 else uydu
            son['fix'] = mesaj.fix_type
            hdop = mesaj.eph / 100.0
            gps_hdop.labels(drone_id=DRONE_ID).set(99.99 if mesaj.eph == 65535 else hdop)
            gps_fix.labels(drone_id=DRONE_ID).set(mesaj.fix_type)

            simdi = time.monotonic()
            saglikli = mesaj.fix_type >= 3 and uydu >= 6

            # İlk sağlıklı paket: GPS kilitlendi, jamming kuralı bundan sonra devrede
            if saglikli and not jam_durum['hazir']:
                jam_durum['hazir'] = True
                print("GPS ilk 3D fix'i aldı, jamming tespiti devrede.")

            kamera.gps(mesaj.vel, mesaj.cog, saglikli)
            yuk_son['gps'] = ((mesaj.alt / 1000.0) if mesaj.fix_type >= 3 else None, simdi)

            # Anlık şüphe: bu paket jamming belirtisi taşıyor mu? (sadece hazırsa)
            if jam_durum['hazir'] and not saglikli:
                if jam_durum['son'] is None or simdi - jam_durum['son'] >= JAM_TUTMA_SN:
                    jam_durum['en_kotu'] = (uydu, mesaj.fix_type)          # yeni jamming olayı
                else:
                    eu, ef = jam_durum.get('en_kotu') or (uydu, mesaj.fix_type)
                    jam_durum['en_kotu'] = (min(eu, uydu), min(ef, mesaj.fix_type))
                jam_durum['son'] = simdi

            # Alarm: son şüpheli paketten bu yana JAM_TUTMA_SN geçmediyse açık
            jamming_aktif = (
                jam_durum['son'] is not None
                and (simdi - jam_durum['son']) < JAM_TUTMA_SN
            )
            gps_jamming.labels(drone_id=DRONE_ID).set(1 if jamming_aktif else 0)
            if jamming_aktif:
                kamera.jamming(simdi)

            # Spoofing: her yeni GPS ölçümünde kendi filtremiz bir adım ilerler.
            # Zaman olarak GPS'in kendi zaman damgası kullanılır (ağ gecikmesinden etkilenmesin).
            t_gps = mesaj.time_usec / 1e6 if mesaj.time_usec else simdi
            kapi = (son['armed'] == 1 and son['irtifa'] is not None
                    and son['irtifa'] >= SpoofIzleyici.MIN_IRTIFA_M and saglikli and not jamming_aktif)
            # GPS_RAW_INT ve RAW_IMU zaman damgalari ayni saatten (aracin acilistan beri gecen sure); ivmeyi
            # GPS ile eslemek icin bu kullanilir.
            sonuc = spoof.gps(t_gps, mesaj.lat, mesaj.lon, mesaj.vel, mesaj.cog, kapi,
                              saat=t_gps if mesaj.time_usec else None, alt_mm=mesaj.alt)
            if sonuc is not None:
                seyrek_sayac = seyrek_sayac + 1 if spoof.imu_sayisi < spoof.MIN_IMU else 0
                if seyrek_sayac == 25:      # ~5 sn boyunca seyrek
                    print(f"{datetime.now():%H:%M:%S} UYARI: ivmeölçer verisi seyrek geliyor "
                          f"(GPS ölçümü başına {spoof.imu_sayisi}). MAVProxy'de 'set streamrate -1' yazıldı mı? "
                          "Spoofing hız testi bu sürede daha az hassas.", flush=True)
            if sonuc is not None:
                spoof_durum['sonuc'] = sonuc
            harita.filtre_konum(spoof.tahmin_konum())
            spoof_alarm_simdi = spoof.alarm(t_gps)
            spoof_durum['kalan'] = spoof.kalan_sn(t_gps)
            spoof_yaz(sonuc, spoof_alarm_simdi)
            if spoof_alarm_simdi and not spoof_durum['alarm']:
                s_ = spoof_durum['sonuc'] or {}
                print(f"{datetime.now():%H:%M:%S} GPS SPOOFING ALARMI BAŞLADI | test {s_.get('tetik')} | "
                      f"NIS {s_.get('nis', 0):.1f} | hız NIS {s_.get('nis_v', 0):.1f} | GPS sapması {s_.get('sapma', 0):.1f} m | "
                      f"yükseklik NIS {s_.get('nis_z', 0):.1f} | GPS-baro farkı {s_.get('fark_z', 0):.1f} m", flush=True)
            elif spoof_durum['alarm'] and not spoof_alarm_simdi:
                print(f"{datetime.now():%H:%M:%S} GPS spoofing alarmı bitti", flush=True)
            spoof_durum['alarm'] = spoof_alarm_simdi
            kayik_simdi = spoof.kayik()
            spoof_durum['kayik_v'] = spoof.kayik_hiz()
            spoof_kayik.labels(drone_id=DRONE_ID).set(kayik_simdi or 0.0)
            spoof_kayik_v.labels(drone_id=DRONE_ID).set(spoof_durum['kayik_v'] or 0.0)
            if kayik_simdi is not None and spoof_durum['kayik'] is None:
                print(f"{datetime.now():%H:%M:%S} SARI UYARI: " + (
                    f"GPS kaymaya devam ediyor (~{kayik_simdi:.0f} m, {spoof_durum['kayik_v']:.1f} m/s)"
                    if spoof_durum['kayik_v'] else f"GPS sıçraması geri alınmadı ({kayik_simdi:.1f} m)"), flush=True)
            elif kayik_simdi is None and spoof_durum['kayik'] is not None:
                print(f"{datetime.now():%H:%M:%S} Sarı uyarı kalktı (GPS geri döndü ya da izleme kesildi)", flush=True)
            spoof_durum['kayik'] = kayik_simdi

        elif tip == 'ATTITUDE':
            spoof.attitude(mesaj.roll, mesaj.pitch, mesaj.yaw)
            kamera.attitude(mesaj.roll, mesaj.pitch, mesaj.yaw)
            yuk_son['tutum'] = ((mesaj.roll, mesaj.pitch), time.monotonic())

        elif tip == 'DISTANCE_SENSOR':
            kamera.mesafe_sensoru(mesaj.current_distance)
            yuk_son['mesafe'] = (mesaj.current_distance / 100.0, time.monotonic())
            yuk_durum['mesafe_goruldu'] = True

        elif tip == 'OPTICAL_FLOW':
            kd = kamera.akis(time.monotonic(), mesaj.flow_comp_m_x, mesaj.flow_comp_m_y, mesaj.quality, son['armed'] == 1)
            kamera_yaz(kd)
            harita.kamera_isle(kd)

        elif tip == 'SCALED_PRESSURE':
            spoof.baro(mesaj.press_abs, saat=mesaj.time_boot_ms / 1000 if mesaj.time_boot_ms else None)
            if mesaj.press_abs and mesaj.press_abs > 0:
                if yuk_durum['p0'] is None:
                    yuk_durum['p0'] = mesaj.press_abs      # sabit bir sıfır yeter; asıl sıfırı üçgen yerde alır
                yuk_son['baro'] = (basinc_yukseklik(mesaj.press_abs, yuk_durum['p0']), time.monotonic())

        elif tip == 'RAW_IMU':
            spoof.raw_imu(mesaj.xacc, mesaj.yacc, mesaj.zacc,
                          saat=mesaj.time_usec / 1e6 if mesaj.time_usec else None)
            kamera.raw_imu(mesaj.xacc, mesaj.yacc, mesaj.zacc, mesaj.time_usec)

        an = time.monotonic()
        if an >= yuk_durum['sonraki']:
            yuk_adim(an)
        if an - son_istek >= 30:            # simülatör yeniden başlarsa hızlar sıfırlanır: ara ara tekrar iste
            mesaj_hizlarini_iste(baglanti)
            son_istek = an

        # Model kararı: saniyede bir, defterin son haline bakarak
        if dedektor is not None and an >= sonraki_karar:
            sonraki_karar = an + KARAR_PERIYODU_SN
            durum = dict(son, mod=baglanti.flightmode)
            sebep, mesafe, esik, alarm = dedektor.karar(an, durum)
            if sebep is None:
                tur = dedektor.tur(durum) if alarm else None
                son_tur = tur
                anomali_yaz(mesafe / esik, alarm, tur)
                model_ozet = f"model {mesafe:.2f}/{esik:.2f}" + (f" ALARM ({tur})" if alarm else "")
            elif alarm:
                # alarm açıkken karar verilemez oldu (ör. arızadan irtifa 9 m altına düştü): son durumu tut
                tur = son_tur
                anomali_yaz(None, True, tur)
                model_ozet = f"model: karar verilemiyor ({sebep}), son durum ALARM ({tur})"
            else:
                anomali_yaz(None, False)
                alarm = False
                model_ozet = f"model: karar yok ({sebep})"
            if alarm and not onceki_alarm:
                print(f"{datetime.now():%H:%M:%S} ANOMALİ ALARMI BAŞLADI | {model_ozet} | motor {son['m1']} {son['m2']} {son['m3']} {son['m4']} | V {son['voltaj']} | A {son['akim']}", flush=True)
            elif onceki_alarm and not alarm:
                print(f"{datetime.now():%H:%M:%S} Anomali alarmı bitti | {model_ozet}", flush=True)
            onceki_alarm = alarm

            # Kalman (yükseklik) ile üçgen (barometre) çelişkisi: bkz. CELISKI_SN. Ekran olmasa da metrik yazılır.
            kal_on, kam_on = spoof_durum['alarm'], bool(kamera.durum.get('alarm'))
            ya = yuk_aciklama_guvenli()
            # ikili kararlar (ör. 'baro+mesafe', 24 Aralık): her sensör kendi olayına kanıt verir
            ya_suclu = set(ya['karar'].split('+')) if (ya is not None and ya['seviye'] == 'kirmizi') else set()
            yuk_gps_on = 'gps' in ya_suclu
            ya_baro = 'baro' in ya_suclu
            if ya_baro:
                yuk_baro_son.update(an=an, ya=ya)
            kal_ac = spoofing_aciklama(spoof_durum['sonuc']) if kal_on else None
            # kamera kontrolü "GPS" diyorsa GPS'e karşı başka kanıt var: çelişki sayılmaz. "kamera" / "belli değil"
            # kararları sayılmaz (barometre testinde drone 20-39 m'ye çıkınca kamera kontrolü yanlış alarm verdi)
            kam_gps = kam_on and kamera.durum.get('karar') == 'gps'
            celiski = (kal_ac is not None and kal_ac['baslik'].endswith('(yükseklik)') and not kam_gps
                       and not yuk_gps_on and yuk_baro_son['an'] is not None and an - yuk_baro_son['an'] <= CELISKI_SN)
            spoof_celiski.labels(drone_id=DRONE_ID).set(1 if celiski else 0)
            # olay kararı: aynı girdilerle (ekranla aynı yerden), bkz. olay.py
            kal_yuk = kal_ac is not None and kal_ac['baslik'].endswith('(yükseklik)')
            kam_karar = kamera.durum.get('karar') if kam_on else None
            acik = {k for k, v in (('kalman_konum', kal_on and not kal_yuk),
                                   ('kalman_yukseklik', kal_yuk and not celiski),
                                   ('kalman_baro', kal_yuk and celiski),
                                   ('kamera_gps', kam_karar == 'gps'),
                                   ('kamera_belirsiz', kam_karar == 'belirsiz'),
                                   ('kamera_kamera', kam_karar == 'kamera'),
                                   ('ucgen_gps', yuk_gps_on), ('ucgen_baro', ya_baro),
                                   ('ucgen_mesafe', 'mesafe' in ya_suclu),
                                   ('model', bool(alarm)),
                                   ('jamming', jam_durum['son'] is not None and (an - jam_durum['son']) < JAM_TUTMA_SN)) if v}
            OLAY.adim(an, acik, tur=son_tur if alarm else None, skor=(mesafe / esik) if (sebep is None and alarm) else None)
            if ekran is not None:
                jam_simdi = jam_durum['son'] is not None and (an - jam_durum['son']) < JAM_TUTMA_SN
                # Ekranda tek GPS alarmı: Kalman ve kamera kontrolü aynı şeritte, ikisinin durumu ayrı satırda.
                # Biri kapanıp diğeri sürse de alarm (ve süresi) kesilmez. Telegram kuralları ayrı ayrı çalışır.
                if celiski:
                    # yükseklik sorusunda üçgen karar verir: ekran barometreyi gösterir, Kalman satırı açıklar
                    gps_bolum['bas'] = None
                    spoof_bilgi = yuk_sensor_bilgisi(ya if ya_baro else yuk_baro_son['ya'], kalman=kal_ac,
                                                     ucgen_acik=ya_baro)
                elif kal_on or kam_on or yuk_gps_on:
                    if gps_bolum['bas'] is None:
                        gps_bolum.update(bas=an, kal=False, kam=False, yuk=False)
                    gps_bolum['kal'] |= kal_on
                    gps_bolum['kam'] |= kam_on
                    gps_bolum['yuk'] = gps_bolum.get('yuk', False) or yuk_gps_on
                    spoof_bilgi = gps_birlesik(kal_ac,
                                               spoof_durum.get('kalan') if kal_on else None,
                                               spoof_durum['kayik'], kamera.durum, gps_bolum,
                                               yuk=ya if yuk_gps_on else None, yuk_ozet=yukseklik_ozet(yuk_durum['d'] or {}))
                    spoof_bilgi['sure_sn'] = int(an - gps_bolum['bas'])
                elif ya is not None and ya['seviye'] == 'kirmizi':
                    # barometre ya da mesafe sensörü şüpheli: GPS alarmı yokken aynı kırmızı yerde gösterilir
                    gps_bolum['bas'] = None
                    spoof_bilgi = yuk_sensor_bilgisi(ya)
                else:
                    gps_bolum['bas'] = None
                    spoof_bilgi = None
                # sarı (kaynak belli değil): Kalman'ın kendi sarı uyarısı yoksa onun yerinde
                yuk_sari = yuk_sari_bilgisi(ya) if (ya is not None and ya['seviye'] == 'sari'
                                                    and spoof_durum['kayik'] is None) else None
                ekran.guncelle(datetime.now(), son, baglanti.flightmode, sebep,
                               (mesafe / esik) if sebep is None else None, alarm, jam_simdi,
                               son['uydu'], son['fix'], tur if sebep is None else None, spoof_bilgi,
                               jam_en_kotu=jam_durum.get('en_kotu'),
                               konum=harita.konum_ozeti(),
                               # kırmızı GPS alarmı sürerken sarı uyarı ayrı bir olay olarak yazılmaz (aynı olayın parçası;
                               # olay listesinde ve zaman çizelgesinde alarmın yanında ikinci bir satır çıkıyordu)
                               gps_kayik=(kayik_aciklama(spoof_durum['kayik'], spoof_durum.get('kayik_v') or 0.0)
                                          if (spoof_durum['kayik'] is not None and not spoof_durum['alarm'])
                                          else yuk_sari),
                               kamera=kamera_ozet(kamera.durum, kamera.kamera_goruldu))
                ed = ekran.durum
                # aynı anda süren başka olay (ör. motor arızası + GPS sıçraması): ekran tek başlık gösterir, diğerini
                # ayrı satırda yazar; bilgi Telegram'ın kullandığı olay kararından (olay.py) gelir
                ed['ayni_anda'] = OLAY.ayni_anda(ed.get('baslik')) if ed.get('durum') in ('alarm', 'jamming') else []
                # sarı "GPS konumu doğrulanamıyor" uyarısında, simülasyonda gerçek konum bilindiği için hangisi olduğunu yaz
                ed['sim_bilgi'] = None
                if (ed.get('durum') == 'dikkat' and spoof_durum['kayik'] is not None and harita.gercek is not None
                        and harita.gps is not None):
                    f = mesafe_m(harita.gercek, harita.gps)
                    ed['sim_bilgi'] = (f"Simülasyon bilgisi: GPS şu an gerçek konumdan {f:.1f} m uzakta".replace('.', ',')
                                       + (" (saldırı bitmiş, GPS doğru)." if f < 3 else " (GPS hâlâ yanlış)."))
                # çelişkide harita GPS saldırısı çizmez ("son güvenilir konum" vb.: GPS yatayda doğru), ama Kalman
                # satırı alarmda kalır (harita.kare celiski parametresi)
                harita.kare(datetime.now(), son['armed'] == 1, spoof_durum['alarm'], jam_simdi,
                            ed.get('durum') == 'alarm', tur if (alarm and sebep is None) else None,
                            ed.get('baslik') if ed.get('durum') == 'alarm' else None,
                            son['voltaj'], son.get('batarya'), baglanti.flightmode,
                            spoof_kalan=spoof_durum.get('kalan') if spoof_durum['alarm'] else None, celiski=celiski, kal_yuk=kal_yuk,
                            spoof_kayik=spoof_durum['kayik'], spoof_kayik_v=spoof_durum.get('kayik_v') or 0.0)

        # Kontrol: her 10 saniyede bir defterin içini yaz (flush: log dosyasına hemen düşsün)
        if an - son_yazdirma >= 10:
            son_yazdirma = an
            print(f"mod {baglanti.flightmode} | armed {son['armed']} | irtifa {son['irtifa']} | "
                  f"motor {son['m1']} {son['m2']} {son['m3']} {son['m4']} | "
                  f"V {son['voltaj']} | A {son['akim']} | {model_ozet} | {spoof_ozet()} | "
                  f"kamera: {kamera_ozet(kamera.durum, kamera.kamera_goruldu)} | "
                  f"yükseklik üçgeni: {yukseklik_ozet(yuk_durum['d'] or {}) if yuk_durum['mesafe_goruldu'] else 'mesafe sensörü yok'}"
                  + (f" (HATA: {yuk_durum['hata']})" if yuk_durum['hata'] else ''), flush=True)

if __name__ == '__main__':
    main()