# ===========================================================================
# BU DOSYA NE YAPAR?
# GPS spoofing CANLI GÖSTERİMİ. SITL'de drone'u 10 m'ye kaldırır ve havada tutar. Sonra menüden
# seçilen saldırıyı GPS'e uygular (SITL'in SIM_GPS1_... parametreleriyle, toplu testteki gibi).
# Saldırı sürerken ekrana her yarım saniyede şunları yazar:
#   - saldırının GPS'e eklediği kayma (metre),
#   - bizim sistemin alarm durumu (exporter'ın Prometheus metriğinden: drone_gps_spoofing_alarm),
#   - ArduPilot'un kendi uyarıları (örneğin "GPS Glitch").
# Alarm gelince kaç saniyede geldiğini yazar. Saldırı sürerken drone'un GERÇEKTE ne kadar kaydığını da
# yazar (ArduPilot sahte GPS'e inanınca drone'u gerçekten yerinden oynatır; spoofing'in asıl tehlikesi bu).
# Saldırı bitince sistemin alarmı kapanana kadar bekler, drone'u kalkış noktasına geri getirir,
# sonra menüye döner. Operatör ekranı (:8088), 3D harita (/harita) ve Telegram aynı anda alarmı gösterir.
# ===========================================================================
"""GPS spoofing canli gosterimi (SITL).

Kullanim (proje kokunden; SITL ve exporter scripts/baslat.sh ile acik;
spoof_testi.py, otomatik_ucus.py, demo_ariza.py KAPALI):

    venv/bin/python exporter/spoof_demo.py

Menu:
    1  ani sicrama        GPS bir anda 10 m kuzeye
    2  yavas kayma        GPS 0,5 m/s ile kuzeye kayar
    3  tutarli kayma      GPS konumu VE hizi birlikte, 1 m/s kuzeye
    4  yukseklik          GPS yuksekligi bir anda 10 m yukari
    5  yavas yukseklik    GPS yuksekligi 0,5 m/s ile yukari kayar
    6  kucuk sicrama      GPS 1 m kuzeye (bilerek: sistemin sinirinin altinda, alarm BEKLENMEZ)
    7  kalici sicrama     GPS 10 m kuzeye sicrar ve 60 sn orada KALIR. Kirmizi alarm ~31 sn'de kapanir,
                          ekran SARI olur ("GPS sicramasi geri alinmadi"); GPS donunce sari kalkar, donus sicramasi
                          yine kirmizi alarm acar (bilerek: kacirmaktansa fazladan alarm)
    8  uzun tutarli kayma konum ve hiz birlikte 0,5 m/s kuzeye, 60 sn. Supheli acik: hiz testi yalniz ilk
                          olcumde tetiklenir, kirmizi alarm ~30 sn'de kapanabilir (saldiri surerken)
    9  mesafe sensoru     ariza (saldiri degil): mesafe olcumu 2 katina cikar (10 m -> 20 m), 30 sn. Yukseklik ucgeni
                          "mesafe sensoru supheli" demeli; GPS dogru oldugu icin Kalman alarm vermemeli. Sadece OPTIK=1.
                          Ucusu etkilemez: ArduPilot mesafe sensorunu ucusta kullanmiyor (EK3_RNG_USE_HGT = -1, Guided).
    h  hepsi sirayla (1-5)
    i  inis ve cikis

Ctrl+C: saldiri parametreleri sifirlanir, drone indirilir.
"""
import math
import sys
import threading
import time
import urllib.request

from pymavlink import mavutil

# ---------------------------------------------------------------------------
# AYARLAR
# ---------------------------------------------------------------------------
BAGLANTI = 'udpin:127.0.0.1:14553'          # baslat.sh bu porta da yayin yapiyor
METRIK_ADRESI = 'http://localhost:8000/metrics'
HARITA_TEMIZLE = 'http://localhost:8088/harita/temizle'   # her saldiridan once haritadaki eski izler silinir
IRTIFA = 10                                 # hedef irtifa (m)
M_DERECE = 1.0 / 111320.0                   # 1 m kac derece enlem
ALARM_KAPANMA_SN = 70                       # saldiri sonrasi alarmin kapanmasini en fazla bu kadar bekle
EXPORTER_YOKSA_BEKLE_SN = 35                # exporter okunamazsa saldirilar arasi sabit bekleme
YAVAS_ADIM_SN = 0.5                         # yavas kaymada parametre guncelleme araligi
ALARMDAN_SONRA_SN = 10                      # yavas kaymada alarm geldikten sonra saldiri bu kadar daha surer
                                            # (ani saldirilar hep tam suresince surer: haritada gorulebilsin)

# (tus, menu yazisi, tip, deger, en uzun sure sn, beklenen)
SALDIRILAR = [
    ('1', 'Ani sıçrama: GPS bir anda 10 m kuzeye', 'ani', 10.0, 15, 'konum testi, ~0,6 sn'),
    ('2', 'Yavaş kayma: GPS 0,5 m/s ile kuzeye', 'yavas', 0.5, 40, 'sapma testi, ~21 sn'),
    ('3', 'Tutarlı kayma: konum ve hız birlikte, 1 m/s kuzeye', 'tutarli', 1.0, 15, 'hız testi, ~0,2 sn'),
    ('4', 'Yükseklik sıçraması: GPS yüksekliği bir anda 10 m yukarı', 'irtifa_ani', 10.0, 15,
     'yükseklik testi, ~0,6 sn; yükseklik üçgeni de "GPS yüksekliği şüpheli" (analizde ~0,1 sn)'),
    ('5', 'Yavaş yükseklik kayması: 0,5 m/s yukarı', 'irtifa_yavas', 0.5, 40,
     'yükseklik testi, ~24 sn; yükseklik üçgeni de "GPS yüksekliği şüpheli" (analizde ~6 sn)'),
    ('6', 'Küçük sıçrama: GPS 1 m kuzeye (sınırın altında)', 'ani', 1.0, 15, 'alarm BEKLENMEZ: GPS\'in normal hatası kadar'),
    ('7', 'Kalıcı sıçrama: GPS 10 m kuzeye sıçrar ve 60 sn orada kalır', 'kalici', 10.0, 60,
     'alarm ~0,5 sn\'de; ~31 sn\'de kırmızı kapanır, SARI uyarı GPS dönene kadar kalır; dönüşte sarı kalkar, kırmızı yine açılır (bilerek)'),
    ('8', 'Uzun tutarlı kayma: konum ve hız birlikte 0,5 m/s kuzeye, 60 sn', 'tutarli', 0.5, 60,
     'hız testi ~0,3 sn; ~15 sn\'de SARI "GPS kaymaya devam ediyor", ~30 sn\'de kırmızı kapanır, sarı GPS dönene kadar kalır; dönüşte yeni alarm yok'),
    ('9', 'Mesafe sensörü arızası: ölçüm 2 katına çıkar (10 m → 20 m), 30 sn', 'mesafe', 5.0, 30,
     'yükseklik üçgeni "mesafe sensörü şüpheli", ~0,3 sn; GPS doğru olduğu için Kalman alarm vermemeli'),
]
# Mesafe sensörü (OPTIK=1, scripts/optik_akis.parm): ölçüm = yükseklik x RNGFND1_SCALING / SIM_SONAR_SCALE.
# İkisi de 10 iken ölçüm doğru; SIM_SONAR_SCALE 5 olunca ölçüm 2 katı (ArduPilot SITL, sitl_rangefinder.cpp).
MESAFE_NORMAL = [('SIM_SONAR_SCALE', 10.0)]
KALICI_DONUS_IZLE_SN = 5                    # kalici sicramada GPS geri donunce alarmin yeniden acilip acilmadigi bu kadar izlenir
SIFIRLA = [('SIM_GPS1_GLTCH_X', 0.0), ('SIM_GPS1_GLTCH_Y', 0.0), ('SIM_GPS1_GLTCH_Z', 0.0),
           ('SIM_GPS1_GLTV_X', 0.0), ('SIM_GPS1_GLTV_Y', 0.0), ('SIM_GPS1_GLTV_Z', 0.0)]
MESAJ_HIZLARI = {24: 10, 33: 10, 164: 5}    # GPS_RAW_INT, GLOBAL_POSITION_INT, SIMSTATE (exporter da ayni hizlari ister)
MERKEZ_TOLERANS_M = 1.5                     # kalkis noktasina bu kadar yaklasinca donus tamam


class Hata(Exception):
    pass


# ---------------------------------------------------------------------------
# BAGLANTI VE DINLEME (arka planda surekli mesaj okur)
# ---------------------------------------------------------------------------
baglanti = None
son = {'armed': None, 'irtifa': None, 'enlem': None, 'mod': None, 'konum': None, 'gercek': None}
merkez = {'konum': None, 'gercek': None}     # kalkis noktasi: ArduPilot'un tahmini ve simulatorun gercek konumu
param_degerleri = {}
kilit = threading.Lock()
dur = threading.Event()


def dinle():
    while not dur.is_set():
        try:
            m = baglanti.recv_match(blocking=True, timeout=0.5)
        except Exception:
            continue
        if m is None:
            continue
        tip = m.get_type()
        if tip == 'HEARTBEAT' and m.get_srcSystem() == baglanti.target_system and m.type != 6:
            son['armed'] = 1 if (m.base_mode & 128) else 0
            son['mod'] = baglanti.flightmode
        elif tip == 'GLOBAL_POSITION_INT':
            son['irtifa'] = m.relative_alt / 1000.0
            son['konum'] = (m.lat, m.lon)
        elif tip == 'SIMSTATE':
            son['gercek'] = (m.lat, m.lng)          # simulatorun bildigi gercek konum (sadece SITL'de var)
        elif tip == 'GPS_RAW_INT' and m.fix_type >= 3:
            son['enlem'] = m.lat / 1e7
        elif tip == 'PARAM_VALUE':
            with kilit:
                param_degerleri[m.param_id] = m.param_value
        elif tip == 'STATUSTEXT':
            yazi = m.text.strip()
            if any(k in yazi for k in ('Glitch', 'GPS', 'EKF', 'lane')):
                yaz(f'   ArduPilot: "{yazi}"')


def yaz(s):
    print(s, flush=True)


def komut(cmd, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0):
    baglanti.mav.command_long_send(baglanti.target_system, baglanti.target_component, cmd, 0,
                                   p1, p2, p3, p4, p5, p6, p7)


def bekle_kosul(kosul, sn, adim=0.1):
    bitis = time.monotonic() + sn
    while time.monotonic() < bitis:
        if kosul():
            return True
        time.sleep(adim)
    return kosul()


def param_ayarla(ayarlar):
    """[(ad, deger), ...] gonderir ve SITL'in onaylamasini bekler."""
    for _ in range(3):
        with kilit:
            for ad, _v in ayarlar:
                param_degerleri.pop(ad, None)
        for ad, v in ayarlar:
            baglanti.param_set_send(ad, float(v))

        def tamam():
            with kilit:
                return all(ad in param_degerleri and abs(param_degerleri[ad] - v) <= 1e-9 + 1e-6 * abs(v)
                           for ad, v in ayarlar)
        if bekle_kosul(tamam, 3):
            return
    raise Hata('SITL parametreleri onaylamadi: ' + ', '.join(ad for ad, _ in ayarlar))


def param_oku(ad, sn=5):
    with kilit:
        param_degerleri.pop(ad, None)
    baglanti.mav.param_request_read_send(baglanti.target_system, baglanti.target_component, ad.encode(), -1)
    if bekle_kosul(lambda: ad in param_degerleri, sn):
        return param_degerleri[ad]
    return None


def mod_ayarla(ad):
    numara = baglanti.mode_mapping()[ad]
    for _ in range(3):
        komut(mavutil.mavlink.MAV_CMD_DO_SET_MODE, 1, numara)
        if bekle_kosul(lambda: son['mod'] == ad, 4):
            return
    raise Hata(f'{ad} moduna gecilemedi (mod su an {son["mod"]})')


# ---------------------------------------------------------------------------
# BIZIM SISTEMIN ALARMI (exporter'in Prometheus metriginden)
# ---------------------------------------------------------------------------
def sistem_durumu():
    """(alarm, izleme_acik) ya da exporter okunamazsa (None, None)."""
    try:
        with urllib.request.urlopen(METRIK_ADRESI, timeout=0.4) as r:
            metin = r.read().decode('utf-8', 'replace')
    except Exception:
        return None, None
    alarm = aktif = None
    for satir in metin.splitlines():
        if satir.startswith('drone_gps_spoofing_alarm{'):
            alarm = float(satir.rsplit(' ', 1)[1]) >= 0.5
        elif satir.startswith('drone_gps_spoofing_active{'):
            aktif = float(satir.rsplit(' ', 1)[1]) >= 0.5
    return alarm, aktif


def yukseklik_karari():
    """Yükseklik üçgeni: (karar, seviye). karar 'gps' / 'baro' / 'mesafe' / 'belli_degil' / 'mesafe_gecersiz' ya da
    alarm yoksa ''; seviye 'kirmizi' / 'sari' / 'bilgi' ya da ''. exporter okunamazsa (None, None)."""
    try:
        with urllib.request.urlopen(METRIK_ADRESI, timeout=0.4) as r:
            metin = r.read().decode('utf-8', 'replace')
    except Exception:
        return None, None
    karar, seviye = '', ''
    for satir in metin.splitlines():
        if satir.startswith('drone_alt_check_suspect{') and float(satir.rsplit(' ', 1)[1]) >= 0.5:
            karar = satir.split('karar="', 1)[1].split('"', 1)[0]
        elif satir.startswith('drone_alt_check_level{'):
            seviye = {1: 'bilgi', 2: 'sari', 3: 'kirmizi'}.get(int(float(satir.rsplit(' ', 1)[1])), '')
    return karar, seviye


def sari_uyari():
    """Sari uyari: geri alinmamis GPS sicramasi (m) ya da yoksa 0; exporter okunamazsa None."""
    try:
        with urllib.request.urlopen(METRIK_ADRESI, timeout=0.4) as r:
            metin = r.read().decode('utf-8', 'replace')
    except Exception:
        return None
    for satir in metin.splitlines():
        if satir.startswith('drone_gps_spoof_unreverted_m{'):
            return float(satir.rsplit(' ', 1)[1])
    return None


def harita_temizle():
    """Haritadaki onceki saldirilarin izlerini ve iğnelerini siler; her saldiri temiz haritada baslar."""
    try:
        istek = urllib.request.Request(HARITA_TEMIZLE, data=b'', method='POST')
        with urllib.request.urlopen(istek, timeout=1) as r:
            return r.status == 200
    except Exception:
        return False


# ---------------------------------------------------------------------------
# UCUS
# ---------------------------------------------------------------------------
def mesafe_m(a, b):
    """Iki (enlem*1e7, boylam*1e7) arasi yatay mesafe (m)."""
    if a is None or b is None:
        return None
    dn = (a[0] - b[0]) / 1e7 / M_DERECE
    de = (a[1] - b[1]) / 1e7 / M_DERECE * math.cos(math.radians(a[0] / 1e7))
    return math.hypot(dn, de)


def merkeze_don():
    """Drone'u kalkis noktasina geri getirir. Saldirida ArduPilot sahte konuma gore kendini 'duzeltip' drone'u
    gercekten kaydiriyor; saldiri bitince de kaldigi yerde durabiliyor (konum tahmini sifirlaninca hedefini de kaydiriyor).
    Geri getirilmezse her saldiride biraz daha uzaklasir."""
    if merkez['konum'] is None:
        return
    uzak = mesafe_m(son['gercek'], merkez['gercek'])
    if uzak is None:
        uzak = mesafe_m(son['konum'], merkez['konum'])
    if uzak is None or uzak < MERKEZ_TOLERANS_M:
        return
    yaz(f'Drone kalkış noktasından {uzak:.1f} m uzakta kaldı. Kalkış noktasına geri götürülüyor...')
    if son['mod'] != 'GUIDED':
        mod_ayarla('GUIDED')
    t0 = time.monotonic()
    son_gonderim = -10.0
    while time.monotonic() - t0 < 60:
        if time.monotonic() - son_gonderim >= 2:
            baglanti.mav.set_position_target_global_int_send(
                0, baglanti.target_system, baglanti.target_component,
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, 0b0000111111111000,
                merkez['konum'][0], merkez['konum'][1], IRTIFA, 0, 0, 0, 0, 0, 0, 0, 0)
            son_gonderim = time.monotonic()
        # Gercek konuma bak (simulasyon biliyor): GPS donunce ArduPilot bunu bir sure "GPS Glitch" sayip eski,
        # yanlis konumuna inanmaya devam edebiliyor; kendi konumuna gore "vardim" der ama drone gercekte uzakta
        # kalir (8 Aralik 2026, secenek 8: "donuldu" dedi, gercekte 30 m uzaktaydi). Hedefi tekrar tekrar gondererek
        # ArduPilot GPS'i yeniden kabul edene kadar beklenir.
        d = mesafe_m(son['gercek'], merkez['gercek'])
        if d is None:
            d = mesafe_m(son['konum'], merkez['konum'])
        if d is not None and d < MERKEZ_TOLERANS_M:
            break
        time.sleep(0.25)
    time.sleep(3)
    g = mesafe_m(son['gercek'], merkez['gercek'])
    if g is not None and g >= MERKEZ_TOLERANS_M:
        yaz(f'   UYARI: 60 sn içinde kalkış noktasına dönülemedi (gerçek konum {g:.1f} m uzakta); ArduPilot GPS\'i '
            'henüz yeniden kabul etmemiş olabilir. Sonraki saldırıdan önce biraz bekle.')
    else:
        yaz('   kalkış noktasına dönüldü' + (f' (gerçek konum kalkış noktasına {g:.1f} m).' if g is not None else '.'))


def havalan():
    if son['armed'] == 1 and son['irtifa'] is not None and son['irtifa'] > IRTIFA - 2:
        yaz(f'Drone zaten havada ({son["irtifa"]:.1f} m).')
        mod_ayarla('GUIDED')
        merkez['konum'], merkez['gercek'] = son['konum'], son['gercek']
        return
    yaz('Drone havalanıyor...')
    mod_ayarla('GUIDED')
    for deneme in range(24):
        komut(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        if bekle_kosul(lambda: son['armed'] == 1, 5):
            break
        if deneme == 0:
            yaz('  motorlar henüz açılmadı (GPS / ön kontroller bekleniyor), tekrar deneniyor...')
    else:
        raise Hata('motorlar acilamadi (arm)')
    komut(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, IRTIFA)
    if not bekle_kosul(lambda: son['irtifa'] is not None and son['irtifa'] >= IRTIFA - 1, 60):
        raise Hata(f'{IRTIFA - 1} m\'ye cikilamadi')
    yaz(f'Drone {son["irtifa"]:.1f} m\'de, havada duruyor. 10 sn oturması bekleniyor...')
    time.sleep(10)
    merkez['konum'], merkez['gercek'] = son['konum'], son['gercek']


def in_ve_kapat():
    if son['armed'] != 1:
        return
    yaz('Drone iniyor...')
    try:
        mod_ayarla('LAND')
    except Hata as e:
        yaz(f'  {e}')
    if not bekle_kosul(lambda: son['armed'] == 0, 120, 0.5):
        if son['irtifa'] is not None and son['irtifa'] < 1.0:
            komut(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 21196)   # yerde kaldi: motorlari kapat
            bekle_kosul(lambda: son['armed'] == 0, 5)
    yaz('İniş tamam.' if son['armed'] == 0 else 'UYARI: motorlar hâlâ açık görünüyor.')


# ---------------------------------------------------------------------------
# SALDIRI
# ---------------------------------------------------------------------------
def parametreler(tip, m):
    """m metre (ya da m/s) -> SITL parametreleri. Yatay saldirilar hep kuzeye."""
    if tip in ('ani', 'yavas', 'kalici'):
        return [('SIM_GPS1_GLTCH_X', m * M_DERECE), ('SIM_GPS1_GLTCH_Y', 0.0)]
    if tip == 'tutarli':
        return [('SIM_GPS1_GLTV_X', m), ('SIM_GPS1_GLTV_Y', 0.0)]
    if tip == 'mesafe':
        return [('SIM_SONAR_SCALE', m)]
    return [('SIM_GPS1_GLTCH_Z', m)]


def alarm_kapanana_kadar_bekle(baslik):
    alarm, _ = sistem_durumu()
    if alarm is None:
        yaz(f'{baslik}: exporter okunamadı, {EXPORTER_YOKSA_BEKLE_SN} sn bekleniyor...')
        time.sleep(EXPORTER_YOKSA_BEKLE_SN)
        return
    if not alarm:
        return
    yaz(f'{baslik}: sistemin alarmı açık; kendiliğinden kapanması bekleniyor (açıldığı andan en az 30 sn)...')
    t0 = time.monotonic()
    while time.monotonic() - t0 < ALARM_KAPANMA_SN:
        alarm, _ = sistem_durumu()
        if alarm is False:
            yaz(f'   alarm kapandı ({time.monotonic() - t0:.0f} sn). Sistem yeni saldırıya hazır.')
            return
        time.sleep(1)
    yaz('   UYARI: alarm hâlâ açık; yine de devam ediliyor.')


def saldiri(tus):
    _, ad, tip, deger, sure, beklenen = next(s for s in SALDIRILAR if s[0] == tus)
    uzun = tip == 'kalici' or tus == '8'    # uzun saldirilar: sari uyari ve donus ayrica izlenir
    alarm_kapanana_kadar_bekle('Hazırlık')
    alarm, aktif = sistem_durumu()
    if aktif is False:
        yaz('UYARI: sistemin GPS izlemesi şu an kapalı (drone 3 m altında ya da GPS sağlıksız). Saldırı yine yapılıyor.')
    birim = 'm/s' if tip in ('yavas', 'tutarli', 'irtifa_yavas') else 'm'
    yaz('')
    yaz('=' * 72)
    yaz(f'SALDIRI: {ad}')
    yaz(f'Beklenen: {beklenen}')
    yaz('=' * 72)

    if harita_temizle():
        yaz('Haritadaki önceki izler temizlendi.')
    yavas = tip in ('yavas', 'irtifa_yavas')
    yaz(f'Saldırı en fazla {sure} sn sürecek' + (f' (alarmdan {ALARMDAN_SONRA_SN} sn sonra biter).' if yavas else '. Haritaya bakmak için zaman var.'))
    if not yavas:
        param_ayarla(parametreler(tip, deger))
    t0 = time.monotonic()
    alarm_sn = None
    kapanma_sn = None                       # alarm saldiri SURERKEN kapandiysa ne zaman
    onceki_alarm = None
    sari_bas = None                         # sari uyari ne zaman basladi
    onceki_sari = False
    son_yazi = -1.0
    gercek0 = son['gercek']
    en_cok = 0.0
    yuk_sn = None                           # yükseklik üçgeninin bu saldırıyı doğru teşhis ettiği an
    yuk_kirmizi_sn = None                   # aynı teşhisin kırmızı (Telegram) olduğu an
    yuk_hedef = {'irtifa_ani': 'gps', 'irtifa_yavas': 'gps', 'mesafe': 'mesafe'}.get(tip)
    try:
        while True:
            t = time.monotonic() - t0
            if t >= sure or (yavas and alarm_sn is not None and t >= alarm_sn + ALARMDAN_SONRA_SN):
                break
            if yavas:
                for p, v in parametreler(tip, deger * t):
                    baglanti.param_set_send(p, float(v))
            kayma = deger * t if (yavas or tip == 'tutarli') else deger
            alarm, _ = sistem_durumu()
            if yuk_hedef is not None:
                yk, ysev = yukseklik_karari()
                if yk == yuk_hedef and ysev == 'kirmizi' and yuk_kirmizi_sn is None:
                    yuk_kirmizi_sn = t
                    if yuk_sn is not None:
                        yaz(f'>>> YÜKSEKLİK ÜÇGENİ: sarıdan KIRMIZIYA yükseldi ({t:.1f} sn) <<<')
                if yk == yuk_hedef and yuk_sn is None:
                    yuk_sn = t
                    yaz(f'>>> YÜKSEKLİK ÜÇGENİ ({"KIRMIZI" if ysev == "kirmizi" else "SARI"}): '
                        f'{"GPS yüksekliği" if yk == "gps" else "mesafe sensörü"} şüpheli, '
                        f'saldırı başladıktan {t:.1f} sn sonra <<<')
                if tip == 'mesafe':
                    alarm = None if yk is None else (yk == 'mesafe')
            if alarm and alarm_sn is None:
                alarm_sn = t
                yaz(f'>>> BİZİM SİSTEM ALARM VERDİ: saldırı başladıktan {t:.1f} sn sonra '
                    f'(GPS\'in kayması o anda ~{kayma:.1f} m) <<<')
            elif onceki_alarm and alarm is False and kapanma_sn is None:
                kapanma_sn = t
                sari_simdi = sari_uyari()
                if sari_simdi:
                    yaz(f'>>> KIRMIZI ALARM KAPANDI: saldırı başladıktan {t:.1f} sn sonra. Saldırı sürüyor; '
                        f'ekran SARI ({sari_simdi:.1f} m). <<<')
                else:
                    yaz(f'>>> ALARM KAPANDI: saldırı başladıktan {t:.1f} sn sonra. AMA SALDIRI SÜRÜYOR: '
                        f'GPS hâlâ {kayma:.0f} m yanlış, sistem "normal" diyor. <<<')
            elif kapanma_sn is not None and alarm and not onceki_alarm:
                yaz(f'>>> alarm saldırı sürerken yeniden açıldı ({t:.1f} sn) <<<')
            if alarm is not None:
                onceki_alarm = alarm
            sari = sari_uyari() if uzun else None
            if sari is not None:
                if sari > 0 and not onceki_sari:
                    sari_bas = t
                    yaz(f'>>> SARI UYARI açıldı ({sari:.1f} m), {t:.1f} sn <<<')
                onceki_sari = sari > 0
            if t - son_yazi >= 1.0:
                son_yazi = t
                durum = ('okunamadı (exporter kapalı?)' if alarm is None else
                         'ALARM' if alarm else 'normal')
                if onceki_sari:
                    durum += ' + SARI'
                ek = ('mesafe sensörü ölçümü 2 katı' if tip == 'mesafe' else
                      f'GPS\'e eklenen kayma {kayma:5.1f} m' + (f' (hız {deger:g} m/s)' if birim == 'm/s' else ''))
                g = mesafe_m(son['gercek'], gercek0)
                gy = '' if g is None else f' | drone gerçekte {g:4.1f} m kaydı'
                yaz(f'  {t:5.1f} sn | {ek}{gy} | sistem: {durum}')
                if g is not None:
                    en_cok = max(en_cok, g)
            time.sleep(YAVAS_ADIM_SN if yavas else 0.25)
    finally:
        param_ayarla(SIFIRLA)
        if tip == 'mesafe':
            param_ayarla(MESAFE_NORMAL)
    if tip == 'mesafe':
        yaz('Arıza geri alındı: mesafe sensörü yine doğru ölçüyor.')
        yaz(f'SONUÇ: yükseklik üçgeni ' + (f'{yuk_sn:.1f} sn\'de "mesafe sensörü şüpheli" dedi'
                                           + (f', {yuk_kirmizi_sn:.1f} sn\'de kırmızı.' if yuk_kirmizi_sn is not None else ' (sadece sarı).')
                                           if yuk_sn is not None
                                           else 'mesafe sensörünü şüpheli BULMADI (birlikte bakalım).'))
        g_alarm, _ = sistem_durumu()
        yaz('Kalman (GPS) alarmı: ' + ('AÇIK (beklenmiyordu; birlikte bakalım)' if g_alarm else 'kapalı (beklenen buydu)'))
        yaz('')
        return
    yaz('Saldırı geri alındı: GPS doğruyu söylüyor (bu da ters yönde bir sıçrama).')
    donus_sn = sari_kalkti_sn = None
    sari_acildi_sn = None
    if uzun:
        # GPS sahte yerden gercek yere geri sicradi: sari uyari kalkmali, yeni kirmizi alarm acilmamali
        yaz(f'GPS gerçek yerine döndü. {KALICI_DONUS_IZLE_SN} sn boyunca sarı uyarıya ve alarma bakılıyor...')
        t1 = time.monotonic()
        while time.monotonic() - t1 < KALICI_DONUS_IZLE_SN:
            alarm, _ = sistem_durumu()
            if alarm and donus_sn is None and (kapanma_sn is not None or onceki_alarm is False):
                donus_sn = time.monotonic() - t1
                yaz(f'>>> geri dönüşte alarm yeniden açıldı: {donus_sn:.1f} sn sonra <<<')
            sari = sari_uyari()
            if sari is not None and sari == 0 and sari_kalkti_sn is None and onceki_sari:
                sari_kalkti_sn = time.monotonic() - t1
                yaz(f'>>> sarı uyarı kalktı: dönüşten {sari_kalkti_sn:.1f} sn sonra <<<')
            if sari and not onceki_sari and sari_acildi_sn is None:
                sari_acildi_sn = time.monotonic() - t1
                yaz(f'>>> geri dönüşte SARI uyarı açıldı ({sari:.1f} m): {sari_acildi_sn:.1f} sn sonra <<<')
            time.sleep(0.25)
    if tus == '8':
        if kapanma_sn is not None and sari_bas is not None and sari_bas <= kapanma_sn + 1:
            yaz(f'Kırmızı alarm {kapanma_sn:.0f}. saniyede kapandı; SARI uyarı {sari_bas:.0f}. saniyeden saldırının '
                f'sonuna kadar açıktı: GPS ~{deger * sure:.0f} m kayarken ekran "normal" demedi.')
        elif kapanma_sn is not None:
            yaz(f'AÇIK: kırmızı alarm saldırı sürerken {kapanma_sn:.0f}. saniyede kapandı ve sarı uyarı yoktu; saldırının '
                f'son {sure - kapanma_sn:.0f} sn\'sinde GPS kaymaya devam etti (sonunda ~{deger * sure:.0f} m).')
        elif alarm_sn is not None:
            yaz('Kırmızı alarm saldırı boyunca açık kaldı.')
        if donus_sn is None:
            yaz(f'Geri dönüşte {KALICI_DONUS_IZLE_SN} sn içinde yeni alarm açılmadı (beklenen buydu).')
        else:
            yaz('Geri dönüşte kırmızı alarm açıldı (beklenmiyordu; birlikte bakalım).')
        if sari_acildi_sn is not None:
            yaz('UYARI: geri dönüşte sarı uyarı açıldı (beklenmiyordu; birlikte bakalım).')
    if tip != 'kalici':
        yaz('Bundan sonra haritadaki "GPS\'in hatası" 0 m gösterir. Alarm, açıldığı andan en az 30 sn açık kalır '
            '(Prometheus ve Telegram görsün diye); GPS geri döndüyse bundan fazla beklemez.')
    if yuk_hedef is not None:
        yaz('Yükseklik üçgeni: ' + (f'{yuk_sn:.1f} sn\'de "GPS yüksekliği şüpheli" dedi'
                                     + (f', {yuk_kirmizi_sn:.1f} sn\'de kırmızı (Telegram).' if yuk_kirmizi_sn is not None
                                        else ' ama sadece SARI kaldı (Telegram\'a gitmedi).')
                                     if yuk_sn is not None
                                     else '"GPS yüksekliği şüpheli" DEMEDİ (mesafe sensörü yok mu? OPTIK=1; yoksa birlikte bakalım).'))
    if alarm_sn is None:
        yaz('SONUÇ: bizim sistem alarm VERMEDİ.' + (' (Beklenen buydu.)' if 'BEKLENMEZ' in beklenen else ''))
    else:
        yaz(f'SONUÇ: bizim sistem {alarm_sn:.1f} sn\'de yakaladı. (Süre, ekranı yarım saniyede bir okuduğumuz için yaklaşıktır.)')
    if tip == 'kalici' and alarm_sn is not None:
        if kapanma_sn is not None:
            yaz(f'Kırmızı alarm {kapanma_sn:.0f}. saniyede kapandı.')
        if sari_bas is not None:
            yaz(f'SARI uyarı {sari_bas:.0f}. saniyeden saldırının sonuna kadar açıktı: GPS {deger:.0f} m yanlışken '
                'ekran "normal" demedi.')
        elif kapanma_sn is not None:
            yaz(f'AÇIK: sarı uyarı görülmedi; saldırının son {sure - kapanma_sn:.0f} sn\'sinde sistem "normal" dedi.')
        if donus_sn is None:
            yaz(f'Geri dönüşte {KALICI_DONUS_IZLE_SN} sn içinde yeni alarm açılmadı.')
        else:
            yaz('Geri dönüşte kırmızı alarm açıldı (bilerek: sistem dönüşü yeni bir sıçramadan ayırt edemez; '
                'kaçırmaktansa fazladan alarm).')
        if sari_bas is not None and sari_kalkti_sn is None:
            yaz('UYARI: sarı uyarı dönüşten sonra kalkmadı (beklenmiyordu; birlikte bakalım).')
    if gercek0 is not None and tip not in ('irtifa_ani', 'irtifa_yavas'):
        yaz(f'ArduPilot sahte GPS\'e inandığı için drone saldırı sırasında gerçekte en çok {en_cok:.1f} m yer değiştirdi.')
    alarm_kapanana_kadar_bekle('Sonraki saldırıya hazırlık')
    merkeze_don()
    yaz('')


# ---------------------------------------------------------------------------
# ANA AKIS
# ---------------------------------------------------------------------------
def menu():
    yaz('')
    yaz('Hangi saldırı?')
    for tus, ad, *_ in SALDIRILAR:
        yaz(f'  {tus}  {ad}')
    yaz('  h  hepsi sırayla (1-5)')
    yaz('  i  iniş ve çıkış')
    return input('Seçim: ').strip().lower()


def main():
    global baglanti
    yaz(f'{BAGLANTI} dinleniyor, SITL bekleniyor...')
    baglanti = mavutil.mavlink_connection(BAGLANTI)
    if baglanti.wait_heartbeat(timeout=60) is None:
        yaz('SITL\'den ses yok. scripts/baslat.sh çalışıyor mu? MAVProxy hazır olunca tekrar dene.')
        return 1
    threading.Thread(target=dinle, daemon=True).start()
    for msg_id, hz in MESAJ_HIZLARI.items():
        komut(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, int(1e6 / hz))
    bekle_kosul(lambda: son['armed'] is not None, 5)

    alarm, aktif = sistem_durumu()
    if alarm is None:
        yaz('NOT: exporter okunamadı (http://localhost:8000). Saldırılar yine çalışır ama alarmı bu pencerede '
            'göremezsin. Operatör ekranı da kapalı olabilir.')

    arazi_eski = None
    try:
        param_ayarla(SIFIRLA)
        # Simulator zemini gercek arazi yuksekligini izler; drone kayarsa yamaca oturabilir. Gosterim boyunca duz.
        arazi_eski = param_oku('SIM_TERRAIN')
        if arazi_eski is not None and arazi_eski != 0:
            param_ayarla([('SIM_TERRAIN', 0)])
        havalan()
        yaz('Operatör ekranı: http://localhost:8088   3D harita: http://localhost:8088/harita')
        while True:
            secim = menu()
            if secim == 'i':
                break
            if secim == 'h':
                for tus in '12345':
                    saldiri(tus)
            elif any(secim == s[0] for s in SALDIRILAR):
                saldiri(secim)
            else:
                yaz('Geçersiz seçim.')
                continue
            if son['armed'] != 1:
                yaz('UYARI: drone artık havada değil.')
                break
    except KeyboardInterrupt:
        yaz('\nCtrl+C: saldırı geri alınıyor, drone indiriliyor...')
    except Hata as e:
        yaz(f'HATA: {e}')
    finally:
        try:
            param_ayarla(SIFIRLA)
            try:
                param_ayarla(MESAFE_NORMAL)
            except Hata:
                pass
            in_ve_kapat()
            if arazi_eski is not None and arazi_eski != 0 and son['armed'] == 0:
                param_ayarla([('SIM_TERRAIN', arazi_eski)])
        except (Hata, KeyboardInterrupt) as e:
            yaz(f'Temizlik yarıda kaldı: {e}. MAVProxy\'de "mode land" yazarak indirebilirsin.')
        dur.set()
    yaz('Gösterim bitti.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
