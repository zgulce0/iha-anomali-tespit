# ===========================================================================
# BU DOSYA NE YAPAR?
# SITL'de drone'u kendi kendine bir ROTA üzerinde uçurur (görev uçuşuna benzer): farklı hızlarda kare
# çizer, durur-kalkar, burnunu döndürür, yana uçar, tırmanır-alçalır. Bu sırada iki dosya kaydeder:
#   ucus_<ad>_<tarih>.csv          -> saniyede bir satır: motorlar, voltaj, akım... (arıza modeli için,
#                                     otomatik_ucus.py ile AYNI sütunlar + sonda 'bolum' ve 'yaw_hizi_dps')
#   ucus_<ad>_<tarih>_kamera.csv   -> saniyede 10 satır: optical flow kamerası, GPS hızı, gerçek hız,
#                                     yatış/eğim açısı ve ivmeölçerin hız toplamı
#                                     (kamera testinin yanlış alarm kontrolü; kamera-ivmeölçer karşılaştırması)
#                                     + yükseklikler (10 Aralık): GPS, barometre, ArduPilot tahmini, simülatörün
#                                     gerçek yüksekliği ve ivmeölçerin dikey hız toplamı (yükseklik üçgeni için)
#   ucus_<ad>_<tarih>_olaylar.csv  -> olayların saatleri
#
# İki çeşit uçuş:
#   normal : rota 1 tur uçulur, arıza yok (eğitim ve sınav verisi)
#   ariza  : rota tekrar tekrar uçulur, bu sırada motor/batarya arızaları sırayla açılıp kapanır
#
# Arm, kalkış, kayıt, arıza açma-kapama ve güvenli iniş otomatik_ucus.py'deki fonksiyonlarla yapılır
# (aynı kod, kopya değil). Bu dosya sadece rotayı ve kamera kaydını ekler.
# ===========================================================================
"""Manevrali otomatik ucus + kayit (SITL). Optical flow icin sistem OPTIK=1 ile acilmis olmali.

Kullanim (proje kokunden; spoof_demo.py, optik_bak.py, optik_kalibrasyon.py KAPALI):
    venv/bin/python exporter/manevra_ucus.py <ad> normal
    venv/bin/python exporter/manevra_ucus.py <ad> ariza [filtre]
    sona istege bagli: ruzgar=HIZ[,YON[,ESINTI]]   (ornek: ruzgar=6  ya da  ruzgar=6,45,2)
    sona istege bagli: yukseklik   (rotanin her turuna yukseklik manevralari eklenir, ~120 sn; 1 m'ye kadar iner,
                                    bu ucusta dusme esigi 5 m yerine 0,5 m)
    sona istege bagli: gurultu     (kontrol ucusu: SITL'de GPS yukseklik ve mesafe sensoru gurultusu acilir;
                                    ucus bitince sifirlanir)

    filtre  sadece etiketinde bu yazi gecen arizalar (ornek: motor1, 0.85, batt). Bos: varsayilan set.
    ruzgar  SITL ruzgari: HIZ m/s, YON derece (ruzgarin geldigi yon, varsayilan 45),
            ESINTI m/s (ani esinti siddeti, varsayilan HIZ/3). Ucus bitince ruzgar sifirlanir.
"""
import math
import os
import random
import sys
import time
from datetime import datetime

from pymavlink import mavutil

import otomatik_ucus as ou      # arm, kalkış, kayıt, arıza listesi, güvenli iniş buradan
from spoof_tespit import govde_to_kd   # ivmeölçer: gövde ekseni -> kuzey/doğu (canlı spoof dedektörüyle aynı fonksiyon)
from spoof_tespit import govde_to_yukari, basinc_yukseklik   # dikey ivme ve barometre yüksekliği (aynı fonksiyonlar)

BAGLANTI = 'udpin:127.0.0.1:14553'   # otomatik_ucus ve spoof_demo ile aynı kapı: aynı anda çalışmasınlar
KOMUT_ARALIGI = 0.5                  # hız komutu 0,5 sn'de bir tekrar gönderilir (ArduPilot 3 sn komut gelmezse durur)
BACAK_SN = 10.0                      # karenin her kenarı bu kadar uçulur (1 m/s'de 10 m, 5 m/s'de 50 m)
DUR_SN = 4.0                         # kenarlar arasında durma
HIZLAR = (1.0, 2.0, 3.0, 5.0)        # kare bu hızlarda uçulur (m/s)
YUKSEKLIK_ROTASI = False             # 'yukseklik' verilince True: tura yükseklik manevraları eklenir
# Varsayılan arıza seti (arıza uçuşu): her motor için 3 seviye + 2 batarya arızası = 14 arıza
VARSAYILAN_ARIZALAR = [f'motor{m}_{k}' for m in (1, 2, 3, 4) for k in (0.9, 0.85, 0.7)] + \
                      ['batt_volt_12.2', 'batt_res_0.03']

# GUIDED hedef maskeleri (SET_POSITION_TARGET_LOCAL_NED): konum ve ivme yok sayılır, hız kullanılır.
MASKE_BURUN_GIDIS = 0b110111000111   # yaw ve yaw hızı yok sayılır: ArduPilot burnu gidiş yönüne çevirir
MASKE_BURUN_SABIT = 0b100111000111   # yaw kullanılır: burun verilen yönde sabit kalır (yana / geri uçuş)
MASKE_YAW_HIZI = 0b010111000111      # yaw hızı kullanılır: yerinde dönüş

KUZEY, DOGU, GUNEY, BATI = (1, 0), (0, 1), (-1, 0), (0, -1)

hedef = {'aktif': False, 'vk': 0.0, 'vd': 0.0, 'vz': 0.0, 'maske': MASKE_BURUN_GIDIS,
         'yaw': 0.0, 'yaw_hizi': 0.0, 'sonraki': 0.0}
ek = {'bolum': 'hazirlik', 'yaw_hizi': None, 'yaw': None, 'gps': (None, None), 'ekf': (None, None),
      'gercek': None, 'gercek_t': None, 'gercek_v': (None, None), 'mesafe': None,
      # ivmeölçer: kuzey/doğu ivmesinin uçuş başından beri toplamı (m/s). Kendisi zamanla kayar; analizde
      # sadece kısa pencerelerdeki DEĞİŞİMİ kullanılır (ör. 2 sn'de ivmeölçerin söylediği hız değişimi).
      'aci': None, 'roll': None, 'pitch': None, 'imu_vk': 0.0, 'imu_vd': 0.0, 'imu_t': None, 'imu_n': 0,
      'kamera_satir': 0, 'kamera_uyarildi': False,
      # Yükseklikler (m, yukarı +). Her biri kendi ilk değerine göre (kayıt yerde, motorlar kapalıyken başlar):
      # GPS (GPS_RAW_INT.alt), barometre (SCALED_PRESSURE, spoof_tespit ile aynı formül), ArduPilot tahmini
      # (GLOBAL_POSITION_INT.relative_alt), simülatörün gerçek yüksekliği (SIM_STATE; gelmezse boş).
      # Mesafe sensörü ham haliyle 'mesafe' sütununda; eğim düzeltmesi analizde roll/pitch ile yapılır.
      'gps_h': None, 'gps_h0': None, 'baro_h': None, 'baro_p0': None, 'ekf_h': None,
      'sim_h': None, 'sim_h0': None, 'sim_goruldu': False, 'imu_vz': 0.0, 'imu_tz': None}
kamera_dosya = None


# ---------------------------------------------------------------------------
# ROTA: her parça (bolum adı, süre sn, kuzey hızı, doğu hızı, aşağı hızı, maske, yaw derece, yaw hızı der/sn)
# ---------------------------------------------------------------------------
def kare(hiz, burun=None):
    """4 kenarlı kare; burun None ise gidiş yönüne bakar, sayıysa o yönde sabit kalır (yana/geri uçuş)."""
    parcalar = []
    for ad, (k, d) in (('kuzey', KUZEY), ('dogu', DOGU), ('guney', GUNEY), ('bati', BATI)):
        if burun is None:
            parcalar.append((f'kare_{hiz:g}ms_{ad}', BACAK_SN, k * hiz, d * hiz, 0, MASKE_BURUN_GIDIS, 0, 0))
        else:
            parcalar.append((f'yana_{hiz:g}ms_{ad}', BACAK_SN, k * hiz, d * hiz, 0, MASKE_BURUN_SABIT, burun, 0))
        parcalar.append(('dur', DUR_SN, 0, 0, 0, MASKE_BURUN_GIDIS, 0, 0))
    return parcalar


def tur():
    """Rotanın bir turu (yaklaşık 5,5 dakika)."""
    p = [('dur', 10, 0, 0, 0, MASKE_BURUN_GIDIS, 0, 0)]
    for h in HIZLAR:
        p += kare(h)
    p += kare(2.0, burun=0)                                   # burun kuzeyde sabit: doğuya yana, güneye geri uçar
    for yh, sn in ((30, 12), (-60, 6), (90, 4)):              # yerinde dönüşler (derece/sn)
        p.append((f'donus_{yh:+d}dps', sn, 0, 0, 0, MASKE_YAW_HIZI, 0, yh))
        p.append(('dur', DUR_SN, 0, 0, 0, MASKE_BURUN_GIDIS, 0, 0))
    p.append(('tirmanma_1ms', 3, 0, 0, -1, MASKE_BURUN_GIDIS, 0, 0))   # NED: aşağı eksi = yukarı
    p.append(('dur', DUR_SN, 0, 0, 0, MASKE_BURUN_GIDIS, 0, 0))
    p.append(('alcalma_1ms', 3, 0, 0, 1, MASKE_BURUN_GIDIS, 0, 0))
    p.append(('dur', DUR_SN, 0, 0, 0, MASKE_BURUN_GIDIS, 0, 0))
    if YUKSEKLIK_ROTASI:
        p += yukseklik_rotasi()
    return p


def yukseklik_rotasi():
    """Yükseklik üçgeni için (10 Aralık): farklı hızlarda tırmanma-alçalma ve farklı yüksekliklerde asılı kalma.
    10 m'den başlar, 10 m'de biter (~120 sn). Hızlar ArduPilot'un varsayılan sınırları içinde: yukarı en çok
    2,5 m/s (WPNAV_SPEED_UP), aşağı en çok 1,5 m/s (WPNAV_SPEED_DN). Yükseklikler süre x hız ile planlandı;
    gerçekte biraz farklı olabilir (analiz gerçek değerlere bakar). En alçak ~1 m, en yüksek ~30 m
    (mesafe sensörü 50 m'ye kadar ölçer). NED: vz aşağı +.
    11 Aralık: en alçak nokta 5 m -> 1 m. 5 m'lik sürümde 7 uçuştan 5'i 4,97-4,99 m'yi görüp otomatik_ucus'un
    5 m düşme eşiğine takıldı; bu rota ile main() bu uçuşta eşiği 0,5 m yapar (arıza verilmeyen uçuş).
    3 m'nin altına 0,5 m/s ile yavaş inilir: hedefin altına kaçma payı küçük kalsın."""
    b, d = MASKE_BURUN_GIDIS, 0
    return [
        ('yuk_alcalma_1ms', 7, 0, 0, 1.0, b, d, d),           # 10 -> 3 m
        ('yuk_alcalma_0.5ms', 4, 0, 0, 0.5, b, d, d),         # 3 -> 1 m (yavaş)
        ('yuk_asili_1m', 8, 0, 0, 0, b, d, d),
        ('yuk_tirmanma_0.5ms', 4, 0, 0, -0.5, b, d, d),       # 1 -> 3 m
        ('yuk_asili_3m', 6, 0, 0, 0, b, d, d),
        ('yuk_tirmanma_1ms', 7, 0, 0, -1.0, b, d, d),         # 3 -> 10 m
        ('yuk_asili_10m', 6, 0, 0, 0, b, d, d),
        ('yuk_tirmanma_2ms', 5, 0, 0, -2.0, b, d, d),         # 10 -> 20 m
        ('yuk_asili_20m', 8, 0, 0, 0, b, d, d),
        ('yuk_tirmanma_2.5ms', 4, 0, 0, -2.5, b, d, d),       # 20 -> 30 m
        ('yuk_asili_30m', 8, 0, 0, 0, b, d, d),
        ('yuk_alcalma_1.5ms', 10, 0, 0, 1.5, b, d, d),        # 30 -> 15 m
        ('yuk_asili_15m', 6, 0, 0, 0, b, d, d),
        ('yuk_alcalma_1ms', 5, 0, 0, 1.0, b, d, d),           # 15 -> 10 m
        ('yuk_asili_10m', 6, 0, 0, 0, b, d, d),
        ('yuk_ileri_tirmanma', 8, 2.0, 0, -1.0, b, d, d),     # kuzeye 2 m/s, yukarı 1 m/s: 10 -> 18 m
        ('dur', DUR_SN, 0, 0, 0, b, d, d),
        ('yuk_ileri_alcalma', 8, -2.0, 0, 1.0, b, d, d),      # güneye 2 m/s, aşağı 1 m/s: 18 -> 10 m
        ('dur', DUR_SN, 0, 0, 0, b, d, d),
    ]


# ---------------------------------------------------------------------------
# otomatik_ucus fonksiyonlarına eklentiler
# ---------------------------------------------------------------------------
_orijinal_guncelle = ou.guncelle
_orijinal_adim = ou.adim


def guncelle(m):
    """otomatik_ucus'un mesaj işleyicisi + kamera/hız bilgileri + kamera satırı."""
    _orijinal_guncelle(m)
    tip = m.get_type()
    if tip == 'ATTITUDE':
        ek['yaw'] = math.degrees(m.yaw) % 360
        ek['yaw_hizi'] = math.degrees(m.yawspeed)
        ek['aci'] = (m.roll, m.pitch, m.yaw)
        ek['roll'], ek['pitch'] = math.degrees(m.roll), math.degrees(m.pitch)
    elif tip == 'RAW_IMU' and ek['aci'] is not None:
        t = m.time_usec / 1e6                                 # aracın kendi saati (sn)
        if ek['imu_t'] is not None and 0 < t - ek['imu_t'] < 0.1:
            an, ae = govde_to_kd(m.xacc, m.yacc, m.zacc, *ek['aci'])
            ek['imu_vk'] += an * (t - ek['imu_t'])
            ek['imu_vd'] += ae * (t - ek['imu_t'])
            # dikey: yerçekimi çıkarılmış yukarı ivmenin toplamı (o da zamanla kayar; analizde kısa pencerede)
            ek['imu_vz'] += govde_to_yukari(m.xacc, m.yacc, m.zacc, ek['aci'][0], ek['aci'][1]) * (t - ek['imu_t'])
            ek['imu_n'] += 1
        ek['imu_t'] = t
    elif tip == 'GPS_RAW_INT' and m.vel != 65535 and m.cog != 65535:
        v, rota = m.vel / 100.0, math.radians(m.cog / 100.0)
        ek['gps'] = (v * math.cos(rota), v * math.sin(rota))
        if m.fix_type >= 3:
            if ek['gps_h0'] is None:
                ek['gps_h0'] = m.alt / 1000.0
            ek['gps_h'] = m.alt / 1000.0 - ek['gps_h0']
    elif tip == 'SCALED_PRESSURE' and m.press_abs and m.press_abs > 0:
        if ek['baro_p0'] is None:
            ek['baro_p0'] = m.press_abs
        ek['baro_h'] = basinc_yukseklik(m.press_abs, ek['baro_p0'])
    elif tip == 'GLOBAL_POSITION_INT':
        ek['ekf_h'] = m.relative_alt / 1000.0
    elif tip == 'SIM_STATE':                                 # simülatörün gerçek yüksekliği (SITL)
        ek['sim_goruldu'] = True
        if ek['sim_h0'] is None:
            ek['sim_h0'] = m.alt
        ek['sim_h'] = m.alt - ek['sim_h0']
    elif tip == 'LOCAL_POSITION_NED':
        ek['ekf'] = (m.vx, m.vy)
    elif tip == 'SIMSTATE':                                  # simülatörün gerçek konumu: gerçek hız buradan
        t, konum = time.monotonic(), (m.lat / 1e7, m.lng / 1e7)
        if ek['gercek'] is not None and t - ek['gercek_t'] > 0.15:
            dt = t - ek['gercek_t']
            k = (konum[0] - ek['gercek'][0]) * 111320.0 / dt
            d = (konum[1] - ek['gercek'][1]) * 111320.0 * math.cos(math.radians(konum[0])) / dt
            ek['gercek_v'] = (k, d)
            ek['gercek'], ek['gercek_t'] = konum, t
        elif ek['gercek'] is None:
            ek['gercek'], ek['gercek_t'] = konum, t
    elif tip == 'DISTANCE_SENSOR':
        ek['mesafe'] = m.current_distance / 100.0
    elif tip == 'OPTICAL_FLOW' and kamera_dosya is not None:
        g, e, r = ek['gps'], ek['ekf'], ek['gercek_v']
        alanlar = [f'{time.monotonic() - ou.T0:.2f}', ek['bolum'], ou.durum['etiket'], _y(ek['yaw'], 1),
                   _y(m.flow_comp_m_x, 4), _y(m.flow_comp_m_y, 4), _y(ek['mesafe'], 2), m.quality,
                   _y(g[0], 3), _y(g[1], 3), _y(e[0], 3), _y(e[1], 3), _y(r[0], 3), _y(r[1], 3),
                   _y(ek['roll'], 2), _y(ek['pitch'], 2), _y(ek['imu_vk'], 4), _y(ek['imu_vd'], 4), ek['imu_n'],
                   _y(ek['gps_h'], 3), _y(ek['baro_h'], 3), _y(ek['ekf_h'], 3), _y(ek['sim_h'], 3), _y(ek['imu_vz'], 4)]
        kamera_dosya.write(','.join(str(a) for a in alanlar) + '\n')
        ek['kamera_satir'] += 1


def _y(x, n):
    return '' if x is None else round(x, n)


def adim():
    """otomatik_ucus'un tek döngüsü + hız komutunu 0,5 sn'de bir tekrar gönderme."""
    _orijinal_adim()
    simdi = time.monotonic()
    if hedef['aktif'] and simdi >= hedef['sonraki']:
        hedef['sonraki'] = simdi + KOMUT_ARALIGI
        ou.baglanti.mav.set_position_target_local_ned_send(
            0, ou.baglanti.target_system, ou.baglanti.target_component, mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            hedef['maske'], 0, 0, 0, hedef['vk'], hedef['vd'], hedef['vz'], 0, 0, 0,
            math.radians(hedef['yaw']), math.radians(hedef['yaw_hizi']))


def satir_yaz(simdi):
    """otomatik_ucus.satir_yaz ile aynı satır + sona iki sütun: bolum, yaw_hizi_dps."""
    if simdi - ou.durum['son_paket'] > 3:
        return
    son = ou.son
    if son['armed'] is None or son['voltaj'] is None or son['irtifa'] is None:
        return
    alanlar = [
        f'{simdi - ou.T0:.1f}', ou.durum['etiket'], son['armed'], son['voltaj'], son['akim'], son['kalan'],
        son['irtifa'], son['hiz'], son['gaz'], son['tirmanma'],
        son['m1'], son['m2'], son['m3'], son['m4'],
        son['uydu'], son['enlem'], son['boylam'], ou.baglanti.flightmode,
        son['roll'], son['pitch'], ek['bolum'], _y(ek['yaw_hizi'], 1),
    ]
    ou.dosya.write(','.join('' if a is None else str(a) for a in alanlar) + '\n')
    ou.dosya.flush()
    ou.durum['satir'] += 1
    if simdi - ou.T0 > 15 and ek['kamera_satir'] == 0 and not ek['kamera_uyarildi']:
        # 9 Aralik: sistem OPTIK=1 olmadan acilinca 3 ucusun kamera dosyasi bos kaldi, kimse fark etmedi
        ek['kamera_uyarildi'] = True
        print('UYARI: kameradan (OPTICAL_FLOW) hic mesaj gelmiyor, _kamera.csv bos kalacak. '
              'Sistem OPTIK=1 ile acildi mi? (OPTIK=1 bash scripts/baslat.sh)  Ctrl+C ile durdurabilirsin.')
        ou.olay('UYARI: kamera mesaji yok (OPTIK=1 degil mi?)')
    if simdi - ou.T0 > 15 and not ek['sim_goruldu'] and not ek.get('sim_uyarildi'):
        ek['sim_uyarildi'] = True
        print('BILGI: SIM_STATE gelmiyor; gercek yukseklik sutunu (sim_h) bos kalacak. Kayit yine kullanilabilir.')
        ou.olay('BILGI: SIM_STATE yok (sim_h bos)')
    if simdi - ou.durum['son_yazdirma'] >= 10:
        ou.durum['son_yazdirma'] = simdi
        print(f"{simdi - ou.T0:5.0f} sn | {ou.durum['etiket']:<14} | {ek['bolum']:<18} | hiz {son['hiz']} | "
              f"motor {son['m1']} {son['m2']} {son['m3']} {son['m4']} | V {son['voltaj']} A {son['akim']} | "
              f"irtifa {son['irtifa']}")


ou.guncelle = guncelle
ou.adim = adim
ou.satir_yaz = satir_yaz


# ---------------------------------------------------------------------------
# Rotayı uçma ve arıza zamanlaması
# ---------------------------------------------------------------------------
class ArizaPlani:
    """Arıza uçuşunda: önce 40 sn normal, sonra her arıza 30 sn açık + 30 sn toparlanma
    (otomatik_ucus ile aynı zamanlama). Arızalar rota uçulurken açılıp kapanır."""

    def __init__(self, plan):
        self.plan = list(plan)
        self.sira = 0            # sıradaki arızanın numarası
        self.acik = None         # şu an açık olan arıza (yoksa None)
        self.sonraki = time.monotonic() + ou.BASLANGIC_SN

    def bitti(self):
        return self.sira >= len(self.plan) and self.acik is None and time.monotonic() >= self.sonraki

    def kontrol(self):
        if time.monotonic() < self.sonraki:
            return
        if self.acik is not None:                      # açık arızanın süresi doldu: kapat
            ad, _, geri_al = self.acik
            for p, v in geri_al:
                ou.param_ayarla(p, v)
            ou.durum['etiket'] = 'normal'
            ou.olay(f'ARIZA BITTI: {ad}')
            self.acik = None
            self.sonraki = time.monotonic() + ou.TOPARLANMA_SN
            return
        if self.sira > 0 and not ou.batarya_normal_mi():   # toparlanma bitti: batarya gerçekten normale döndü mü?
            ou.durum['etiket'] = 'bilinmiyor'
            raise ou.Hata(f"ariza sonrasi batarya modeli normale donmedi (V {ou.son['voltaj']}, "
                          f"A {ou.son['akim']}): bu kosudaki 'normal' etiketleri guvenilmez")
        if self.sira < len(self.plan):                 # sıradaki arızayı aç
            ad, uygula, _ = self.plan[self.sira]
            ou.olay(f'ARIZA BASLIYOR: {ad} (bolum {ek["bolum"]})')
            for p, v in uygula:
                ou.param_ayarla(p, v)
            ou.durum['etiket'] = ad
            self.acik = self.plan[self.sira]
            self.sira += 1
            self.sonraki = time.monotonic() + ou.ARIZA_SN


def parca_uc(parca, ariza=None):
    ad, sn, vk, vd, vz, maske, yaw, yaw_hizi = parca
    ek['bolum'] = ad
    hedef.update(aktif=True, vk=vk, vd=vd, vz=vz, maske=maske, yaw=yaw, yaw_hizi=yaw_hizi, sonraki=0.0)
    bitis = time.monotonic() + sn
    while time.monotonic() < bitis:
        ou.adim()
        if ariza is not None:
            ariza.kontrol()


# Kontrol uçuşu (11 Aralık): SITL'de GPS yüksekliğine ve mesafe sensörüne gürültü. Amaç: bu gürültü drone'un
# uçuşunu değiştiriyor mu? Değerler bilerek "gerçekçi"den büyük: büyük gürültüde bile uçuş değişmiyorsa
# gerçekçi gürültüde de değişmez. SITL kaynak kodu (ArduPilot master, 11 Aralık):
#   SIM_GPS1_NOISE   : GPS yüksekliğine NOISE x sin(t x 0,0005/ms) -> 12,6 sn periyotlu dalga (m)
#   SIM_GPS1_DRFTALT : GPS yüksekliğine DRFTALT x sin(t x 0,02/sn) -> ~314 sn periyotlu dalga (m)
#   SIM_SONAR_RND    : mesafeye SONAR_RND x rand_float(); rand_float -1..+1 düz dağılım (m)
GURULTU = [('SIM_GPS1_NOISE', 1.0), ('SIM_GPS1_DRFTALT', 4.0), ('SIM_SONAR_RND', 0.3)]

# Uçuşu yükseklik için hangi sensörlerin etkileyebileceğini gösteren ArduPilot ayarları (başta olaylara yazılır)
YUKSEKLIK_AYARLARI = ['EK3_SRC1_POSZ', 'EK3_SRC1_VELZ', 'EK3_RNG_USE_HGT', 'EK3_OGN_HGT_MASK', 'SURFTRAK_MODE']


def param_oku(ad, sn=3.0):
    """Bir ArduPilot ayarını sorar; gelmezse None (o sürümde bu ayar yok olabilir)."""
    ou.param_degerleri.pop(ad, None)
    for _ in range(3):
        ou.baglanti.mav.param_request_read_send(ou.baglanti.target_system, ou.baglanti.target_component,
                                                ad.encode(), -1)
        if ou.bekle_kosul(lambda: ad in ou.param_degerleri, sn):
            return ou.param_degerleri[ad]
    return None


def ucus(tip, plan, ruzgar=None, gurultu=False):
    ou.param_ayarla('DISARM_DELAY', 60)
    for a in YUKSEKLIK_AYARLARI:
        v = param_oku(a)
        ou.olay(f'AYAR {a} = ' + ('yok (cevap gelmedi)' if v is None else f'{v:g}'))
    if gurultu:
        for a, v in GURULTU:
            ou.param_ayarla(a, v)
        ou.olay('GURULTU acik: ' + ', '.join(f'{a} {v:g}' for a, v in GURULTU))
    if ruzgar is not None:                      # SITL rüzgârı: kalkıştan önce ayarlanır
        hiz, yon, esinti = ruzgar
        ou.param_ayarla('SIM_WIND_DIR', yon)
        ou.param_ayarla('SIM_WIND_TURB', esinti)
        ou.param_ayarla('SIM_WIND_SPD', hiz)
        ou.olay(f'RUZGAR: {hiz:g} m/s, yon {yon:g} derece, esinti {esinti:g} m/s')
    ou.mod_ayarla('GUIDED')
    ou.arm_et()
    ou.kalkis()
    ou.durum['havada'] = True
    ek['bolum'] = 'dur'
    hedef.update(aktif=True, vk=0, vd=0, vz=0, maske=MASKE_BURUN_GIDIS, yaw=0, yaw_hizi=0)
    ou.olay(f'kararlasma bekleniyor ({ou.KARARLI_SN} sn)')
    ou.bekle(ou.KARARLI_SN)
    if not ou.batarya_normal_mi():
        raise ou.Hata(f"baslangicta batarya modeli normal degil (V {ou.son['voltaj']}, A {ou.son['akim']}). "
                      "Onceki kosudan kalan ariza olabilir: baslat.sh ile SITL'i yeniden baslat")
    ou.durum['etiket'] = 'normal'
    if tip == 'normal':
        ou.olay('ROTA basladi (1 tur, arizasiz)')
        for p in tur():
            parca_uc(p)
    else:
        ariza = ArizaPlani(plan)
        n = 0
        while not ariza.bitti():
            n += 1
            ou.olay(f'ROTA turu {n}')
            for p in tur():
                parca_uc(p, ariza)
                if ariza.bitti():
                    break
    ek['bolum'] = 'dur'
    parca_uc(('dur', 5, 0, 0, 0, MASKE_BURUN_GIDIS, 0, 0))
    hedef['aktif'] = False
    ou.durum['havada'] = False
    ou.mod_ayarla('LAND')
    if not ou.bekle_kosul(lambda: ou.son['armed'] == 0, 180):
        raise ou.Hata('inis sonrasi disarm olmadi')
    ou.olay('inis tamam, disarm')


def mesaj_hizlarini_iste():
    # Exporter'ın istediği hızlarla aynı (ATTITUDE 50, GPS 10, motor/batarya/VFR 4, SIMSTATE 5) + kamera,
    # mesafe sensörü ve EKF hızı 10 Hz, ivmeölçer (RAW_IMU) 50 Hz. Exporter kapalıyken de gerekli mesajlar gelsin diye.
    # 10 Aralık: barometre (SCALED_PRESSURE, 29) ve simülatörün gerçek durumu (SIM_STATE, 108) 10 Hz.
    for mid, hz in ((30, 50), (24, 10), (36, 4), (147, 4), (74, 4), (33, 10), (164, 5),
                    (100, 10), (132, 10), (32, 10), (27, 50), (29, 10), (108, 10)):
        ou.komut(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, mid, int(1e6 / hz))


def main(argv=None):
    global kamera_dosya
    args = (sys.argv if argv is None else argv)[1:]
    if len(args) < 2 or args[1] not in ('normal', 'ariza'):
        print(__doc__)
        return 2
    ad, tip = args[0], args[1]
    global YUKSEKLIK_ROTASI
    ruzgar = None
    gurultu = False
    kalan = []
    for a in args[2:]:
        if a == 'yukseklik':
            YUKSEKLIK_ROTASI = True
            continue
        if a == 'gurultu':
            gurultu = True
            continue
        if a.startswith('ruzgar='):
            try:
                v = [float(x) for x in a.split('=', 1)[1].split(',')]
                hiz = v[0]
                ruzgar = (hiz, v[1] if len(v) > 1 else 45.0, v[2] if len(v) > 2 else round(hiz / 3, 1))
            except (ValueError, IndexError):
                print(f"Ruzgar yazimi anlasilmadi: {a}  (ornek: ruzgar=6  ya da  ruzgar=6,45,2)")
                return 2
        else:
            kalan.append(a)
    filtre = kalan[0] if kalan else None
    if ruzgar is not None:
        # Uçuş bitince (hata ya da Ctrl+C olsa bile) rüzgâr sıfırlansın: güvenli_son bu listeyi uygular
        ou.TEMIZLIK = ou.TEMIZLIK + [('SIM_WIND_SPD', 0.0), ('SIM_WIND_TURB', 0.0)]
    if YUKSEKLIK_ROTASI:
        if tip == 'ariza':
            print('yukseklik rotasi sadece normal ucusta kullanilir (rota 1 m\'ye iner, dusme esigi 0,5 m olur)')
            return 2
        ou.DUSME_ESIGI = 0.5        # sadece bu uçuşta: rota 1 m'ye iner; arıza verilmiyor
    if gurultu:
        # Uçuş bitince (hata ya da Ctrl+C olsa bile) gürültü kapansın
        ou.TEMIZLIK = ou.TEMIZLIK + [(a, 0.0) for a, _ in GURULTU]
    if tip == 'ariza':
        secili = [a for a in ou.ARIZALAR if (filtre in a[0] if filtre else a[0] in VARSAYILAN_ARIZALAR)]
        if not secili:
            print(f"'{filtre}' ile eslesen ariza yok. Etiketler: " + ', '.join(a[0] for a in ou.ARIZALAR))
            return 2
    else:
        secili = []
    tohum = int(time.time())
    plan = list(secili)
    random.Random(tohum).shuffle(plan)

    os.makedirs(ou.KLASOR, exist_ok=True)
    damga = datetime.now().strftime('%Y%m%d_%H%M%S')
    taban = os.path.join(ou.KLASOR, f'ucus_{ad}_{damga}')

    ou.sifirla()
    ou.baglanti = mavutil.mavlink_connection(BAGLANTI)
    print(f'{BAGLANTI} dinleniyor, heartbeat bekleniyor...')
    if ou.baglanti.wait_heartbeat(timeout=15) is None:
        print('Heartbeat gelmedi. Sistem acik mi? (OPTIK=1 scripts/baslat.sh)')
        return 1
    mesaj_hizlarini_iste()

    ou.dosya = open(taban + '.csv', 'w')
    ou.dosya.write(ou.BASLIK + ',bolum,yaw_hizi_dps\n')
    ou.olay_dosya = open(taban + '_olaylar.csv', 'w')
    ou.olay_dosya.write('zaman_sn,olay\n')
    kamera_dosya = open(taban + '_kamera.csv', 'w')
    kamera_dosya.write('zaman_sn,bolum,etiket,yaw_der,comp_x,comp_y,mesafe,kalite,'
                       'gps_k,gps_d,ekf_k,ekf_d,gercek_k,gercek_d,'
                       'roll_der,pitch_der,imu_vk,imu_vd,imu_n,'
                       'gps_h,baro_h,ekf_h,sim_h,imu_vz\n')
    ou.T0 = time.monotonic()
    ou.durum['son_yazdirma'] = ou.durum['sonraki_yazim'] = ou.durum['son_paket'] = ou.T0
    tur_sn = sum(p[1] for p in tur())
    print(f'Kayit: {taban}.csv  (+ _kamera.csv, _olaylar.csv)')
    if tip == 'normal':
        print(f'Normal ucus: rota 1 tur, yaklasik {tur_sn / 60:.1f} dk (kalkis ve inis haric)')
    else:
        sure = ou.BASLANGIC_SN + len(plan) * (ou.ARIZA_SN + ou.TOPARLANMA_SN)
        print(f'Ariza ucusu: {len(plan)} ariza, yaklasik {sure / 60:.1f} dk (kalkis ve inis haric)')
    ou.olay(f'tip {tip}, tohum {tohum}, ruzgar {ruzgar or "yok"}, yukseklik rotasi {"var" if YUKSEKLIK_ROTASI else "yok"}, '
            f'gurultu {"var" if gurultu else "yok"}, dusme esigi {ou.DUSME_ESIGI:g} m, '
            f'plan: ' + (' '.join(a[0] for a in plan) or '-'))

    cikis = 0
    try:
        ucus(tip, plan, ruzgar, gurultu)
    except ou.Dusme as e:
        ou.durum['etiket'] = 'dusme'
        ou.olay(f'DUSME ALGILANDI: {e}')
        cikis = 1
    except KeyboardInterrupt:
        ou.olay('kullanici durdurdu (Ctrl+C)')
        cikis = 1
    except ou.Hata as e:
        ou.olay(f'HATA: {e}')
        cikis = 1
    finally:
        hedef['aktif'] = False
        ou.guvenli_son()
        ou.dosya.close()
        ou.olay_dosya.close()
        kamera_dosya.close()
    print(f"Kaydedilen satir: {ou.durum['satir']}")
    print(f'Dosyalar: {taban}.csv, {taban}_kamera.csv')
    return cikis


if __name__ == '__main__':
    sys.exit(main())
