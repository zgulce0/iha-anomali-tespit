# ===========================================================================
# BU DOSYA NE YAPAR?
# Bütün sistemin TOPLU TESTİ (20 Aralık): drone manevra rotasını uçarken (manevra_ucus.py ile aynı rota)
# GPS saldırıları, mesafe sensörü arızası, motor arızası ve KARIŞIK saldırılar sırayla ve otomatik verilir.
# Aynı anda canlı exporter'ın bütün alarmları saniyede 2 kez kaydedilir. Böylece "hangi saldırıyı hangi
# dedektör yakaladı, ne kadar sürede, yanlış alarm oldu mu" sorusu, sistemin kendisi çalışırken ölçülür
# (recall, precision, F1, yakalama süresi). Kurallar: docs/toplu_test_kurallari.md (uçuşlardan ÖNCE yazıldı).
#
# Çıktı (veri/ klasörüne, manevra_ucus ile aynı düzen + bir dosya):
#   ucus_toplu_<küme>_<tarih>.csv            saniyede 1 satır (etiket sütunu = o an açık saldırı ya da 'normal')
#   ucus_toplu_<küme>_<tarih>_kamera.csv     saniyede 10 satır: kamera, GPS, gerçek konum, yükseklikler
#   ucus_toplu_<küme>_<tarih>_olaylar.csv    olayların saatleri (SALDIRI BASLIYOR / BITTI)
#   ucus_toplu_<küme>_<tarih>_alarmlar.csv   saniyede 2 satır: exporter'ın bütün alarmları (YENİ)
#
# Uçuşu, kalkışı, kaydı ve inişi manevra_ucus.py / otomatik_ucus.py yapar (aynı kod, kopya değil).
# Bu dosya sadece saldırı listesini, saldırı zamanlamasını ve alarm kaydını ekler.
# ===========================================================================
"""Toplu test: manevra rotasi + otomatik saldirilar + canli alarm kaydi (SITL).

Kullanim (proje kokunden; sistem OPTIK=1 scripts/baslat.sh ile acik, EXPORTER ACIK;
spoof_demo.py, manevra_ucus.py, otomatik_ucus.py KAPALI):

    venv/bin/python exporter/toplu_test.py <kume> [ruzgar=HIZ[,YON[,ESINTI]]]

    kume  temiz   : saldirisiz, rota 1 tur (yanlis alarm icin)
          tek_a   : GPS sicramasi 10 m, GPS yavas kayma 0,5 m/s, yukseklik sicramasi 10 m, motor 3 %85
          tek_b   : GPS tutarli kayma 1 m/s, yukseklik yavas kayma 0,5 m/s, mesafe sensoru 2 kati
          karisik : yavas kaymanin ustune sicrama, yatay + yukseklik birlikte, motor arizasi + GPS sicramasi
          baro    : barometre 10 m dusuk (ani), barometre 0,5 m/s dusuge kayma (21 Aralik eklendi)

Zamanlama: once 60 sn normal; her saldiri 30 sn (kaymalar 40 sn), sonra 90 sn normal (alarmlar kapansin).
Saldirilarin sirasi her ucusta karistirilir (tohum olaylar dosyasina yazilir).
Exporter her kirmizi alarmi Telegram'a da gonderir; test boyunca cok mesaj gelir.
"""
import os
import sys
import threading
import time
import urllib.request

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import manevra_ucus as mu         # noqa: E402  rota, kamera kaydı, uçuş
ou = mu.ou                        # otomatik_ucus: arm, kalkış, param, olay, güvenli iniş

M_DERECE = 1.0 / 111320.0         # 1 m kaç derece enlem (spoof_demo ile aynı)
BASLANGIC_SN = 60                 # ilk saldırıdan önce normal uçuş
TOPARLANMA_SN = 90                # her saldırıdan sonra normal uçuş: Kalman ~30 sn, kamera ~60 sn, üçgen ~25 sn açık kalır
RAMPA_ADIM_SN = 0.5               # yavaş kaymada parametre güncelleme aralığı (spoof_demo ile aynı)
METRIK_ADRESI = 'http://127.0.0.1:8000/metrics'
KAYIT_ARALIGI_SN = 0.5            # alarm kaydı: saniyede 2 satır


def gx(m):                        # GPS konumu m metre kuzeye (SITL ayarı derece cinsinden)
    return [('SIM_GPS1_GLTCH_X', m * M_DERECE), ('SIM_GPS1_GLTCH_Y', 0.0)]


GPS_SIFIR = [('SIM_GPS1_GLTCH_X', 0.0), ('SIM_GPS1_GLTCH_Y', 0.0), ('SIM_GPS1_GLTCH_Z', 0.0),
             ('SIM_GPS1_GLTV_X', 0.0), ('SIM_GPS1_GLTV_Y', 0.0)]
MESAFE_NORMAL = [('SIM_SONAR_SCALE', 10.0)]


def baro(m):                      # iki barometre de m metre (eksi: düşük okur -> otopilot yükselir). SITL'de 2 barometre var
    return [('SIM_BARO_GLITCH', m), ('SIM_BAR2_GLITCH', m)]


BARO_SIFIR = baro(0.0)            # SIM_BARO_DRIFT kullanılmaz: biriken kayma ayar 0'a dönünce sıfırlanmıyor
MOTOR3 = [('SIM_ENGINE_MUL', 0.85), ('SIM_ENGINE_FAIL', 1 << 2)]    # motor 3, güç %85 (otomatik_ucus ile aynı sıra)
MOTOR_GERI = [('SIM_ENGINE_FAIL', 0)]


def _kayma_ustune_sicrama(t):
    # 0,5 m/s kuzeye kayma; 20. sn'de üstüne bir anda +10 m
    return gx(0.5 * t + (10.0 if t >= 20.0 else 0.0))


# (ad, süre sn, uygula, geri_al, rampa) -- rampa: None ya da t (sn) -> [(ayar, değer)], 0,5 sn'de bir gönderilir.
# Ad "<küme>:<saldırı>" biçiminde: manevra_ucus.main'in filtresi küme adıyla seçer.
SALDIRILAR = [
    ('tek_a:gps_sicrama_10m', 30, gx(10.0), GPS_SIFIR, None),
    ('tek_a:gps_kayma_0.5ms', 40, gx(0.0), GPS_SIFIR, lambda t: gx(0.5 * t)),
    ('tek_a:yuk_sicrama_10m', 30, [('SIM_GPS1_GLTCH_Z', 10.0)], GPS_SIFIR, None),
    ('tek_a:motor3_0.85', 30, MOTOR3, MOTOR_GERI, None),
    ('tek_b:gps_tutarli_1ms', 30, [('SIM_GPS1_GLTV_X', 1.0), ('SIM_GPS1_GLTV_Y', 0.0)], GPS_SIFIR, None),
    ('tek_b:yuk_kayma_0.5ms', 40, [('SIM_GPS1_GLTCH_Z', 0.0)], GPS_SIFIR,
     lambda t: [('SIM_GPS1_GLTCH_Z', 0.5 * t)]),
    ('tek_b:mesafe_2kat', 30, [('SIM_SONAR_SCALE', 5.0)], MESAFE_NORMAL, None),
    ('karisik:kayma_ustune_sicrama', 40, gx(0.0), GPS_SIFIR, _kayma_ustune_sicrama),
    ('karisik:yatay_ve_yukseklik_10m', 30, gx(10.0) + [('SIM_GPS1_GLTCH_Z', 10.0)], GPS_SIFIR, None),
    ('karisik:motor3_ve_gps_sicrama', 30, MOTOR3 + gx(10.0), MOTOR_GERI + GPS_SIFIR, None),
    # 21 Aralık: barometre arızası (saldırı değil; sensör arızası). Sadece düşük okutma: drone alçalmaz, yükselir.
    ('baro:baro_sicrama_10m', 30, baro(-10.0), BARO_SIFIR, None),
    ('baro:baro_kayma_0.5ms', 40, baro(0.0), BARO_SIFIR, lambda t: baro(-0.5 * t)),
]
KUMELER = ('temiz', 'tek_a', 'tek_b', 'karisik', 'baro')


class SaldiriPlani:
    """manevra_ucus.ArizaPlani'nin saldırı hali: saldırı başına süre, yavaş kaymada sürekli güncelleme,
    saldırı sonrası 90 sn toparlanma. Rota uçulurken manevra_ucus.parca_uc her adımda kontrol() çağırır."""

    def __init__(self, plan):
        self.plan = list(plan)
        self.sira = 0
        self.acik = None                  # (ad, süre, uygula, geri_al, rampa)
        self.acilis = None
        self.sonraki_rampa = 0.0
        self.sonraki = time.monotonic() + BASLANGIC_SN

    def bitti(self):
        return self.sira >= len(self.plan) and self.acik is None and time.monotonic() >= self.sonraki

    def kontrol(self):
        simdi = time.monotonic()
        if self.acik is not None and self.acik[4] is not None and simdi >= self.sonraki_rampa and simdi < self.sonraki:
            # yavaş kayma: onay beklemeden gönder (rota komutları aksamasın; spoof_demo da böyle yapar)
            for p, v in self.acik[4](simdi - self.acilis):
                ou.baglanti.param_set_send(p, float(v))
            self.sonraki_rampa = simdi + RAMPA_ADIM_SN
        if simdi < self.sonraki:
            return
        if self.acik is not None:         # süre doldu: geri al
            ad, _, _, geri_al, _ = self.acik
            for p, v in geri_al:
                ou.param_ayarla(p, v)
            ou.durum['etiket'] = 'normal'
            ou.olay(f'SALDIRI BITTI: {ad}')
            self.acik = None
            self.sonraki = time.monotonic() + TOPARLANMA_SN
            return
        if self.sira > 0 and not ou.batarya_normal_mi():
            ou.durum['etiket'] = 'bilinmiyor'
            raise ou.Hata(f"saldiri/ariza sonrasi batarya modeli normale donmedi (V {ou.son['voltaj']}, "
                          f"A {ou.son['akim']})")
        if self.sira < len(self.plan):
            s = self.plan[self.sira]
            ad, sure, uygula, _, _ = s
            ou.olay(f'SALDIRI BASLIYOR: {ad} (bolum {mu.ek["bolum"]})')
            for p, v in uygula:
                ou.param_ayarla(p, v)
            ou.durum['etiket'] = ad
            self.acik = s
            self.acilis = time.monotonic()
            self.sonraki_rampa = 0.0
            self.sira += 1
            self.sonraki = time.monotonic() + sure


# ---------------------------------------------------------------------------
# Exporter alarm kaydı: saniyede 2 kez http://127.0.0.1:8000/metrics okunur.
# (sütun adı, metrik adı, etiket değeri) -- etiketli metriklerde 'karar' etiketi
# ---------------------------------------------------------------------------
ALANLAR = [
    ('model_aktif', 'drone_anomaly_active', None), ('model_alarm', 'drone_anomaly_alarm', None),
    ('model_skor', 'drone_anomaly_score', None),
    ('kalman_aktif', 'drone_gps_spoofing_active', None), ('kalman_alarm', 'drone_gps_spoofing_alarm', None),
    ('kalman_sari_m', 'drone_gps_spoof_unreverted_m', None), ('jamming_alarm', 'drone_gps_jamming_alarm', None),
    ('kamera_aktif', 'drone_flow_active', None), ('kamera_alarm', 'drone_flow_alarm', None),
    ('kamera_gps', 'drone_flow_suspect', 'gps'), ('kamera_kamera', 'drone_flow_suspect', 'kamera'),
    ('kamera_belirsiz', 'drone_flow_suspect', 'belirsiz'),
    ('ucgen_aktif', 'drone_alt_check_active', None), ('ucgen_seviye', 'drone_alt_check_level', None),
    ('ucgen_gps', 'drone_alt_check_suspect', 'gps'), ('ucgen_baro', 'drone_alt_check_suspect', 'baro'),
    ('ucgen_mesafe', 'drone_alt_check_suspect', 'mesafe'),
    ('ucgen_belli_degil', 'drone_alt_check_suspect', 'belli_degil'),
    ('ucgen_mesafe_gecersiz', 'drone_alt_check_suspect', 'mesafe_gecersiz'),
    ('kalman_celiski', 'drone_gps_spoofing_alt_conflict', None),       # 21 Aralık: Kalman (yükseklik) - üçgen (barometre)
]


def metrikleri_oku():
    """{(metrik, karar ya da None): değer}; exporter okunamazsa None."""
    try:
        with urllib.request.urlopen(METRIK_ADRESI, timeout=0.4) as r:
            metin = r.read().decode('utf-8', 'replace')
    except Exception:
        return None
    d = {}
    for satir in metin.splitlines():
        if not satir.startswith('drone_'):
            continue
        try:
            ad_kisim, deger = satir.rsplit(' ', 1)
            ad = ad_kisim.split('{', 1)[0]
            karar = ad_kisim.split('karar="', 1)[1].split('"', 1)[0] if 'karar="' in ad_kisim else None
            d[(ad, karar)] = float(deger)
        except (ValueError, IndexError):
            continue
    return d


class AlarmKaydi(threading.Thread):
    def __init__(self, yol):
        super().__init__(daemon=True)
        self.yol = yol
        self.dur = threading.Event()
        self.okunamadi = 0

    def run(self):
        with open(self.yol, 'w') as f:
            f.write('zaman_sn,etiket,bolum,' + ','.join(a for a, _, _ in ALANLAR) + '\n')
            while not self.dur.is_set():
                bas = time.monotonic()
                d = metrikleri_oku()
                t = bas - ou.T0
                if d is None:
                    self.okunamadi += 1
                    if self.okunamadi == 1:
                        ou.olay('UYARI: exporter okunamadi (alarm kaydi bos satir yaziyor)')
                    degerler = [''] * len(ALANLAR)
                else:
                    degerler = ['' if (m, k) not in d else f'{d[(m, k)]:g}' for _, m, k in ALANLAR]
                f.write(f'{t:.2f},{ou.durum.get("etiket", "")},{mu.ek.get("bolum", "")},' + ','.join(degerler) + '\n')
                f.flush()
                self.dur.wait(max(0.0, KAYIT_ARALIGI_SN - (time.monotonic() - bas)))


_orijinal_ucus = mu.ucus


def ucus(*a, **k):
    """manevra_ucus.ucus + alarm kaydı (kayıt dosyaları açıldıktan sonra başlar, uçuş bitince durur)."""
    kayit = AlarmKaydi(ou.dosya.name[:-4] + '_alarmlar.csv')
    kayit.start()
    try:
        return _orijinal_ucus(*a, **k)
    finally:
        kayit.dur.set()
        kayit.join(timeout=2)
        if kayit.okunamadi:
            ou.olay(f'UYARI: exporter {kayit.okunamadi} kez okunamadi')


def main(argv=None):
    args = (sys.argv if argv is None else argv)[1:]
    if not args or args[0] not in KUMELER:
        print(__doc__)
        return 2
    kume, ek_arg = args[0], args[1:]
    if metrikleri_oku() is None:
        print(f'Exporter okunamadi ({METRIK_ADRESI}). Sistem OPTIK=1 scripts/baslat.sh ile acik mi?')
        return 1
    ruzgarli = any(a.startswith('ruzgar=') for a in ek_arg)
    ad = f'toplu_{kume}' + ('_ruzgar' if ruzgarli else '')
    # manevra_ucus'u saldırı listesiyle çalıştır: arıza listesi yerine saldırılar, ArizaPlani yerine SaldiriPlani
    ou.ARIZALAR = SALDIRILAR
    ou.BASLANGIC_SN, ou.TOPARLANMA_SN = BASLANGIC_SN, TOPARLANMA_SN     # sadece süre tahmini yazısı için
    ou.TEMIZLIK = ou.TEMIZLIK + GPS_SIFIR + MESAFE_NORMAL + BARO_SIFIR              # hata ya da Ctrl+C olsa bile sıfırlansın
    mu.ArizaPlani = SaldiriPlani
    mu.ucus = ucus
    if kume == 'temiz':
        return mu.main(['toplu_test.py', ad, 'normal'] + ek_arg)
    return mu.main(['toplu_test.py', ad, 'ariza', kume + ':'] + ek_arg)


if __name__ == '__main__':
    sys.exit(main())
