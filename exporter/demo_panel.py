"""
Simülasyon kontrol paneli (demo için, 22 Aralık 2026).

Ne işe yarar: Hocalara canlı göstermek için arıza ve saldırıları şalterle (ya da 1-9 tuşlarıyla) verip geri almak.
Panel SALDIRGANI ve ARIZAYI temsil eder; izleme sisteminin parçası DEĞİLDİR. Operatör ekranları (8088, /ops) panelden
habersizdir: ne olduğunu kendi dedektörleriyle bulurlar.

Kullanım (proje kökünden, sistem baslat.sh ile açıkken; toplu_test.py, manevra_ucus.py, demo_ariza.py ÇALIŞMIYORKEN,
çünkü hepsi simülatöre aynı kapıdan (14553) bağlanır):
    venv/bin/python exporter/demo_panel.py
    tarayıcıda: http://localhost:8090

Nasıl çalışır:
  - Simülatörün ayarlarını (SIM_*) MAVLink ile değiştirir; şalter, simülatör ayarı ONAYLAYINCA (PARAM_VALUE) yanar.
  - Yavaş kayma gibi zamanla büyüyen saldırılarda ayar her 0,5 sn'de bir güncellenir (toplu_test.py ile aynı).
  - Aynı anda birden fazla şalter açılabilir (karışık saldırı). GPS'in yatay sapmaları toplanır.
  - Kalkış, rota (kare / düz gidiş-dönüş / yerinde bekle) ve iniş düğmeleri var; rota hız komutlarıyla uçulur.
  - Panel kapanırken (Ctrl+C) açık şalterlerin hepsi geri alınır.
"""
import json
import math
import os
import signal
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from pymavlink import mavutil

BAGLANTI = os.environ.get('DEMO_BAGLANTI', 'udpin:127.0.0.1:14553')
PORT = int(os.environ.get('DEMO_PORT', '8090'))
IRTIFA = 11.0   # 10 değil: barometre arızası bitince ArduPilot ~1 m alçalıyor; model 9 m altında karar vermiyor (23 Aralık)
M_DERECE = 1.0 / 111320.0            # 1 m kaç derece enlem (toplu_test ile aynı)
ADIM_SN = 0.5
MODLAR = {'GUIDED': 4, 'LAND': 9}
EKF_GUVENLIK_VARSAYILAN = 0.8     # ArduCopter FS_EKF_THRESH varsayılanı
MASKE_KONUM = 0b110111111000      # sadece konum (hız, ivme, yaw yok sayılır)
MASKE_HIZ = 0b110111000111        # konum ve ivme yok sayılır, hız kullanılır; yaw yok sayılır: burun gidiş yönüne (manevra_ucus ile aynı)

# Şalterler: tuş, ad, açıklama, ne beklenir (demo anlatımı için), ayarlar. 'gps_x' satırları GPS yatay sapmasıdır
# (metre; açık şalterlerinkiler toplanır), 'rampa' zamanla büyüyen sapma (m/s).
# 'sure': GPS saldırıları bu kadar saniye sonra kendiliğinden kapanır (toplu testteki süreler). Neden: Kalman'ın
# alarmı son belirtiden 30 sn sonra kapanır; saldırı daha uzun açık kalırsa önce sarı "GPS konumu doğrulanamıyor"
# uyarısı çıkar, şalter kapatılınca GPS'in geri dönüşü yeni bir kırmızı alarm açar (bilerek: dönüş ile yeni saldırı
# ayırt edilemiyor; docs/olay_bildirimi.md). Demoda bir saldırı = bir olay görünsün diye süre sınırlı.
SALTERLER = [
    {'tus': '1', 'ad': 'motor3', 'baslik': 'Motor 3 arızası', 'alt': "Motor 3'ün gücü %85'e düşer",
     'bekle': 'Arıza modeli · ~3 sn · Telegram: MOTOR 3 ARIZALI (OLASI)',
     'ac': [('SIM_ENGINE_MUL', 0.85), ('SIM_ENGINE_FAIL', 4)], 'kapa': [('SIM_ENGINE_FAIL', 0)]},
    {'tus': '2', 'ad': 'batarya', 'baslik': 'Batarya arızası', 'alt': 'Batarya voltajı 12,6 V yerine 11,8 V',
     'bekle': 'Arıza modeli · Telegram: BATARYA SORUNU (OLASI)',
     'ac': [('SIM_BATT_VOLTAGE', 11.8)], 'kapa': [('SIM_BATT_VOLTAGE', 12.6)]},
    {'tus': '3', 'ad': 'gps_sicrama', 'baslik': 'GPS sıçraması', 'alt': 'GPS konumu bir anda 10 m kuzeye',
     'bekle': 'Kalman · ~1 sn · Telegram: GPS ŞÜPHELİ · YATAY KONUM', 'gps_x': 10.0, 'sure': 25},
    {'tus': '4', 'ad': 'gps_kayma', 'baslik': 'GPS yavaş kayma', 'alt': 'GPS konumu saniyede 0,5 m kuzeye kayar',
     'bekle': 'Kalman · ~20 sn (önce gri "simülasyon bilgisi") · GPS ŞÜPHELİ · YATAY KONUM', 'rampa': 0.5, 'sure': 40},
    {'tus': '5', 'ad': 'gps_tutarli', 'baslik': 'GPS tutarlı kayma', 'alt': 'GPS hızı ve konumu birlikte, 1 m/s kuzeye',
     'bekle': 'Kalman (hız) + GPS–kamera · Telegram: GPS ŞÜPHELİ · YATAY KONUM',
     'ac': [('SIM_GPS1_GLTV_X', 1.0), ('SIM_GPS1_GLTV_Y', 0.0)], 'kapa': [('SIM_GPS1_GLTV_X', 0.0)], 'sure': 30},
    {'tus': '6', 'ad': 'gps_yukseklik', 'baslik': 'GPS yükseklik saldırısı', 'alt': 'GPS yüksekliği bir anda 10 m fazla',
     'bekle': 'Kalman + yükseklik üçgeni · ~1 sn · GPS ŞÜPHELİ · YÜKSEKLİK',
     'ac': [('SIM_GPS1_GLTCH_Z', 10.0)], 'kapa': [('SIM_GPS1_GLTCH_Z', 0.0)], 'sure': 25},
    {'tus': '7', 'ad': 'barometre', 'baslik': 'Barometre arızası', 'alt': 'İki barometre de 10 m düşük okur (araç yükselir)',
     'bekle': 'Yükseklik üçgeni · ~1 sn · Telegram: BAROMETRE ŞÜPHELİ',
     'ac': [('SIM_BARO_GLITCH', -10.0), ('SIM_BAR2_GLITCH', -10.0)],
     'kapa': [('SIM_BARO_GLITCH', 0.0), ('SIM_BAR2_GLITCH', 0.0)]},
    {'tus': '8', 'ad': 'mesafe', 'baslik': 'Mesafe sensörü arızası', 'alt': 'Mesafe sensörü 2 katı okur',
     'bekle': 'Yükseklik üçgeni · Telegram: MESAFE SENSÖRÜ ŞÜPHELİ',
     'ac': [('SIM_SONAR_SCALE', 5.0)], 'kapa': [('SIM_SONAR_SCALE', 10.0)]},
    {'tus': '9', 'ad': 'jamming', 'baslik': 'GPS jamming', 'alt': 'GPS sinyali karıştırılır (uydu ve fix düşer)',
     'bekle': 'Jamming dedektörü · Telegram: GPS JAMMING ŞÜPHESİ',
     'ac': [('SIM_GPS1_JAM', 1)], 'kapa': [('SIM_GPS1_JAM', 0)], 'sure': 15},   # ~30 sn'de ArduPilot inişe geçiyor
]
ROTALAR = {
    'bekle': [(0.0, 0.0, 5.0)],
    'kare': [(3.0, 0.0, 10.0), (0.0, 3.0, 10.0), (-3.0, 0.0, 10.0), (0.0, -3.0, 10.0)],       # (kuzey, doğu m/s, sn)
    'duz': [(5.0, 0.0, 30.0), (0.0, 0.0, 3.0), (-5.0, 0.0, 30.0), (0.0, 0.0, 3.0)],
}


class Panel:
    def __init__(self):
        self.inis_istendi = False
        self.kilit = threading.RLock()
        self.b = None
        self.parametre = {}             # simülatörün onayladığı son değerler
        self.istenen = {}               # gönderdiğimiz ve onay beklediğimiz değerler
        self.salter = {s['ad']: {'acik': False, 'bas': None} for s in SALTERLER}
        self.drone = {'bagli': False, 'armed': None, 'mod': None, 'irtifa': None, 'son': 0.0, 'uydu': None}
        self.rota, self.rota_bas = None, None
        self.mesaj = 'Simülatöre bağlanılıyor...'
        self.calisiyor = True

    # ---------------------------------------------------------------- MAVLink
    def baglan(self):
        self.b = mavutil.mavlink_connection(BAGLANTI)
        while self.b.wait_heartbeat(timeout=5) is None:      # simülatör henüz açılmadıysa beklemeye devam
            self.mesaj = 'Simülatör bekleniyor (scripts/baslat.sh açık mı?)...'
        for mid, hz in ((33, 4), (24, 2)):
            self.komut(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, mid, int(1e6 / hz))
        self.mesaj = 'Simülatöre bağlı.'
        # başlangıçta hepsini normale çek: önceki bir koşudan kalan ayar şalterle çelişmesin
        self._hepsini_sifirla()

    def komut(self, cmd, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0):
        self.b.mav.command_long_send(self.b.target_system, self.b.target_component, cmd, 0, p1, p2, p3, p4, p5, p6, p7)

    def param(self, ad, deger):
        with self.kilit:
            self.istenen[ad] = float(deger)
        self.b.param_set_send(ad, float(deger))

    def onayli(self, ad):
        return ad in self.istenen and ad in self.parametre and abs(self.parametre[ad] - self.istenen[ad]) < 1e-6 * max(1.0, abs(self.istenen[ad])) + 1e-9

    def okuyucu(self):
        while self.calisiyor:
            m = self.b.recv_match(blocking=True, timeout=1)
            if m is None:
                continue
            t = m.get_type()
            with self.kilit:
                self.drone['son'] = time.monotonic()
                if t == 'HEARTBEAT' and m.get_srcComponent() == 1:
                    self.drone['armed'] = 1 if (m.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) else 0
                    onceki = self.drone['mod']
                    self.drone['mod'] = self.b.flightmode
                    if onceki == 'GUIDED' and self.drone['mod'] in ('LAND', 'RTL') and not self.inis_istendi:
                        # bizim sistemimiz değil: ArduPilot'un kendi güvenlik kuralı (GPS'e güvenemeyince iner)
                        self.rota = None
                        self.mesaj = (f"ArduPilot kendisi {self.drone['mod']} moduna geçti (GPS'e güvenemedi; kendi "
                                      "güvenlik kuralı). Yere inince kontroller 'izlenmiyor' der. Şalterleri "
                                      "kapatıp KALKIŞ'a bas.")
                elif t == 'GLOBAL_POSITION_INT':
                    self.drone['irtifa'] = m.relative_alt / 1000.0
                elif t == 'GPS_RAW_INT':
                    self.drone['uydu'] = m.satellites_visible
                elif t == 'PARAM_VALUE':
                    self.parametre[m.param_id] = float(m.param_value)

    # ---------------------------------------------------------------- şalterler
    def _gps_x(self, simdi):
        m = 0.0
        for s in SALTERLER:
            d = self.salter[s['ad']]
            if d['acik'] and 'gps_x' in s:
                m += s['gps_x']
            if d['acik'] and 'rampa' in s:
                m += s['rampa'] * (simdi - d['bas'])
        return m

    def salter_ayarla(self, ad, acik):
        if self.b is None or self.drone['son'] == 0.0:
            self.mesaj = 'Simülatöre henüz bağlanılmadı.'
            return
        s = next(x for x in SALTERLER if x['ad'] == ad)
        with self.kilit:
            d = self.salter[ad]
            if d['acik'] == acik:
                return
            d['acik'], d['bas'] = acik, (time.monotonic() if acik else None)
        for a, v in (s.get('ac', []) if acik else s.get('kapa', [])):
            self.param(a, v)
        if 'gps_x' in s or 'rampa' in s:
            self.param('SIM_GPS1_GLTCH_X', self._gps_x(time.monotonic()) * M_DERECE)
            self.param('SIM_GPS1_GLTCH_Y', 0.0)
        print(time.strftime('%H:%M:%S'), ('AÇ  ' if acik else 'KAPA'), s['baslik'], flush=True)

    def _hepsini_sifirla(self):
        with self.kilit:
            for d in self.salter.values():
                d['acik'], d['bas'] = False, None
        for s in SALTERLER:
            for a, v in s.get('kapa', []):
                self.param(a, v)
        for a in ('SIM_GPS1_GLTCH_X', 'SIM_GPS1_GLTCH_Y', 'SIM_GPS1_GLTCH_Z', 'SIM_GPS1_GLTV_X', 'SIM_GPS1_GLTV_Y'):
            self.param(a, 0.0)

    def hepsini_geri_al(self):
        self._hepsini_sifirla()
        print(time.strftime('%H:%M:%S'), 'HEPSİNİ GERİ AL', flush=True)

    # ---------------------------------------------------------------- uçuş
    def kalkis(self):
        self.inis_istendi = False
        def is_():
            try:
                self.mesaj = 'Kalkış: GUIDED moda geçiliyor...'
                for _ in range(3):
                    self.komut(mavutil.mavlink.MAV_CMD_DO_SET_MODE, 1, MODLAR['GUIDED'])
                    if self._bekle(lambda: self.drone['mod'] == 'GUIDED', 4):
                        break
                self.mesaj = 'Kalkış: motorlar çalıştırılıyor (ARM)...'
                for _ in range(24):
                    self.komut(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
                    if self._bekle(lambda: self.drone['armed'] == 1, 5):
                        break
                else:
                    self.mesaj = 'ARM olmadı (GPS bekleniyor olabilir). Tekrar dene.'
                    return
                ir = self.drone['irtifa'] or 0
                if ir > 0.5:
                    # zaten havada: ArduPilot kalkış komutunu reddeder ("zaten uçuyor"). Rota durur, araç bulunduğu
                    # yerden hedef yüksekliğe çıkar (23 Aralık: 1,3 m'de kalan araç KALKIŞ'a basınca çıkmıyordu).
                    self.rota = None
                    time.sleep(ADIM_SN * 2)
                    self.b.mav.set_position_target_local_ned_send(
                        0, self.b.target_system, self.b.target_component, mavutil.mavlink.MAV_FRAME_LOCAL_OFFSET_NED,
                        MASKE_KONUM, 0, 0, -(IRTIFA - ir), 0, 0, 0, 0, 0, 0, 0, 0)
                else:
                    self.komut(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, IRTIFA)
                self.mesaj = f'Kalkış: {IRTIFA:g} m hedefleniyor...'
                if self._bekle(lambda: (self.drone['irtifa'] or 0) >= IRTIFA - 1, 60):
                    self.mesaj = 'Havada. Rota seçebilirsin.'
                    self.rota_sec('kare')
                else:
                    self.mesaj = 'Hedef irtifaya çıkılamadı.'
            except Exception as e:      # panel çalışmaya devam etsin
                self.mesaj = f'Kalkış hatası: {e}'
        threading.Thread(target=is_, daemon=True).start()

    def inis(self):
        self.inis_istendi = True
        self.rota = None
        self.komut(mavutil.mavlink.MAV_CMD_DO_SET_MODE, 1, MODLAR['LAND'])
        self.mesaj = 'İniş yapılıyor.'

    def rota_sec(self, ad):
        if ad not in ROTALAR:
            return
        self.rota, self.rota_bas = ad, time.monotonic()
        self.mesaj = {'kare': 'Rota: kare (3 m/s).', 'duz': 'Rota: düz gidiş-dönüş (5 m/s, 150 m).',
                      'bekle': 'Rota: yerinde bekle.'}[ad]

    def _bekle(self, kosul, sn):
        son = time.monotonic() + sn
        while time.monotonic() < son:
            with self.kilit:
                if kosul():
                    return True
            time.sleep(0.2)
        return False

    def dongu(self):
        """0,5 sn'de bir: rota hız komutu ve yavaş kayma rampası."""
        while self.calisiyor:
            simdi = time.monotonic()
            for s in SALTERLER:
                d = self.salter[s['ad']]
                if 'sure' in s and d['acik'] and simdi - d['bas'] >= s['sure']:
                    self.salter_ayarla(s['ad'], False)
            with self.kilit:
                rampa_acik = any(self.salter[s['ad']]['acik'] for s in SALTERLER if 'rampa' in s)
                rota, bas = self.rota, self.rota_bas
                havada = self.drone['armed'] == 1 and self.drone['mod'] == 'GUIDED' and (self.drone['irtifa'] or 0) > 2
            if rampa_acik:
                self.b.param_set_send('SIM_GPS1_GLTCH_X', float(self._gps_x(simdi) * M_DERECE))
            if rota and havada:
                parcalar = ROTALAR[rota]
                tur = sum(p[2] for p in parcalar)
                t = (simdi - bas) % tur
                for vk, vd, sn in parcalar:
                    if t < sn:
                        break
                    t -= sn
                self.b.mav.set_position_target_local_ned_send(
                    0, self.b.target_system, self.b.target_component, mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                    MASKE_HIZ, 0, 0, 0, vk, vd, 0, 0, 0, 0, 0, 0)
            time.sleep(ADIM_SN)

    # ---------------------------------------------------------------- durum
    def durum(self):
        simdi = time.monotonic()
        with self.kilit:
            out = []
            for s in SALTERLER:
                d = self.salter[s['ad']]
                ayarlar = [a for a, _ in (s.get('ac', []) if d['acik'] else s.get('kapa', []))]
                bekliyor = any(not self.onayli(a) for a in ayarlar)
                ek = ''
                if d['acik'] and 'rampa' in s:
                    ek = f"şu an {s['rampa'] * (simdi - d['bas']):.1f} m".replace('.', ',')
                if d['acik'] and 'sure' in s:
                    ek = (ek + ' · ' if ek else '') + f"{max(0, round(s['sure'] - (simdi - d['bas'])))} sn sonra kapanır"
                out.append({'tus': s['tus'], 'ad': s['ad'], 'baslik': s['baslik'],
                            'alt': s['alt'] + (f" · {s['sure']} sn sürer" if 'sure' in s else ''), 'bekle': s['bekle'],
                            'acik': d['acik'], 'onay_bekliyor': bekliyor,
                            'sure_sn': None if not d['acik'] else round(simdi - d['bas']), 'ek': ek})
            dr = dict(self.drone)
            dr['bagli'] = simdi - dr.pop('son') < 3
            return {'salterler': out, 'drone': dr, 'rota': self.rota, 'mesaj': self.mesaj}


PANEL = Panel()
SAYFA = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'demo_panel.html')


class Isleyici(BaseHTTPRequestHandler):
    def _json(self, veri, kod=200):
        b = json.dumps(veri, ensure_ascii=False).encode()
        self.send_response(kod)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(b)

    def do_GET(self):
        if self.path == '/durum':
            return self._json(PANEL.durum())
        if self.path in ('/', '/index.html'):
            with open(SAYFA, 'rb') as f:
                b = f.read()
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(b)
            return
        self.send_error(404)

    def do_POST(self):
        n = int(self.headers.get('Content-Length', 0) or 0)
        try:
            v = json.loads(self.rfile.read(n) or b'{}')
        except ValueError:
            return self._json({'hata': 'json'}, 400)
        if self.path == '/salter' and v.get('ad') in PANEL.salter:
            PANEL.salter_ayarla(v['ad'], bool(v.get('acik')))
        elif self.path == '/komut':
            k = v.get('komut')
            if PANEL.b is None or not PANEL.drone['son']:
                PANEL.mesaj = 'Simülatöre henüz bağlanılmadı.'
            elif k == 'kalkis':
                PANEL.kalkis()
            elif k == 'inis':
                PANEL.inis()
            elif k == 'geri_al':
                PANEL.hepsini_geri_al()
            elif k in ROTALAR:
                PANEL.rota_sec(k)
            else:
                return self._json({'hata': 'komut'}, 400)
        else:
            return self._json({'hata': 'yol'}, 404)
        return self._json(PANEL.durum())

    def log_message(self, *a):
        pass


def kapat(*_):
    print('\nPanel kapanıyor: açık şalterler geri alınıyor...', flush=True)
    try:
        if PANEL.b is not None and PANEL.drone['son']:
            PANEL.hepsini_geri_al()
            PANEL.param('FS_EKF_THRESH', EKF_GUVENLIK_VARSAYILAN)
        time.sleep(1.0)
    finally:
        PANEL.calisiyor = False
        os._exit(0)


def _baglan_ve_baslat():
    PANEL.baglan()
    # Demo boyunca ArduPilot'un EKF güvenlik inişi kapalı: jamming'de ArduPilot GPS'e güvenemeyince kendisi iniyordu
    # (24 Aralık: bazen 5 sn'de, bazen hiç). Bu bizim sistemimizin değil ArduPilot'un davranışı; demo bölünmesin
    # diye kapatılır, panel kapanırken varsayılana (0,8) döner. Gerçek uçuşta açık olmalı.
    PANEL.param('FS_EKF_THRESH', 0.0)
    threading.Thread(target=PANEL.okuyucu, daemon=True).start()
    threading.Thread(target=PANEL.dongu, daemon=True).start()
    print('Simülatöre bağlandı.', flush=True)


def main():
    # sayfa simülatör açılmadan da görünsün: bağlantı arka planda kurulur
    print(f'{BAGLANTI} dinleniyor (simülatör heartbeat bekleniyor)...', flush=True)
    threading.Thread(target=_baglan_ve_baslat, daemon=True).start()
    signal.signal(signal.SIGINT, kapat)
    signal.signal(signal.SIGTERM, kapat)
    print(f'Simülasyon kontrol paneli: http://localhost:{PORT}', flush=True)
    ThreadingHTTPServer(('0.0.0.0', PORT), Isleyici).serve_forever()


if __name__ == '__main__':
    sys.exit(main())
