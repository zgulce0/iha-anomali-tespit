# ===========================================================================
# BU DOSYA NE YAPAR?
# Optical flow (sanal kamera) kalibrasyon uçuşu. Saldırı yok. Drone'a 1 m/s ile sırayla kuzey,
# doğu, güney, batı yönünde uçmasını söyler; sonra burnunu doğuya (90°) çevirip aynısını tekrarlar.
# Bu sırada kameranın değerlerini, GPS hızını, gerçek hızı (simülatör) ve drone'un yönünü kaydeder.
# Amaç: kameranın eksenlerini (hangi değer hangi yöne karşılık gelir) ve gürültüsünü ölçmek.
#
# Kullanım (proje kökünden; sistem OPTIK=1 scripts/baslat.sh ile açık; spoof_demo.py ve
# optik_bak.py KAPALI, çünkü bu program da drone'a komut veriyor ve 14554 kapısını kullanıyor):
#     venv/bin/python analiz/optik_kalibrasyon.py
# Çıktı: ekrana her bacağın ortalamaları; ayrıca veri/optik_kalibrasyon_<tarih>.csv
# ===========================================================================
"""Optical flow kalibrasyon ucusu: kare cizer, iki farkli burun yonunde."""
import csv
import math
import os
import time
from datetime import datetime

from pymavlink import mavutil

BAGLANTI = 'udpin:127.0.0.1:14554'
KLASOR = os.path.expanduser('~/iha-anomali-tespit/veri')
IRTIFA = 10.0
HIZ = 1.0           # m/s
BACAK_SN = 8.0      # her yonde bu kadar ucar
BEKLE_SN = 4.0      # bacaklar arasinda durur
YONLER = [('kuzey', 1, 0), ('dogu', 0, 1), ('guney', -1, 0), ('bati', 0, -1)]
BURUNLAR = [0, 90]  # derece: once kuzeye, sonra doguya bakarak
OPTICAL_FLOW, DISTANCE_SENSOR, ATTITUDE = 100, 132, 30
# GUIDED hiz komutu: konum, ivme ve yaw hizi yok sayilir; vx, vy, vz ve YAW kullanilir. Yaw verilmezse ArduPilot
# burnu gidis yonune cevirir (ilk denemede oyle oldu: her bacakta yaw = gidis yonu, yanal eksen olculemedi).
HIZ_MASKESI = 0b100111000111

son = {'yaw': None, 'gps': None, 'gercek': None, 'gercek_t': None, 'gercek_v': (None, None),
       'irtifa': None, 'armed': False, 'mod': None, 'mesafe': None}


def mesaj_isle(m):
    tip = m.get_type()
    if tip == 'ATTITUDE':
        son['yaw'] = math.degrees(m.yaw) % 360
    elif tip == 'GPS_RAW_INT' and m.vel != 65535 and m.cog != 65535:
        v, rota = m.vel / 100.0, math.radians(m.cog / 100.0)
        son['gps'] = (v * math.cos(rota), v * math.sin(rota))
    elif tip == 'SIMSTATE':
        t, konum = time.monotonic(), (m.lat / 1e7, m.lng / 1e7)
        if son['gercek'] is not None and t - son['gercek_t'] > 0.15:
            dt = t - son['gercek_t']
            k = (konum[0] - son['gercek'][0]) * 111320.0 / dt
            d = (konum[1] - son['gercek'][1]) * 111320.0 * math.cos(math.radians(konum[0])) / dt
            son['gercek_v'] = (k, d)
            son['gercek'], son['gercek_t'] = konum, t
        elif son['gercek'] is None:
            son['gercek'], son['gercek_t'] = konum, t
    elif tip == 'DISTANCE_SENSOR':
        son['mesafe'] = m.current_distance / 100.0
    elif tip == 'GLOBAL_POSITION_INT':
        son['irtifa'] = m.relative_alt / 1000.0
    elif tip == 'HEARTBEAT' and m.type != mavutil.mavlink.MAV_TYPE_GCS:
        son['armed'] = bool(m.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)


def bekle(b, sn, kayit=None, etiket=None, komut=None):
    """sn saniye boyunca mesajlari isle; komut verildiyse 0,5 sn'de bir tekrar gonder."""
    t0 = time.monotonic()
    son_komut = -1.0
    while time.monotonic() - t0 < sn:
        if komut is not None and time.monotonic() - son_komut > 0.5:
            komut()
            son_komut = time.monotonic()
        m = b.recv_match(blocking=True, timeout=0.2)
        if m is None:
            continue
        mesaj_isle(m)
        if m.get_type() == 'OPTICAL_FLOW' and kayit is not None:
            g, r = son['gps'] or (None, None), son['gercek_v']
            kayit.append(dict(t=round(time.monotonic(), 3), bacak=etiket, yaw=son['yaw'],
                              comp_x=m.flow_comp_m_x, comp_y=m.flow_comp_m_y, rate_x=m.flow_rate_x,
                              rate_y=m.flow_rate_y, yerden=m.ground_distance, mesafe=son['mesafe'],
                              kalite=m.quality,
                              gps_k=g[0], gps_d=g[1], gercek_k=r[0], gercek_d=r[1]))


def havalan(b):
    b.set_mode('GUIDED')
    bekle(b, 2)
    if son['armed'] and son['irtifa'] and son['irtifa'] > IRTIFA - 2:
        print(f'Drone zaten havada ({son["irtifa"]:.1f} m).')
        return
    print('Arm ediliyor ve kalkiliyor...')
    for _ in range(10):
        b.mav.command_long_send(b.target_system, b.target_component,
                                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
        bekle(b, 2)
        if son['armed']:
            break
    b.mav.command_long_send(b.target_system, b.target_component, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                            0, 0, 0, 0, 0, 0, 0, IRTIFA)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 40 and not (son['irtifa'] and son['irtifa'] > IRTIFA - 1):
        bekle(b, 1)
    print(f'Havada: {son["irtifa"] or 0:.1f} m')


def main():
    print(f'Baglaniliyor ({BAGLANTI})...')
    b = mavutil.mavlink_connection(BAGLANTI)
    b.wait_heartbeat(timeout=30)
    for mid, hz in ((OPTICAL_FLOW, 10), (DISTANCE_SENSOR, 10), (ATTITUDE, 10)):
        b.mav.command_long_send(b.target_system, b.target_component,
                                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0, mid, int(1e6 / hz), 0, 0, 0, 0, 0)
    havalan(b)
    kayit = []

    burun_rad = [0.0]

    def hiz_gonder(vk, vd):
        return lambda: b.mav.set_position_target_local_ned_send(
            0, b.target_system, b.target_component, mavutil.mavlink.MAV_FRAME_LOCAL_NED, HIZ_MASKESI,
            0, 0, 0, vk, vd, 0, 0, 0, 0, burun_rad[0], 0)

    for burun in BURUNLAR:
        burun_rad[0] = math.radians(burun)
        print(f'Burun {burun} dereceye ceviriliyor...')
        b.mav.command_long_send(b.target_system, b.target_component, mavutil.mavlink.MAV_CMD_CONDITION_YAW,
                                0, burun, 30, 0, 0, 0, 0, 0)
        bekle(b, 6)
        bekle(b, BEKLE_SN, kayit, f'burun{burun}_dur', hiz_gonder(0, 0))
        for ad, k, d in YONLER:
            print(f'   burun {burun}: {ad} ({HIZ:g} m/s, {BACAK_SN:g} sn)')
            bekle(b, BACAK_SN, kayit, f'burun{burun}_{ad}', hiz_gonder(k * HIZ, d * HIZ))
            bekle(b, BEKLE_SN, kayit, f'burun{burun}_dur', hiz_gonder(0, 0))
    bekle(b, 2, None, None, hiz_gonder(0, 0))

    os.makedirs(KLASOR, exist_ok=True)
    yol = os.path.join(KLASOR, f'optik_kalibrasyon_{datetime.now():%Y%m%d_%H%M%S}.csv')
    with open(yol, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(kayit[0].keys()))
        w.writeheader()
        w.writerows(kayit)

    # Her bacagin ortalamasi (bacagin ilk 3 sn'si hizlanma oldugu icin atlanir)
    print('\nBACAK ORTALAMALARI (ilk 3 sn atlandi)')
    print(f'{"bacak":18s} {"yaw":>5s} | {"GPS k":>6s} {"GPS d":>6s} | {"gercek k":>8s} {"gercek d":>8s} | '
          f'{"comp_x*h":>8s} {"comp_y*h":>8s} | {"comp_x std*h":>12s} {"n":>4s}')
    bacaklar = []
    for r in kayit:
        if not bacaklar or bacaklar[-1][0] != r['bacak'] or r['t'] - bacaklar[-1][1][-1]['t'] > 1.0:
            bacaklar.append((r['bacak'], [r]))
        else:
            bacaklar[-1][1].append(r)
    for ad, rs in bacaklar:
        rs = [r for r in rs if r['t'] - rs[0]['t'] >= 3.0]
        if len(rs) < 5:
            continue

        def ort(a):
            v = [r[a] for r in rs if r[a] is not None]
            return sum(v) / len(v) if v else float('nan')
        h = ort('mesafe')   # OPTICAL_FLOW.ground_distance SITL'de 0 geliyor: yukseklik mesafe sensorunden
        cx = [r['comp_x'] * h for r in rs]
        mx = sum(cx) / len(cx)
        sx = math.sqrt(sum((c - mx) ** 2 for c in cx) / max(len(cx) - 1, 1))
        print(f'{ad:18s} {ort("yaw"):5.0f} | {ort("gps_k"):+6.2f} {ort("gps_d"):+6.2f} | '
              f'{ort("gercek_k"):+8.2f} {ort("gercek_d"):+8.2f} | {mx:+8.2f} {ort("comp_y") * h:+8.2f} | '
              f'{sx:12.2f} {len(rs):4d}')
    print(f'\nKaydedildi: {yol}')


if __name__ == '__main__':
    main()
