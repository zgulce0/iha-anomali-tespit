# ===========================================================================
# BU DOSYA NE YAPAR?
# Optical flow (aşağı bakan sanal kamera) simülasyonda çalışıyor mu, ona bakar. Tespit yapmaz.
# Saniyede bir satır yazar: GPS'in söylediği hız, simülatörün bildiği gerçek hız ve kameranın
# ölçtüğü hız (yerden yükseklikle birlikte). Saldırı yokken üçü yakın olmalı; GPS'e saldırı
# yapılınca GPS ayrılmalı, kamera gerçek hızla kalmalı.
#
# Kullanım (proje kökünden; sistem OPTIK=1 scripts/baslat.sh ile açık):
#     venv/bin/python analiz/optik_bak.py
# Ctrl+C ile çıkılır. Demo (exporter/spoof_demo.py) ayrı bir pencerede aynı anda çalışabilir.
# ===========================================================================
"""Optical flow kontrolu: GPS hizi, gercek hiz ve kamera hizi yan yana."""
import math
import time

from pymavlink import mavutil

BAGLANTI = 'udpin:127.0.0.1:14554'   # baslat.sh bu porta da yayin yapiyor (demo 14553, exporter 14551)
OPTICAL_FLOW, DISTANCE_SENSOR = 100, 132
PARAMLAR = ['SIM_FLOW_ENABLE', 'FLOW_TYPE', 'RNGFND1_TYPE']


def mesafe_ne(a, b):
    """Iki (enlem, boylam) derece arasi kuzey ve dogu farki (m)."""
    kuzey = (b[0] - a[0]) * 111320.0
    dogu = (b[1] - a[1]) * 111320.0 * math.cos(math.radians(a[0]))
    return kuzey, dogu


def main():
    print(f'Baglaniliyor ({BAGLANTI})...')
    b = mavutil.mavlink_connection(BAGLANTI)
    b.wait_heartbeat(timeout=30)
    print('Baglandi. Kamera mesajlari isteniyor (10 Hz).')
    for mid in (OPTICAL_FLOW, DISTANCE_SENSOR):
        b.mav.command_long_send(b.target_system, b.target_component,
                                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0, mid, 100000, 0, 0, 0, 0, 0)
    for p in PARAMLAR:
        b.mav.param_request_read_send(b.target_system, b.target_component, p.encode(), -1)

    son = {'gps': None, 'gercek': [], 'akis': [], 'mesafe': None, 'yaw': None}
    sayac = {'OPTICAL_FLOW': 0, 'DISTANCE_SENSOR': 0}
    t_yaz = time.monotonic() + 1.0
    print('  sn | GPS hizi (kuzey, dogu) | GERCEK hiz (kuzey, dogu) | KAMERA (1 sn ortalama): comp_x comp_y  '
          'yukseklik  hiz~|comp|*h  kalite | mesaj/sn')
    t0 = time.monotonic()
    while True:
        m = b.recv_match(blocking=True, timeout=1.0)
        if m is not None:
            tip = m.get_type()
            if tip == 'PARAM_VALUE' and m.param_id in PARAMLAR:
                print(f'   parametre {m.param_id} = {m.param_value:g}')
            elif tip == 'GPS_RAW_INT' and m.vel != 65535 and m.cog != 65535:
                v, rota = m.vel / 100.0, math.radians(m.cog / 100.0)
                son['gps'] = (v * math.cos(rota), v * math.sin(rota))
            elif tip == 'SIMSTATE':
                son['gercek'].append((time.monotonic(), (m.lat / 1e7, m.lng / 1e7)))
                son['gercek'] = [x for x in son['gercek'] if x[0] > time.monotonic() - 1.5]
            elif tip == 'OPTICAL_FLOW':
                sayac['OPTICAL_FLOW'] += 1
                # saniye icindeki tum olcumler biriktirilir: tek olcum gurultulu (SITL kameraya gurultu ekliyor)
                son['akis'].append((m.flow_comp_m_x, m.flow_comp_m_y, m.ground_distance, m.quality))
            elif tip == 'DISTANCE_SENSOR':
                sayac['DISTANCE_SENSOR'] += 1
                son['mesafe'] = m.current_distance / 100.0
        if time.monotonic() < t_yaz:
            continue
        t_yaz += 1.0
        g = son['gps']
        gps = f'{g[0]:+5.2f} {g[1]:+5.2f}' if g else '   yok    '
        gr = son['gercek']
        if len(gr) >= 2 and gr[-1][0] - gr[0][0] > 0.5:
            dk, dd = mesafe_ne(gr[0][1], gr[-1][1])
            dt = gr[-1][0] - gr[0][0]
            gercek = f'{dk / dt:+5.2f} {dd / dt:+5.2f}'
        else:
            gercek = '   yok    '
        a = son['akis']
        son['akis'] = []
        if a:
            n = len(a)
            ox, oy = sum(x[0] for x in a) / n, sum(x[1] for x in a) / n     # 1 saniyelik ortalama
            h = a[-1][2] if a[-1][2] and a[-1][2] > 0 else (son['mesafe'] or 0.0)
            kamera = f'{ox:+6.3f} {oy:+6.3f}  {h:5.1f} m  {math.hypot(ox, oy) * h:5.2f} m/s  {a[-1][3]:3d}'
        else:
            kamera = 'OPTICAL_FLOW mesaji gelmiyor'
        print(f'{time.monotonic() - t0:4.0f} | {gps}           | {gercek}               | {kamera} | '
              f'akis {sayac["OPTICAL_FLOW"]}, mesafe {sayac["DISTANCE_SENSOR"]}')
        sayac = {k: 0 for k in sayac}


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('\nCikildi.')
