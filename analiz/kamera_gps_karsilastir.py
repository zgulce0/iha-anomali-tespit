"""
Kamera (optical flow) hizi ile GPS hizini karsilastirir. Kamera testinin olcum betigi.

Ne yapar:
  1. Her _kamera.csv kaydinda kameranin yere gore hizini hesaplar (kuzey, dogu):
       ileri = comp_y * mesafe,  sag = -comp_x * mesafe   (mesafe: lazer mesafe sensoru, m)
       kuzey = ileri*cos(yaw) - sag*sin(yaw),  dogu = ileri*sin(yaw) + sag*cos(yaw)
  2. Kamera ile GPS arasindaki farki 2, 10, 30 ve 60 saniyelik pencerelerde ortalar.
     Normal ucusta bu ortalama farkin en buyuk degeri "gurultu tabani"dir.
  3. Esik = 1.5 x butun kayitlardaki en buyuk deger (ariza modelindeki kuralin aynisi).
     Birini-disarida-birak: esik 3 kayittan cikarilip 4.'de yanlis alarm var mi bakilir.
  4. Saldiri denemesi: kayitlara sonradan sahte GPS hiz sapmasi eklenir (0.1 - 2 m/s,
     rastgele yon ve baslangic). Kac saniyede yakalandigi ve o surede GPS'in kac metre kaydigi yazilir.

Kullanim:
  venv/bin/python analiz/kamera_gps_karsilastir.py veri/ucus_kamera_kontrol_*_kamera.csv veri/ucus_kam_*_kamera.csv

Not: SITL'deki kamera idealdir (gercek kamerada doku, isik, bulaniklik hatalari olur).
"""
import sys
import numpy as np
import pandas as pd

KAYMA = -1                     # kamera GPS'ten ~0.1 sn once: kamerayi 1 ornek geciktirerek karsilastir (olculdu)
PENCERE = {'2 sn': 20, '10 sn': 100, '30 sn': 300, '60 sn': 600}   # 10 Hz ornek
PAY = 1.5


def hazirla(yol):
    d = pd.read_csv(yol)
    psi = np.radians(d.yaw_der)
    ileri, sag = d.comp_y * d.mesafe, -d.comp_x * d.mesafe
    d['kam_k'] = ileri * np.cos(psi) - sag * np.sin(psi)
    d['kam_d'] = ileri * np.sin(psi) + sag * np.cos(psi)
    d['gecerli'] = (d.mesafe >= 2) & (d.kalite > 0)
    return d


def pencere_farki(d, n, gk=None, gd=None):
    gk = (d.gps_k if gk is None else gk).shift(KAYMA)
    gd = (d.gps_d if gd is None else gd).shift(KAYMA)
    rk = (d.kam_k - gk).where(d.gecerli)
    rd = (d.kam_d - gd).where(d.gecerli)
    return np.hypot(rk.rolling(n, min_periods=n).mean(), rd.rolling(n, min_periods=n).mean())


def ilk_yakalama(d, esikler, t0, dv, yon):
    gk, gd = d.gps_k.copy(), d.gps_d.copy()
    gk.iloc[t0:] += dv * np.cos(yon)
    gd.iloc[t0:] += dv * np.sin(yon)
    ilk = None
    for w, n in PENCERE.items():
        ust = np.where(pencere_farki(d, n, gk, gd).values[t0:] > esikler[w])[0]
        if len(ust) and (ilk is None or ust[0] < ilk):
            ilk = ust[0]
    return None if ilk is None else ilk / 10


def main(yollar):
    D = {yol.split('/')[-1].replace('_kamera.csv', ''): hazirla(yol) for yol in yollar}
    print("1) Ham fark (kamera - GPS), tek ornek, m/s")
    for k, d in D.items():
        g = d[d.gecerli]
        print(f"   {k}: ortalama ({(g.kam_k-g.gps_k).mean():+.3f}, {(g.kam_d-g.gps_d).mean():+.3f})  "
              f"std ({(g.kam_k-g.gps_k).std():.3f}, {(g.kam_d-g.gps_d).std():.3f})")

    M = {k: {w: pencere_farki(d, n) for w, n in PENCERE.items()} for k, d in D.items()}
    print("\n2) Pencere ortalamasi farkinin en buyuk degeri (normal ucus, m/s)")
    print("   " + "ucus".ljust(42) + "".join(w.rjust(8) for w in PENCERE))
    for k in D:
        print("   " + k.ljust(42) + "".join(f"{M[k][w].max():8.2f}" for w in PENCERE))
    esikler = {w: PAY * max(M[k][w].max() for k in D) for w in PENCERE}
    print("   " + "ESIK (1.5 x en buyuk)".ljust(42) + "".join(f"{esikler[w]:8.2f}" for w in PENCERE))

    print("\n3) Birini disarida birak (esik diger kayitlardan; bu kayitta esigi asan var mi)")
    for t in D:
        asan = [w for w in PENCERE
                if M[t][w].max() > PAY * max(M[k][w].max() for k in D if k != t)]
        print(f"   {t}: {'YANLIS ALARM: ' + ', '.join(asan) if asan else 'yanlis alarm yok'}")

    print("\n4) Saldiri denemesi: GPS hizina sonradan sabit sapma eklendi (her deger icin kayit basina 25 deneme)")
    rng = np.random.default_rng(7)
    print("   sapma m/s | yakalanan | ortanca sn | en kotu sn | ortanca kayma m | en kotu kayma m")
    for dv in [0.1, 0.15, 0.2, 0.3, 0.5, 1.0, 2.0]:
        sureler = []
        for d in D.values():
            aday = np.where(d.gecerli & (d.zaman_sn > 40) & (d.zaman_sn < d.zaman_sn.max() - 120))[0]
            for _ in range(25):
                sureler.append(ilk_yakalama(d, esikler, int(rng.choice(aday)), dv, rng.uniform(0, 2 * np.pi)))
        s = pd.Series([np.nan if x is None else x for x in sureler])
        print(f"   {dv:9.2f} | {s.notna().sum():3d}/{len(s):3d}   | {s.median():10.1f} | {s.max():10.1f} | "
              f"{dv*s.median():15.1f} | {dv*s.max():15.1f}")


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    main(sys.argv[1:])
