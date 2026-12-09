"""
Kamera - ivmeolcer - GPS ucgeni: GPS ile kamera uyusmadiginda hangisi yanlis?

Ivmeolcer drone'un icinde, disaridan sinyal almaz; hizin DEGISIMINI olcer (hizi degil).
Her kaynak icin "kaynagin hizi - ivmeolcerin hiz toplami" hesaplanir; bu fark birkac saniyede
degisiyorsa kaynak, ivmeolcerin gormedigi bir hizlanma soyluyor demektir.

  GPS - ivmeolcer  : 1 sn ortalama, 2 ve 5 sn'lik degisim. GPS ivmeolcerden ~0.2 sn geride (olculdu).
  kamera - ivmeolcer: 3 sn ortalama, 3 sn'lik degisim. Kamera ~0.1 sn geride (olculdu).
  GPS - kamera     : kamera_gps_karsilastir.py'deki pencereler ve esikler (sabah 4 ucustan).
Esik = 1.5 x normal ucuslardaki en buyuk deger.

Karar (GPS-kamera alarmi verdiginde, saldiri basindan alarmdan 10 sn sonrasina kadar):
  GPS-ivmeolcer tutmuyor, kamera-ivmeolcer tutuyor -> "GPS supheli"
  tersi                                           -> "kamera supheli"
  ikisi de tutuyor ya da ikisi de tutmuyor        -> "belirsiz" (yine de alarm verilir)

Kullanim (ivmeolcer sutunlu kamera kayitlari, 9 Aralik ve sonrasi):
  venv/bin/python analiz/kamera_imu_karsilastir.py veri/ucus_imu_*_kamera.csv
"""
import sys
import numpy as np
import pandas as pd

PAY = 1.5
GI_PENCERE = (20, 50)          # GPS-ivmeolcer: 2 ve 5 sn (10 Hz ornek), 1 sn ortalama
KI_ORT, KI_T = 30, 30          # kamera-ivmeolcer: 3 sn ortalama, 3 sn degisim
GK_ESIK = {20: 0.76, 100: 0.44, 300: 0.29, 600: 0.14}   # GPS-kamera (kamera_gps_karsilastir.py, 9 Aralik sabah)
SENARYO = [('ani 1 m/s', None, 1.0), ('ani 0.5 m/s', None, 0.5), ('rampa 0.2 m/s2 -> 1 m/s', 0.2, 1.0),
           ('rampa 0.05 m/s2 -> 1 m/s', 0.05, 1.0), ('yavas 0.01 m/s2 -> 0.3 m/s', 0.01, 0.3)]


def hazirla(yol):
    d = pd.read_csv(yol)
    psi = np.radians(d.yaw_der)
    ileri, sag = d.comp_y * d.mesafe, -d.comp_x * d.mesafe
    d['kam_k'] = ileri * np.cos(psi) - sag * np.sin(psi)
    d['kam_d'] = ileri * np.sin(psi) + sag * np.cos(psi)
    d['gecerli'] = (d.mesafe >= 2) & (d.kalite > 0)
    return d


def imu_farki(d, vk, vd, kay, ort, T):
    rk = (vk.shift(kay) - d.imu_vk).where(d.gecerli)
    rd = (vd.shift(kay) - d.imu_vd).where(d.gecerli)
    mk, md = rk.rolling(ort, min_periods=ort).mean(), rd.rolling(ort, min_periods=ort).mean()
    return np.hypot(mk - mk.shift(T), md - md.shift(T))


def gi(d, gk, gd):
    return {T: imu_farki(d, gk, gd, -2, 10, T) for T in GI_PENCERE}


def ki(d, ck, cd):
    return imu_farki(d, ck, cd, -1, KI_ORT, KI_T)


def gk_fark(d, ck, cd, gk, gd, n):
    rk = (ck - gk.shift(-1)).where(d.gecerli)
    rd = (cd - gd.shift(-1)).where(d.gecerli)
    return np.hypot(rk.rolling(n, min_periods=n).mean(), rd.rolling(n, min_periods=n).mean())


def rampa(n, t0, hiz, son):
    t = np.arange(n) - t0
    x = np.clip(t * 0.1 * hiz, 0, son) if hiz is not None else np.full(n, son)
    return np.where(t >= 0, x, 0.0)


def main(yollar):
    D = {yol.split('/')[-1].replace('_kamera.csv', ''): hazirla(yol) for yol in yollar}
    print("1) Ivmeolcer kaydi: satir basina ivmeolcer olcumu (50 Hz / 10 Hz = 5 beklenir)")
    for k, d in D.items():
        n = d.imu_n.diff().dropna()
        print(f"   {k}: ortalama {n.mean():.2f}, en az {n.min():.0f}, en cok {n.max():.0f}")

    print("\n2) Normal ucusta en buyuk fark (m/s) ve esik (1.5 x en buyuk)")
    gi_max = {T: {k: gi(d, d.gps_k, d.gps_d)[T].max() for k, d in D.items()} for T in GI_PENCERE}
    ki_max = {k: ki(d, d.kam_k, d.kam_d).max() for k, d in D.items()}
    es_gi = {T: PAY * max(v.values()) for T, v in gi_max.items()}
    es_ki = PAY * max(ki_max.values())
    for T in GI_PENCERE:
        print(f"   GPS-ivmeolcer {T/10:g} sn : " + "  ".join(f"{k} {v:.2f}" for k, v in gi_max[T].items())
              + f"  -> esik {es_gi[T]:.2f}")
    print(f"   kamera-ivmeolcer 3 sn: " + "  ".join(f"{k} {v:.2f}" for k, v in ki_max.items())
          + f"  -> esik {es_ki:.2f}")
    print("   GPS-kamera (sabahki esikler), bu kayitlarda en buyuk:")
    for k, d in D.items():
        print(f"     {k}: " + "  ".join(f"{n/10:g} sn {gk_fark(d, d.kam_k, d.kam_d, d.gps_k, d.gps_d, n).max():.2f}"
                                          f"/{e:.2f}" for n, e in GK_ESIK.items()))

    print("\n3) Saldiri denemesi: kayda GPS'e ya da kameraya sahte hiz eklendi (senaryo basina 60 deneme)")
    print("   saldirilan | senaryo                     | yakalanan | ortanca sn | GPS supheli | kamera supheli | belirsiz")
    rng = np.random.default_rng(11)
    for hedef in ('GPS', 'kamera'):
        for ad, hiz, son in SENARYO:
            kararlar, sureler = [], []
            for d in D.values():
                aday = np.where(d.gecerli & (d.zaman_sn > 40) & (d.zaman_sn < d.zaman_sn.max() - 110))[0]
                for _ in range(20):
                    t0 = int(rng.choice(aday))
                    yon = rng.uniform(0, 2 * np.pi)
                    s = rampa(len(d), t0, hiz, son)
                    ck, cd, gk, gd = d.kam_k, d.kam_d, d.gps_k, d.gps_d
                    if hedef == 'GPS':
                        gk, gd = gk + s * np.cos(yon), gd + s * np.sin(yon)
                    else:
                        ck, cd = ck + s * np.cos(yon), cd + s * np.sin(yon)
                    alarm = np.zeros(len(d), bool)
                    for n, e in GK_ESIK.items():
                        alarm |= (gk_fark(d, ck, cd, gk, gd, n).values > e)
                    ust = np.where(alarm[t0:])[0]
                    if len(ust) == 0:
                        kararlar.append('yakalanmadi')
                        continue
                    bit = min(len(d), t0 + ust[0] + 100)
                    g = any((v.values[t0:bit] > es_gi[T]).any() for T, v in gi(d, gk, gd).items())
                    c = (ki(d, ck, cd).values[t0:bit] > es_ki).any()
                    kararlar.append('GPS supheli' if g and not c else 'kamera supheli' if c and not g else 'belirsiz')
                    sureler.append(ust[0] / 10)
            k = pd.Series(kararlar)
            print(f"   {hedef:<10} | {ad:<27} | {(k != 'yakalanmadi').sum():3d}/{len(k):<5} | "
                  f"{np.median(sureler):10.1f} | {(k == 'GPS supheli').sum():11d} | {(k == 'kamera supheli').sum():14d} | "
                  f"{(k == 'belirsiz').sum():8d}")


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    main(sys.argv[1:])
