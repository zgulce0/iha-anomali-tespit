# ===========================================================================
# BU DOSYA NE YAPAR?
# Toplu testin (exporter/toplu_test.py) sonuçlarını docs/toplu_test_kurallari.md'deki kurallarla hesaplar.
# Kurallar uçuşlardan ÖNCE yazıldı; bu betik onları birebir uygular, eşik ya da pencere seçmez.
# Girdi : veri klasöründeki ucus_toplu_*_alarmlar.csv (ve kontrol için _olaylar.csv) dosyalarının HEPSİ.
# Çıktı : cikti klasörüne CSV tablolar + ekrana özet.
#   denemeler.csv       her uçuş x saldırı x beklenen dedektör: yakaladı / YOK / belirsiz, süre, kaynak
#   saldiri_ozet.csv    saldırı türü başına: deneme, yakalanan, belirsiz, süre ortanca / en büyük
#   dedektor_ozet.csv   dedektör başına: recall, olay, doğru, yanlış, precision, F1, saatte yanlış alarm
#   yanlis_alarmlar.csv yanlış sayılan her alarm olayı ve o sırada açık olan saldırı (varsa)
#   kaynak.csv          GPS-kamera ve üçgen: ilk karar doğru mu, alarm boyunca doğru sensör görüldü mü
#   sari.csv            üçgenin sarı uyarıları (recall/precision'a girmez, ayrıca sayılır)
# Kullanım: venv/bin/python analiz/toplu_test_analiz.py [veri_klasoru=veri] [cikti_klasoru=docs/toplu_test_sonuc]
# ===========================================================================
import glob
import os
import re
import sys

import numpy as np
import pandas as pd

ADIM = 0.5                       # alarm kaydı saniyede 2 satır
YAKALAMA_EK_SN = 10              # kural 2: [başlangıç, bitiş + 10 sn]
DOGRU_EK_SN = 60                 # kural 6 ve 8: [başlangıç, bitiş + 60 sn]
DEDEKTORLER = ['model', 'kalman', 'kamera', 'ucgen', 'jamming']
AKTIF = {'model': 'model_aktif', 'kalman': 'kalman_aktif', 'kamera': 'kamera_aktif', 'ucgen': 'ucgen_aktif'}
KAYNAK_SUTUN = {'kamera': {'gps': 'kamera_gps', 'kamera': 'kamera_kamera', 'belirsiz': 'kamera_belirsiz'},
                'ucgen': {'gps': 'ucgen_gps', 'baro': 'ucgen_baro', 'mesafe': 'ucgen_mesafe',
                          'belli_degil': 'ucgen_belli_degil'}}
# Kurallar dosyasındaki "beklenen" tablosu: saldırı -> [(parça, beklenen dedektörler)], doğru kaynak
BEKLENEN = {
    'gps_sicrama_10m':        ([('', ['kalman', 'kamera'])], 'gps'),
    'gps_kayma_0.5ms':        ([('', ['kalman', 'kamera'])], 'gps'),
    'gps_tutarli_1ms':        ([('', ['kalman', 'kamera'])], 'gps'),
    'yuk_sicrama_10m':        ([('', ['kalman', 'ucgen'])], 'gps'),
    'yuk_kayma_0.5ms':        ([('', ['kalman', 'ucgen'])], 'gps'),
    'mesafe_2kat':            ([('', ['ucgen'])], 'mesafe'),
    'motor3_0.85':            ([('', ['model'])], None),
    'kayma_ustune_sicrama':   ([('', ['kalman', 'kamera'])], 'gps'),
    'yatay_ve_yukseklik_10m': ([('', ['kalman', 'kamera', 'ucgen'])], 'gps'),
    # kural 2: motor + GPS karışıkta iki parça ayrı değerlendirilir
    'motor3_ve_gps_sicrama':  ([('ariza', ['model']), ('gps', ['kalman', 'kamera'])], 'gps'),
    # 21 Aralık eki (kurallar dosyası, "Barometre arızası kümesi"): sadece üçgen beklenir, doğru kaynak barometre
    'baro_sicrama_10m':       ([('', ['ucgen'])], 'baro'),
    'baro_kayma_0.5ms':       ([('', ['ucgen'])], 'baro'),
}


def beklenenler(saldiri):        # saldırının bütün parçalarında beklenen dedektörler (precision için)
    return {d for _, ds in BEKLENEN[saldiri][0] for d in ds}


def alarm(a, d):
    if d == 'ucgen':
        return (a['ucgen_seviye'] == 3).to_numpy()
    return (a[d + '_alarm'] == 1).to_numpy()


def olaylar(t, s):               # kural 5: 0->1 ile 1->0 arası; [(başlangıç, bitiş)]
    ev, bas = [], (t[0] if s[0] else None)
    for i in range(1, len(s)):
        if s[i] and not s[i - 1]:
            bas = t[i]
        if not s[i] and s[i - 1]:
            ev.append((bas, t[i]))
    if s[-1]:
        ev.append((bas, t[-1] + ADIM))
    return ev


def pencereler(a):               # kural 1: etiket sütununun saldırı adını gösterdiği aralık
    b = (a['etiket'] != a['etiket'].shift()).cumsum()
    out = []
    for _, g in a.groupby(b, sort=False):
        e = g['etiket'].iloc[0]
        if isinstance(e, str) and ':' in e:
            out.append((e.split(':', 1)[1], g['zaman_sn'].iloc[0], g['zaman_sn'].iloc[-1] + ADIM))
    return out


def ucus_oku(yol):
    ad = os.path.basename(yol)[len('ucus_toplu_'):-len('_alarmlar.csv')]
    m = re.match(r'(.+?)(_ruzgar)?_(\d{8}_\d{6})$', ad)
    return dict(ucus=ad, kume=m.group(1), ruzgar=bool(m.group(2)), a=pd.read_csv(yol))


def olaylar_kontrol(yol, P):     # pencereler olaylar dosyasındaki SALDIRI BASLIYOR/BITTI ile uyuşuyor mu
    yol = yol.replace('_alarmlar.csv', '_olaylar.csv')
    if not os.path.exists(yol):
        return 'olaylar dosyası yok'
    o = pd.read_csv(yol)
    bas = o[o['olay'].str.startswith('SALDIRI BASLIYOR')]['zaman_sn'].to_numpy()
    bit = o[o['olay'].str.startswith('SALDIRI BITTI')]['zaman_sn'].to_numpy()
    if len(bas) != len(P) or len(bit) != len(P):
        return f'sayı uyuşmuyor ({len(bas)} başlangıç, {len(bit)} bitiş, {len(P)} pencere)'
    if not P:
        return 'saldırısız uçuş, uyuşuyor'
    fark = max(np.abs(bas - [p[1] for p in P]).max(), np.abs(bit - [p[2] for p in P]).max())
    return f'en büyük fark {fark:.1f} sn'


def analiz(veri, cikti):
    dosyalar = sorted(glob.glob(os.path.join(veri, 'ucus_toplu_*_alarmlar.csv')))
    if not dosyalar:
        sys.exit(f'{veri} içinde ucus_toplu_*_alarmlar.csv yok')
    os.makedirs(cikti, exist_ok=True)
    den, yanlis, kay, sari, olay_say, aktif_sure = [], [], [], [], [], {d: 0.0 for d in DEDEKTORLER}
    for yol in dosyalar:
        u = ucus_oku(yol)
        a, t = u['a'], u['a']['zaman_sn'].to_numpy()
        P = pencereler(a)
        print(f"{u['ucus']:34s} {len(P)} saldırı; olaylar kontrolü: {olaylar_kontrol(yol, P)}")
        disarida = np.ones(len(a), bool)        # kural 8: hiçbir [başlangıç, bitiş+60] içinde değil
        for _, t0, t1 in P:
            disarida &= ~((t >= t0) & (t <= t1 + DOGRU_EK_SN))
        for d in DEDEKTORLER:
            calisiyor = (a[AKTIF[d]] == 1).to_numpy() if d in AKTIF else \
                np.column_stack([(a[c] == 1).to_numpy() for c in AKTIF.values()]).any(axis=1)
            aktif_sure[d] += (calisiyor & disarida).sum() * ADIM
            s = alarm(a, d)
            for b, e in olaylar(t, s):
                acik = [ad for ad, t0, t1 in P if t0 <= b <= t1 + DOGRU_EK_SN]
                dogru = any(d in beklenenler(ad) for ad in acik)
                olay_say.append(dict(ucus=u['ucus'], dedektor=d, baslangic=b, bitis=e, dogru=dogru))
                if not dogru:
                    yanlis.append(dict(ucus=u['ucus'], dedektor=d, baslangic=b, bitis=e,
                                       sure_sn=e - b, o_sirada_saldiri=','.join(acik) or 'yok'))
            # kural 9 ve 2: her saldırı ve parça için
            for ad, t0, t1 in P:
                parcalar, dogru_kaynak = BEKLENEN[ad]
                for parca, ds in parcalar:
                    if d not in ds:
                        continue
                    once = s[t < t0]
                    if len(once) and once[-1]:
                        durum, sure = 'belirsiz', np.nan
                    else:
                        gec = [b for b, _ in olaylar(t, s) if t0 <= b <= t1 + YAKALAMA_EK_SN]
                        durum, sure = ('yakaladi', gec[0] - t0) if gec else ('YOK', np.nan)
                    satir = dict(ucus=u['ucus'], kume=u['kume'], ruzgar=u['ruzgar'], saldiri=ad, parca=parca,
                                 dedektor=d, durum=durum, sure_sn=sure, baslangic=t0, bitis=t1)
                    if d in KAYNAK_SUTUN and durum == 'yakaladi' and dogru_kaynak:
                        b = t0 + sure
                        e = next(e for bb, e in olaylar(t, s) if bb == b)
                        w = a[(t >= b) & (t < e)]
                        ilk = [k for k, c in KAYNAK_SUTUN[d].items() if w[c].iloc[0] == 1]
                        gorulen = [k for k, c in KAYNAK_SUTUN[d].items() if (w[c] == 1).any()]
                        satir.update(ilk_karar='+'.join(ilk) or 'yok', gorulen='+'.join(gorulen) or 'yok',
                                     ilk_dogru=ilk == [dogru_kaynak], bir_kez_dogru=dogru_kaynak in gorulen)
                        kay.append(satir)
                    den.append(satir)
        # sarı uyarılar (üçgen seviye 2), kırmızıya geçmeden biten bölümler
        s2 = (a['ucgen_seviye'] >= 2).to_numpy()
        for b, e in olaylar(t, s2):
            kirmizi = bool((a['ucgen_seviye'][(t >= b) & (t < e)] == 3).any())
            acik = [ad for ad, t0, t1 in P if t0 <= b <= t1 + DOGRU_EK_SN]
            sari.append(dict(ucus=u['ucus'], baslangic=b, bitis=e, kirmiziya_gecti=kirmizi,
                             o_sirada_saldiri=','.join(acik) or 'yok'))

    den, olay_df = pd.DataFrame(den), pd.DataFrame(olay_say)
    yanlis, kay, sari = pd.DataFrame(yanlis), pd.DataFrame(kay), pd.DataFrame(sari)

    # sistem düzeyi: parça başına, beklenen dedektörlerden biri yakaladıysa yakalandı
    sis = []
    for (ucus, saldiri, parca, t0), g in den.groupby(['ucus', 'saldiri', 'parca', 'baslangic'], sort=False):
        if (g['durum'] == 'belirsiz').any():
            durum = 'belirsiz'
        elif (g['durum'] == 'yakaladi').any():
            durum = 'yakaladi'
        else:
            durum = 'YOK'
        sis.append(dict(ucus=ucus, ruzgar=g['ruzgar'].iloc[0], saldiri=saldiri, parca=parca, durum=durum,
                        sure_sn=g['sure_sn'].min(), ilk_yakalayan=g.loc[g['sure_sn'].idxmin(), 'dedektor']
                        if g['sure_sn'].notna().any() else ''))
    sis = pd.DataFrame(sis)
    sis['saldiri_parca'] = sis['saldiri'] + np.where(sis['parca'] != '', ' (' + sis['parca'] + ')', '')
    oz = sis.groupby('saldiri_parca', sort=False).agg(
        deneme=('durum', 'size'), yakalanan=('durum', lambda x: (x == 'yakaladi').sum()),
        belirsiz=('durum', lambda x: (x == 'belirsiz').sum()),
        sure_ortanca_sn=('sure_sn', 'median'), sure_en_buyuk_sn=('sure_sn', 'max')).reset_index()
    for d in ['model', 'kalman', 'kamera', 'ucgen']:
        x = den[den['dedektor'] == d].copy()
        if x.empty:                       # bu uçuşlarda bu dedektörün beklendiği saldırı yok
            oz[d] = '-'
            continue
        x['saldiri_parca'] = x['saldiri'] + np.where(x['parca'] != '', ' (' + x['parca'] + ')', '')
        c = x.groupby('saldiri_parca').apply(
            lambda g: f"{(g['durum'] == 'yakaladi').sum()}/{len(g)} ({g['sure_sn'].median():.1f} sn)"
            if (g['durum'] == 'yakaladi').any() else f"0/{len(g)}")
        oz[d] = oz['saldiri_parca'].map(c).fillna('-')

    ded = []
    for d in DEDEKTORLER:
        x = den[den['dedektor'] == d]
        n, yak = len(x), int((x['durum'] == 'yakaladi').sum())
        o = olay_df[olay_df['dedektor'] == d]
        no = len(o)
        nd = int(o['dogru'].sum()) if no else 0
        R = yak / n if n else np.nan
        Pp = nd / no if no else np.nan
        F = 2 * Pp * R / (Pp + R) if n and no and (Pp + R) > 0 else np.nan
        saat = aktif_sure[d] / 3600
        ded.append(dict(dedektor=d, beklendigi_saldiri=n, yakaladi=yak,
                        belirsiz=int((x['durum'] == 'belirsiz').sum()), recall=R, alarm_olayi=no,
                        dogru_olay=nd, yanlis_olay=no - nd, precision=Pp, F1=F,
                        saldiri_disi_aktif_saat=saat, saatte_yanlis=(no - nd) / saat if saat else np.nan))
    n_sis, y_sis = len(sis), int((sis['durum'] == 'yakaladi').sum())
    ded.append(dict(dedektor='SISTEM', beklendigi_saldiri=n_sis, yakaladi=y_sis,
                    belirsiz=int((sis['durum'] == 'belirsiz').sum()), recall=y_sis / n_sis,
                    alarm_olayi=len(olay_df), dogru_olay=int(olay_df['dogru'].sum()),
                    yanlis_olay=int((~olay_df['dogru']).sum()),
                    precision=olay_df['dogru'].mean(),
                    F1=2 * olay_df['dogru'].mean() * (y_sis / n_sis) / (olay_df['dogru'].mean() + y_sis / n_sis),
                    saldiri_disi_aktif_saat=aktif_sure['jamming'] / 3600,
                    saatte_yanlis=int((~olay_df['dogru']).sum()) / (aktif_sure['jamming'] / 3600)))
    ded = pd.DataFrame(ded)

    den.to_csv(os.path.join(cikti, 'denemeler.csv'), index=False)
    sis.to_csv(os.path.join(cikti, 'sistem_denemeler.csv'), index=False)
    oz.to_csv(os.path.join(cikti, 'saldiri_ozet.csv'), index=False)
    ded.to_csv(os.path.join(cikti, 'dedektor_ozet.csv'), index=False)
    yanlis.to_csv(os.path.join(cikti, 'yanlis_alarmlar.csv'), index=False)
    kay.to_csv(os.path.join(cikti, 'kaynak.csv'), index=False)
    sari.to_csv(os.path.join(cikti, 'sari.csv'), index=False)
    pd.set_option('display.width', 250)
    pd.set_option('display.max_columns', 20)
    print(f'\n{len(dosyalar)} uçuş\n\nSALDIRI TÜRÜ BAŞINA (sistem)\n', oz.round(1).to_string(index=False))
    print('\nDEDEKTÖR BAŞINA\n', ded.round(3).to_string(index=False))
    print('\nYANLIŞ ALARMLAR\n', yanlis.round(1).to_string(index=False) if len(yanlis) else 'yok')
    if len(kay):
        print('\nKAYNAK DOĞRULUĞU\n', kay.groupby(['dedektor', 'saldiri'])[['ilk_dogru', 'bir_kez_dogru']]
              .agg(lambda x: f'{int(x.sum())}/{len(x)}').to_string())
    print('\nSARI UYARILAR: toplam', len(sari), '| kırmızıya geçmeyen', int((~sari['kirmiziya_gecti']).sum())
          if len(sari) else 0)
    return den, sis, oz, ded, yanlis, kay, sari


if __name__ == '__main__':
    analiz(sys.argv[1] if len(sys.argv) > 1 else 'veri', sys.argv[2] if len(sys.argv) > 2 else 'docs/toplu_test_sonuc')
