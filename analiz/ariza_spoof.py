# ===========================================================================
# BU DOSYA NE YAPAR?
# Motor arızası sırasında GPS spoofing testleri YANLIŞLIKLA alarm veriyor mu? Bunu ölçer.
# exporter/spoof_testi.py --ariza ile kaydedilen uçuşu (GPS'e hiçbir şey yapılmadı, sadece motor arızaları
# verildi) canlı sistemdeki kodun aynısıyla yeniden oynatır ve hız testinin İKİ kuralını karşılaştırır:
#   eski kural: hız NIS > 13,82, art arda 2 ölçüm   (Aralık 2026'ya kadar canlı sistemde)
#   yeni kural: hız NIS > 27,63, tek ölçüm          (şu an canlı sistemde)
# Her motor arızası için: arıza süresince ve bittikten sonraki 5 sn içinde herhangi bir spoofing testi alarm
# verdi mi, hangisi verdi, hız NIS en çok kaç oldu. Hatasız GPS ile ve gerçekçi GPS hatası eklenerek.
#
# Çıktı: ilk klasörün içinde sonuc_ariza/
#   ariza_tablosu.csv / .md   her arıza için iki kuralın sonucu
#   ozet.txt                  kısa özet
# ===========================================================================
"""Motor arizasinda spoofing yanlis alarmi: eski ve yeni hiz kurali.

Kullanim (proje kokunden):
    venv/bin/python analiz/ariza_spoof.py veri/spoof_testi_ariza_<tarih> [--tohum 5] [--tau 100] [--islem N]
"""
import argparse
import os
import sys
from multiprocessing import Pool

import numpy as np
import pandas as pd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import spoof_roc as R  # noqa: E402

ST = R.ST
SONRA_SN = 5.0            # arizanin bitisinden sonra da bu kadar bakilir (motor duzelince de sarsinti olur)
KURALLAR = (('eski', 'eski'), ('yeni', 'tek'))


def kosu(arg):
    klasor, tau, tohum = arg
    msj = R.ham_oku(os.path.join(klasor, 'ham.csv.gz'))
    hata = None if tau is None else R.hata_uret(msj, tau, tohum, 1.5)
    d = R.oynat(msj, hata)
    sonuc = {}
    for ad, secim in KURALLAR:
        R.hiz_kurali(secim)
        kr = R.kararlar(d, 1.0)
        sonuc[ad] = {k: np.asarray(v) for k, v in kr.items()}
    R.hiz_kurali(None)
    return klasor, tau, tohum, d[['w', 'nis_v']], sonuc


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('klasor', nargs='+')
    ap.add_argument('--tohum', type=int, default=5, help='gercekci GPS hatasi icin kac farkli rastgele hata')
    ap.add_argument('--tau', default='100', help='GPS hatasinin zaman sabiti(leri), virgulle')
    ap.add_argument('--islem', type=int, default=os.cpu_count() or 1)
    a = ap.parse_args()
    taus = [float(x) for x in a.tau.split(',') if x]

    etler = {}
    isler = []
    for kl in a.klasor:
        e = pd.read_csv(os.path.join(kl, 'etiketler.csv'))
        e = e[e.sonuc == 'tamam']
        etler[kl] = e
        n = e.tip.str.startswith('motor').sum()
        print(f'  {kl}: {n} motor arizasi, {(e.tip == "normal").sum()} normal ucus parcasi')
        isler += [(kl, None, 0)] + [(kl, tau, 1000 * int(tau) + s) for tau in taus for s in range(a.tohum)]
    print(f'  {len(isler)} oynatma ({a.islem} paralel)...')
    with Pool(a.islem) as havuz:
        kosular = list(havuz.imap_unordered(kosu, isler))

    satirlar = []
    for kl, e in etler.items():
        for r in e[e.tip.str.startswith('motor') | (e.tip == 'normal')].itertuples():
            bas, bit = r.bas_w, r.bit_w + (SONRA_SN if r.tip != 'normal' else 0.0)
            satir = {'desen': r.desen, 'ariza': r.tip, 'guc_%': round(r.deger * 100) if r.tip != 'normal' else None,
                     'sure_sn': round(r.bit_w - r.bas_w, 1)}
            for ad, _ in KURALLAR:
                for tur in ('hatasiz', 'gercekci'):
                    ks = [k for k in kosular if k[0] == kl and ((k[1] is None) == (tur == 'hatasiz'))]
                    alarmli, testler = 0, set()
                    for _, _, _, d, s in ks:
                        m = (d.w.values >= bas) & (d.w.values <= bit)
                        vurdu = [t for t in ('anlik', 'hiz', 'yavas', 'irtifa') if s[ad][t][m].any()]
                        alarmli += bool(vurdu)
                        testler.update(vurdu)
                    satir[f'{ad}_{tur}_alarm_%'] = round(100 * alarmli / max(len(ks), 1), 1)
                    satir[f'{ad}_{tur}_test'] = ','.join(sorted(testler))
            d0 = next(k[3] for k in kosular if k[0] == kl and k[1] is None)
            m0 = (d0.w.values >= bas) & (d0.w.values <= bit)
            satir['en_yuksek_hiz_NIS_hatasiz'] = round(float(d0.nis_v.values[m0].max()), 1) if m0.any() else None
            satirlar.append(satir)
    t = pd.DataFrame(satirlar)

    cikti = os.path.join(a.klasor[0], 'sonuc_ariza')
    os.makedirs(cikti, exist_ok=True)
    t.to_csv(os.path.join(cikti, 'ariza_tablosu.csv'), index=False)
    TEST_ADI = {'anlik': 'konum', 'hiz': 'hiz', 'yavas': 'sapma', 'irtifa': 'yukseklik'}

    def adla(x):
        return ', '.join(TEST_ADI[p] for p in x.split(',')) if isinstance(x, str) and x else '-'

    basliklar = ['Desen', 'Arıza', 'Güç', 'Eski kural: alarm (hatasız)', 'Eski kural: alarm (gerçekçi)',
                 'Yeni kural: alarm (hatasız)', 'Yeni kural: alarm (gerçekçi)', 'Alarm veren test (yeni, gerçekçi)',
                 'En yüksek hız NIS (hatasız)']
    md = ['| ' + ' | '.join(basliklar) + ' |', '|' + '---|' * len(basliklar)]
    for r in t.to_dict('records'):
        md.append('| ' + ' | '.join([
            r['desen'], r['ariza'], '-' if r['guc_%'] is None or pd.isna(r['guc_%']) else f"%{int(r['guc_%'])}",
            f"%{r['eski_hatasiz_alarm_%']:g}", f"%{r['eski_gercekci_alarm_%']:g}",
            f"%{r['yeni_hatasiz_alarm_%']:g}", f"%{r['yeni_gercekci_alarm_%']:g}",
            adla(r['yeni_gercekci_test']),
            '-' if r['en_yuksek_hiz_NIS_hatasiz'] is None else f"{r['en_yuksek_hiz_NIS_hatasiz']:g}".replace('.', ',')]) + ' |')
    with open(os.path.join(cikti, 'ariza_tablosu.md'), 'w') as f:
        f.write('\n'.join(md) + '\n')

    ariza = t[t.ariza.str.startswith('motor')]
    ozet = [
        f'Motor arizasi sayisi: {len(ariza)} (her biri: arizanin suresi + bittikten sonraki {SONRA_SN:g} sn)',
        f'Oynatma: 1 hatasiz + {len(taus)} zaman sabiti x {a.tohum} gercekci GPS hatasi',
        f"Hiz NIS sinirlari: eski {R.HIZ_KURALLARI['eski'][0]:g} (art arda 2), yeni {R.HIZ_KURALLARI['tek'][0]:g} (tek olcum)",
        '',
        'ARIZADA EN AZ BIR KEZ SPOOFING ALARMI OLAN ARIZA SAYISI:']
    for ad, _ in KURALLAR:
        for tur in ('hatasiz', 'gercekci'):
            n = int((ariza[f'{ad}_{tur}_alarm_%'] > 0).sum())
            ozet.append(f'  {ad} kural, {tur:8s}: {n}/{len(ariza)}')
    ozet.append('')
    ozet.append(f"Ariza sirasinda en yuksek hiz NIS (hatasiz): {ariza['en_yuksek_hiz_NIS_hatasiz'].max():g}")
    with open(os.path.join(cikti, 'ozet.txt'), 'w') as f:
        f.write('\n'.join(ozet) + '\n')
    print()
    print('\n'.join(ozet))
    print()
    print('\n'.join(md))
    print(f'\nCikti: {cikti}')


if __name__ == '__main__':
    main()
