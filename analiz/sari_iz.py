# ===========================================================================
# BU DOSYA NE YAPAR?
# Sarı uyarının ("GPS sıçraması geri alınmadı") notunun uçuş boyunca nasıl değiştiğini listeler.
# Kayıtlı uçuşu GPS hatası eklemeden canlı sistemdeki kodun aynısıyla yeniden oynatır. Not her
# değiştiğinde (başladı, sıçrama eklendi, silindi) bir satır yazar: uçuşun o anı, o sırada ya da
# hemen önce hangi saldırı vardı, eklenen sıçramanın büyüklüğü, notun yeni büyüklüğü.
#
# Çıktı: ekrana tablo; ayrıca <klasör>/sonuc_sari/sari_iz.csv
# ===========================================================================
"""Sari uyari notunun izi.

Kullanim (proje kokunden):
    venv/bin/python analiz/sari_iz.py veri/spoof_testi_20261129_195216
"""
import os
import sys

import numpy as np
import pandas as pd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import spoof_roc as R  # noqa: E402
import spoof_tespit as ST  # noqa: E402  (spoof_roc exporter klasorunu yola ekler)


def saldiri_adi(et, w):
    """w anindaki saldiri, yoksa en son biten saldiri ve bitisinden bu yana gecen sure."""
    s = et[~et.tip.isin(['normal', 'toparlanma'])]
    ic = s[(s.bas_w <= w) & (w <= s.bit_w)]
    if len(ic):
        r = ic.iloc[0]
        return f'{r.tip} {r.deger:g} SURERKEN'
    once = s[s.bit_w < w]
    if len(once):
        r = once.iloc[-1]
        return f'{r.tip} {r.deger:g} bittikten {w - r.bit_w:.1f} sn sonra'
    return 'ilk saldiridan once'


def main(klasor):
    et = pd.read_csv(os.path.join(klasor, 'etiketler.csv'))
    asil = ST.SpoofDedektor.adim
    olay = []

    def izli_adim(self, t, *a, **kw):
        once_aktif, once_m = self.not_aktif or self.vnot_aktif, self.kayik_m()
        sonuc = asil(self, t, *a, **kw)
        sonra_aktif, sonra_m = self.not_aktif or self.vnot_aktif, self.kayik_m()
        if once_aktif and sonra_aktif and self.hiz_notu() > 0 and abs(sonra_m - once_m) < 0.5:
            return sonuc                             # hiz notu birikimi: her adimi yazma
        if (once_aktif, round(once_m, 2)) != (sonra_aktif, round(sonra_m, 2)):
            if not once_aktif and sonra_aktif:
                ne = 'not BASLADI'
            elif once_aktif and not sonra_aktif:
                ne = 'not SILINDI (GPS dondu)' if sonuc.get('donus') else 'not SILINDI (izleme kesildi)'
            else:
                ne = 'sicrama EKLENDI'
            olay.append(dict(t=t, ne=ne, once_m=once_m, sonra_m=sonra_m))
        return sonuc

    ST.SpoofDedektor.adim = izli_adim
    try:
        d = R.oynat(R.ham_oku(os.path.join(klasor, 'ham.csv.gz')), None)
    finally:
        ST.SpoofDedektor.adim = asil
    t_w = dict(zip(d.t.values, d.w.values))
    satirlar = []
    for o in olay:
        w = float(t_w.get(o['t'], np.nan))
        satirlar.append(dict(w_sn=round(w, 1), olay=o['ne'], onceki_not_m=round(o['once_m'], 1),
                             yeni_not_m=round(o['sonra_m'], 1),
                             sari=('ACIK' if o['sonra_m'] > ST.SAPMA_SINIRI else '-'),
                             saldiri=saldiri_adi(et, w)))
    tablo = pd.DataFrame(satirlar)
    cikti = os.path.join(klasor, 'sonuc_sari')
    os.makedirs(cikti, exist_ok=True)
    tablo.to_csv(os.path.join(cikti, 'sari_iz.csv'), index=False)
    print(f'{klasor}: notun {len(tablo)} degisikligi (sari uyari siniri {ST.SAPMA_SINIRI:.1f} m)')
    with pd.option_context('display.max_rows', None, 'display.width', 200, 'display.max_colwidth', 60):
        print(tablo.to_string(index=False))
    print(f"Yazildi: {os.path.join(cikti, 'sari_iz.csv')}")


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])
