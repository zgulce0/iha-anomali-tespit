#!/usr/bin/env python3
"""
Operasyon haritası (/ops) için kalkış noktasının çevresindeki binaları ve yolları OpenStreetMap'ten
BİR KEZ indirir ve harita_veri/cevre.json olarak kaydeder. Sonra harita internetsiz çalışır.

  python3 scripts/bina_indir.py                 # ev konumu scripts/ev_konumu.txt'den, 700 m yarıçap
  python3 scripts/bina_indir.py --yaricap 1000
  python3 scripts/bina_indir.py --dosya ham.json   # daha önce indirilmiş Overpass cevabını dönüştür

Kaynak: Overpass API (OpenStreetMap verisi, © OpenStreetMap katkıcıları, ODbL lisansı).
Yükseklik: binada "height" etiketi varsa o; yoksa "building:levels" x 3,2 m; ikisi de yoksa bina
türüne göre sabit bir değer (ev 6,5 m, garaj/kulübe 3 m, diğer 9 m). Bu son grup TAHMİNDİR;
dosyada "tahmini": true olarak işaretlenir ve özet satırında sayısı yazılır.
Binaların içindeki avlular (çok parçalı binaların iç halkaları) çizilmez.

Sadece standart kütüphane. Koordinatlar ev noktasına göre metre: x doğu, y kuzey
(harita.py'deki mesafe_m ile aynı yaklaşık hesap).
"""
import argparse
import json
import math
import os
import sys
import time
import urllib.parse
import urllib.request

PROJE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EV_DOSYASI = os.path.join(PROJE, 'scripts', 'ev_konumu.txt')
CIKTI = os.path.join(PROJE, 'harita_veri', 'cevre.json')
CMAC = (-35.363262, 149.165237)          # ArduPilot'un varsayılan sahası (ev_konumu.txt yoksa)
# Herkese açık Overpass sunucuları (OSM wiki listesi). Biri yoğunsa (502/504/429) sıradakine geçilir.
SUNUCULAR = ('https://overpass-api.de/api/interpreter',
             'https://overpass.private.coffee/api/interpreter',          # eski adı overpass.kumi.systems
             'https://maps.mail.ru/osm/tools/overpass/api/interpreter')
M_DERECE = 111320.0
KAT_M = 3.2
VARSAYILAN_H = {'house': 6.5, 'detached': 6.5, 'semidetached_house': 6.5, 'bungalow': 4.0,
                'garage': 3.0, 'garages': 3.0, 'shed': 3.0, 'roof': 4.0, 'carport': 3.0, 'kiosk': 3.0}
DIGER_H = 9.0
YOL_GENISLIK = {'motorway': 16, 'trunk': 14, 'primary': 13, 'secondary': 11, 'tertiary': 9,
                'residential': 7, 'unclassified': 7, 'living_street': 6, 'service': 5,
                'pedestrian': 4, 'footway': 2.2, 'path': 2.0, 'cycleway': 2.2, 'steps': 2.0, 'track': 3.5}


def ev_konumu():
    try:
        with open(EV_DOSYASI, encoding='utf-8') as f:
            for satir in f:
                satir = satir.strip()
                if satir and not satir.startswith('#'):
                    a, b = satir.replace(' ', '').split(',')[:2]
                    return float(a), float(b)
    except (OSError, ValueError):
        pass
    return CMAC


def indir(lat, lon, r):
    sorgu = f"""[out:json][timeout:90];
(
  way["building"](around:{r},{lat},{lon});
  relation["building"](around:{r},{lat},{lon});
  way["highway"](around:{r},{lat},{lon});
);
out geom;"""
    govde = urllib.parse.urlencode({'data': sorgu}).encode()
    son_hata = None
    for url in SUNUCULAR:
        for deneme in range(2):
            try:
                print(f"İndiriliyor: {url} (yarıçap {r} m)...", flush=True)
                istek = urllib.request.Request(url, data=govde, headers={'User-Agent': 'iha-anomali-tespit/1.0 (bitirme projesi)'})
                with urllib.request.urlopen(istek, timeout=150) as c:
                    ham = c.read().decode('utf-8', errors='replace')
                try:
                    veri = json.loads(ham)
                except ValueError:
                    # JSON yerine başka bir şey geldi (ör. yoğunluk sayfası): ne geldiğini göster
                    raise RuntimeError('veri yerine şu geldi: ' + ' '.join(ham.split())[:160])
                if 'elements' not in veri:
                    raise RuntimeError('cevapta veri yok: ' + str(veri.get('remark', ''))[:160])
                return veri
            except Exception as e:          # ağ hatası, 502/504/429 (yoğun) vb.: bekle, sonra diğer sunucu
                son_hata = e
                print(f"  olmadı: {e}", flush=True)
                time.sleep(10)
    sys.exit(f"İndirilemedi ({son_hata}).\nSunucular yoğun olabilir; birkaç dakika sonra tekrar dene.")


def sayi(v):
    if v is None:
        return None
    try:
        return float(str(v).lower().replace('m', '').replace(',', '.').strip())
    except ValueError:
        return None


def yukseklik(et):
    h = sayi(et.get('height'))
    if h and 1.5 <= h <= 400:
        return round(h, 1), False
    k = sayi(et.get('building:levels'))
    if k and 0 < k <= 120:
        return round(k * KAT_M, 1), False
    return VARSAYILAN_H.get(et.get('building'), DIGER_H), True


def donustur(ham, lat0, lon0, r):
    cosl = math.cos(math.radians(lat0))
    xy = lambda p: [round((p['lon'] - lon0) * M_DERECE * cosl, 1), round((p['lat'] - lat0) * M_DERECE, 1)]
    binalar, yollar = [], []
    atlanan = 0
    for el in ham.get('elements', []):
        et = el.get('tags', {})
        halkalar = []
        if el['type'] == 'way' and 'geometry' in el:
            if 'building' in et:
                halkalar = [el['geometry']]
            elif 'highway' in et:
                g = YOL_GENISLIK.get(et['highway'])
                if g and len(el['geometry']) >= 2:
                    yollar.append({'p': [xy(p) for p in el['geometry']], 'g': g})
                continue
        elif el['type'] == 'relation' and 'building' in et:
            # çok parçalı bina: sadece kendi başına kapalı dış halkalar (parçalı dış halkalar birleştirilmez)
            for uye in el.get('members', []):
                if uye.get('role') == 'outer' and uye.get('geometry'):
                    gm = uye['geometry']
                    if gm[0]['lat'] == gm[-1]['lat'] and gm[0]['lon'] == gm[-1]['lon']:
                        halkalar.append(gm)
                    else:
                        atlanan += 1
        for gm in halkalar:
            p = [xy(q) for q in gm]
            if len(p) > 1 and p[0] == p[-1]:
                p = p[:-1]
            if len(p) < 3:
                atlanan += 1
                continue
            alan = sum(p[i][0] * p[(i + 1) % len(p)][1] - p[(i + 1) % len(p)][0] * p[i][1] for i in range(len(p))) / 2
            if abs(alan) < 4:          # 4 m²'den küçük: gürültü
                continue
            if alan < 0:               # saat yönünün tersine çevir (duvarlar dışa baksın)
                p.reverse()
            h, tahmini = yukseklik(et)
            binalar.append({'p': p, 'h': h, 'tahmini': tahmini})
    return {
        'merkez': [lat0, lon0], 'yaricap_m': r,
        'kaynak': '© OpenStreetMap katkıcıları (ODbL)', 'indirildi': time.strftime('%Y-%m-%d %H:%M'),
        'not': 'Yüksekliği OSM\'de olmayan binalar türüne göre sabit değerle çizilir (tahmini: true).',
        'binalar': binalar, 'yollar': yollar, 'atlanan_parca': atlanan,
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('--yaricap', type=int, default=700, help='metre (varsayılan 700)')
    ap.add_argument('--dosya', help='indirmek yerine bu Overpass cevabını dönüştür')
    ap.add_argument('--cikti', default=CIKTI)
    a = ap.parse_args()
    lat, lon = ev_konumu()
    print(f"Ev konumu: {lat:.6f}, {lon:.6f}" + ("  (ev_konumu.txt yok: varsayılan saha CMAC)" if (lat, lon) == CMAC else ""))
    if a.dosya:
        with open(a.dosya, encoding='utf-8') as f:
            ham = json.load(f)
    else:
        ham = indir(lat, lon, a.yaricap)
    v = donustur(ham, lat, lon, a.yaricap)
    os.makedirs(os.path.dirname(a.cikti), exist_ok=True)
    with open(a.cikti, 'w', encoding='utf-8') as f:
        json.dump(v, f, ensure_ascii=False, separators=(',', ':'))
    b = v['binalar']
    t = sum(1 for x in b if x['tahmini'])
    print(f"Bina: {len(b)}  (yüksekliği OSM'de olan: {len(b) - t}, tahmini: {t})")
    print(f"Yol: {len(v['yollar'])}   atlanan parça: {v['atlanan_parca']}")
    print(f"Kaydedildi: {a.cikti} ({os.path.getsize(a.cikti) // 1024} KB)")
    if not b:
        print("UYARI: hiç bina gelmedi. Bu bölgede OSM'de bina çizilmemiş olabilir; harita binasız çizilir.")


if __name__ == '__main__':
    main()
