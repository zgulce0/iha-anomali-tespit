"""Olay kararı: bir saldırı ya da arıza = bir olay = bir Telegram mesajı (22 Aralık).

Neden: önceden her dedektörün kendi Prometheus kuralı vardı. Tek bir yükseklik saldırısını hem Kalman hem yükseklik
üçgeni görünce Telegram'a iki ayrı alarm gidiyordu; dışarıdan bakan biri bunu iki olay ya da çelişki sanıyordu.
Alertmanager'da gruplamak da yetmedi: olayın içinde her kanıt açılıp kapandıkça yeni mesaj atıyor, Prometheus
kapanmış alarmları 15 dk tekrar gönderdiği için önceki olayın kanıtı sonraki olayın mesajına karışıyordu.

Şimdi karar ekranın kararını verdiği yerde (exporter) verilir:
  drone_olay{olay}                       1 = olay sürüyor (gps, sensor, ariza, gps_sinyali)
  drone_olay_baslik{olay, baslik}        olayın başlığı (ör. "GPS ŞÜPHELİ · YÜKSEKLİK")
  drone_olay_kanit{olay, sira, saat, metin}   bu olayda görülen her kanıt; 1 = sürüyor, 0 = kapandı
Prometheus'ta olay başına TEK kural var (monitoring/alerts.yml); başlık ve kanıtlar açıklamaya bu metriklerden yazılır.
Alertmanager açıklama değişince yeniden mesaj atmaz: her olay için 1 ALARM + 1 BİTTİ.

Bir kanıt, eskiden kendi Prometheus kuralında olan bekleme süresi kadar kesintisiz sürünce sayılır (Kalman 5 sn,
üçgen 5 sn, kamera kontrolü 10 sn, arıza modeli 5 sn, jamming 5 sn): kısa dalgalanmalar olay açmaz.
Olay, sayılmış kanıtların hepsi kapandıktan BEKLE_SN sonra biter (kısa kesintide ikinci mesaj gitmesin).
"""
import time

BEKLE_SN = 10.0

# kanıt anahtarı -> (olay, bekleme sn, metin). Metin Telegram'da kanıt satırı olur.
KANITLAR = {
    'kalman_konum':     ('gps', 5.0, 'Kalman: GPS konumu/hızı ivmeölçerin gördüğü hareketle uyuşmuyor'),
    'kalman_yukseklik': ('gps', 5.0, 'Kalman: GPS yüksekliği barometre ve ivmeölçerle uyuşmuyor'),
    'kamera_gps':       ('gps', 10.0, 'GPS–kamera: GPS hızı kamerayla uyuşmuyor; ivmeölçer kamerayı doğruluyor'),
    'kamera_belirsiz':  ('gps', 10.0, 'GPS–kamera: GPS ile kamera hızı uyuşmuyor; hangisinin yanlış olduğu belli değil'),
    'ucgen_gps':        ('gps', 5.0, 'Yükseklik üçgeni: GPS yüksekliği barometre ve mesafe sensöründen ayrıştı'),
    'ucgen_baro':       ('sensor', 5.0, 'Yükseklik üçgeni: barometre, GPS ve mesafe sensöründen ayrıştı '
                                        '(ArduPilot yüksekliği barometreden alır)'),
    'kalman_baro':      ('sensor', 5.0, 'Kalman: GPS yüksekliği ile barometre uyuşmuyor; üçgen hatanın barometrede '
                                        'olduğunu gösteriyor'),
    'ucgen_mesafe':     ('sensor', 5.0, 'Yükseklik üçgeni: mesafe sensörü, GPS ve barometreden ayrıştı'),
    'kamera_kamera':    ('sensor', 10.0, 'GPS–kamera: kamera hızı GPS ile uyuşmuyor; ivmeölçer GPS\'i doğruluyor'),
    'model':            ('ariza', 5.0, None),          # metin arıza türüne göre: model_metni()
    'jamming':          ('gps_sinyali', 5.0, 'Jamming: uydu sayısı düştü ya da GPS fix kaybedildi'),
}
OLAYLAR = ('gps', 'sensor', 'ariza', 'gps_sinyali')


def model_metni(tur, skor):
    ad = 'Batarya: voltaj ile akım arasındaki ilişki bozuldu' if tur == 'batarya' else \
         f"Motor {tur[-1]} diğer motorlardan ayrıldı" if tur and tur.startswith('motor') else 'Arıza'
    return f"Arıza modeli: {ad} (en yüksek skor {skor:.1f}; sınır 1,0)".replace(f'{skor:.1f}', f'{skor:.1f}'.replace('.', ',')) \
        if skor else f"Arıza modeli: {ad}"


def baslik(olay, gorulen, tur=None):
    """gorulen: bu olayda sayılmış kanıt anahtarları."""
    if olay == 'gps':
        yatay = bool({'kalman_konum', 'kamera_gps'} & gorulen)
        dikey = bool({'kalman_yukseklik', 'ucgen_gps'} & gorulen)
        ek = ' · KONUM VE YÜKSEKLİK' if (yatay and dikey) else ' · YÜKSEKLİK' if dikey else \
             ' · YATAY KONUM' if yatay else ''
        return 'GPS ŞÜPHELİ' + ek
    if olay == 'sensor':
        if {'ucgen_baro', 'kalman_baro'} & gorulen and 'ucgen_mesafe' in gorulen:
            return 'BAROMETRE VE MESAFE SENSÖRÜ ŞÜPHELİ'      # iki sensör birden (sıçrama kuralı, 24 Aralık)
        if {'ucgen_baro', 'kalman_baro'} & gorulen:
            return 'BAROMETRE ŞÜPHELİ'
        if 'ucgen_mesafe' in gorulen:
            return 'MESAFE SENSÖRÜ ŞÜPHELİ'
        return 'KAMERA ŞÜPHELİ'
    if olay == 'ariza':
        # ekrandaki başlıkla aynı (aciklama.py)
        return 'BATARYA SORUNU (OLASI)' if tur == 'batarya' else \
               f'MOTOR {tur[-1]} ARIZALI (OLASI)' if tur and tur.startswith('motor') else 'ARIZA ŞÜPHESİ'
    return 'GPS JAMMING ŞÜPHESİ'


KISA = {'kalman_konum': 'Kalman', 'kalman_yukseklik': 'Kalman', 'kalman_baro': 'Kalman', 'kamera_gps': 'GPS–kamera',
        'kamera_belirsiz': 'GPS–kamera', 'kamera_kamera': 'GPS–kamera', 'ucgen_gps': 'yükseklik üçgeni',
        'ucgen_baro': 'yükseklik üçgeni', 'ucgen_mesafe': 'yükseklik üçgeni', 'model': 'arıza modeli', 'jamming': 'jamming'}


def ekran_olay_turu(baslik):
    """Ekrandaki alarm başlığı hangi olaya ait (ekranın tek başlığı var; diğer sürenler "AYNI ANDA" satırında)."""
    b = (baslik or '').lower()
    if b.startswith(('gps şüpheli', 'gps spoofing', 'gps yüksekliği')):
        return 'gps'
    if b.startswith(('barometre', 'mesafe', 'kamera şüpheli', 'yükseklik sensörleri')):
        return 'sensor'
    if b.startswith(('motor', 'batarya', 'anomali')):
        return 'ariza'
    if b.startswith('gps jamming'):
        return 'gps_sinyali'
    return None


class OlayIzleyici:
    def __init__(self, g_olay, g_baslik, g_kanit, drone_id, saat=time.time):
        self.g_olay, self.g_baslik, self.g_kanit, self.drone_id, self.saat = g_olay, g_baslik, g_kanit, drone_id, saat
        self.ilk_on = {}                   # kanıt -> kesintisiz açık olduğu ilk an (monotonic)
        self.o = {o: None for o in OLAYLAR}   # olay -> {'kanit': {anahtar: [sira, saat, metin, aciksa]}, 'son': an, ...}
        self.yazilan = {o: [] for o in OLAYLAR}   # silinecek etiket setleri
        for o in OLAYLAR:
            g_olay.labels(drone_id=drone_id, olay=o).set(0)

    def adim(self, an, acik, tur=None, skor=None):
        """an: time.monotonic(); acik: şu an açık kanıt anahtarları (küme). tur/skor: arıza modeli türü ve skoru."""
        for k in list(self.ilk_on):
            if k not in acik:
                del self.ilk_on[k]
        for k in acik:
            self.ilk_on.setdefault(k, an)
        sayilan = {k for k in acik if an - self.ilk_on[k] >= KANITLAR[k][1]}
        for olay in OLAYLAR:
            simdi = {k for k in sayilan if KANITLAR[k][0] == olay}
            d = self.o[olay]
            if d is None and simdi:
                d = self.o[olay] = {'kanit': {}, 'son': an, 'tur': None, 'skor': 0.0}
            if d is None:
                continue
            if simdi:
                d['son'] = an
            # ekrandaki "AYNI ANDA" satırı için: kanıtlarından biri şu an açık mı (10 sn bekleme süresinde değil)
            d['acik'] = any(k in acik for k in d['kanit'])
            d['simdi'] = {k for k in d['kanit'] if k in acik}   # "AYNI ANDA" başlığı şu an açık kanıttan yazılır
            for k in simdi:
                if k not in d['kanit']:
                    # saat: dedektörün alarmının başladığı an (bekleme süresinden önce), ekrandaki saatle aynı
                    basladi = self.saat() - (an - self.ilk_on[k])
                    d['kanit'][k] = (len(d['kanit']) + 1, time.strftime('%H:%M:%S', time.localtime(basladi)))
            if olay == 'ariza' and 'model' in simdi:
                d['tur'] = tur or d['tur']
                d['skor'] = max(d['skor'], round(skor or 0.0, 1))
            if not simdi and an - d['son'] >= BEKLE_SN:
                self._bitir(olay)
                continue
            self._yaz(olay, d, simdi)

    def ayni_anda(self, ekran_baslik):
        """Ekranın gösterdiği olay dışında süren olaylar: ['GPS ŞÜPHELİ · YATAY KONUM (Kalman)', ...].
        Ekranın başlığı bilinen bir olaya ait değilse (normal, dikkat) boş liste."""
        ana = ekran_olay_turu(ekran_baslik)
        if ana is None:
            return []
        out = []
        for o, d in self.o.items():
            if d is None or o == ana or not d.get('acik'):
                continue                       # bekleme süresindeki olay yazılmaz: ekranda kontrolü "normal" görünür
            # 24 Aralık: şu an açık kanıta göre. Barometre ile mesafe aynı olay grubunda; olay barometreyle başlayıp
            # mesafeyle sürünce satır "BAROMETRE" yazarken üçgen "MESAFE" diyordu.
            simdi = d.get('simdi') or set(d['kanit'])
            kanit = ' + '.join(dict.fromkeys(KISA[k] for k in d['kanit'] if k in simdi))
            out.append(baslik(o, simdi, d['tur']) + (f' ({kanit})' if kanit else ''))
        return out

    def _yaz(self, olay, d, simdi):
        # önce yenileri yaz, sonra artık geçerli olmayanları sil: araya giren bir okumada kanıt eksik görünmesin
        yeni = [{'drone_id': self.drone_id, 'olay': olay, 'baslik': baslik(olay, set(d['kanit']), d['tur'])}]
        self.g_baslik.labels(**yeni[0]).set(1)
        for k, (sira, saat) in d['kanit'].items():
            metin = model_metni(d['tur'], d['skor']) if k == 'model' else KANITLAR[k][2]
            e = {'drone_id': self.drone_id, 'olay': olay, 'sira': f'{sira:02d}', 'saat': saat, 'metin': metin}
            self.g_kanit.labels(**e).set(1 if k in simdi else 0)
            yeni.append(e)
        self._sil([e for e in self.yazilan[olay] if e not in yeni])
        self.yazilan[olay] = yeni
        self.g_olay.labels(drone_id=self.drone_id, olay=olay).set(1)

    def _sil(self, etiketler):
        for e in etiketler:
            try:
                (self.g_baslik if 'baslik' in e else self.g_kanit).remove(*e.values())
            except KeyError:
                pass

    def _bitir(self, olay):
        self.g_olay.labels(drone_id=self.drone_id, olay=olay).set(0)
        self._sil(self.yazilan[olay])
        self.yazilan[olay] = []
        self.o[olay] = None
