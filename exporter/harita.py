"""
Canlı 3B harita için veri: exporter MAVLink mesajlarını buraya da verir, sayfa (harita_sayfa.html)
saniyede birkaç kez /harita/veri adresinden okur.

Haritada üç konum ayrı çizilir:
  gerçek  : aracın GERÇEK konumu. Sadece simülasyonda bilinir (SITL'in SIMSTATE mesajı).
            Gerçek bir araçta bu mesaj yoktur; harita o zaman sadece GPS ve ArduPilot tahminini çizer.
  gps     : GPS'in söylediği konum (GPS_RAW_INT). Spoofing'te bu kayar.
  tahmin  : ArduPilot'un kendi tahmini (GLOBAL_POSITION_INT). Spoofing'te GPS'i izler.
  filtre  : BİZİM filtremizin aracın gerçek konumu için tahmini (GPS eksi kestirilen GPS hatası).
            Gerçek bir araçta da vardır. Yavaş kaymada GPS'ten ayrılıp gerçeğe yakın kalır; ani
            sıçramadan sonra filtre yeni konuma yeniden başladığı için GPS'e oturur (orada
            "son güvenilir konum" işe yarar).
Yükseklik olarak ArduPilot'un yerden yüksekliği (barometre ağırlıklı) kullanılır.

Operasyon haritası (/ops) için GPS-kamera-ivmeölçer kontrolünün son değerleri de burada tutulur
(kamera_isle). Cesium haritası bunları kullanmaz.

Ayrıca: iki konumun izleri, alarm anlarının iğneleri (spoofing, jamming, arıza) ve
"son güvenilir konum" (GPS alarmı başlamadan hemen önceki GPS konumu).

Simülasyonda (gerçek konum biliniyorsa) her spoofing olayı için bir özet tutulur: GPS'in o olaydaki en
büyük hatası (yatay ve dikey) ve aracın gerçekte ne kadar sürüklendiği. Saldırı bitip GPS düzeldiğinde
alarm 30 sn daha açık kalır; sayfa bu sürede "GPS düzeldi" der ve özeti gösterir.
Dikey hata: GPS yüksekliği ile ArduPilot'un barometre ağırlıklı yüksekliği arasındaki farkın, saldırı
yokkenki değerinden sapması (SITL'de barometre GPS'ten etkilenmez).

Sadece standart kütüphane; diske bir şey yazmaz.
"""
import json
import math
import os
import threading
import time
from collections import deque

M_DERECE = 111320.0
IZ_HZ = 2.0                 # iz noktası sıklığı
IZ_MAKS = 1800              # 15 dakikalık iz
GUVENILIR_GERI_SN = 2.0     # son güvenilir konum: alarm başlangıcından bu kadar önceki GPS konumu
HIZ_ORT_N = 30             # /ops'ta gösterilen kamera ve GPS hızı: son 30 ölçümün (3 sn) ortalaması.
                           # 9 Aralık 3 uçuş, drone gerçekte dururken kamera hızının büyüklüğü: tek ölçümde en çok
                           # 0,86 m/s, 1 sn ortalamada 0,40, 3 sn ortalamada 0,21. Sayfa 0,25 altını "duruyor" yazar.
                           # Sadece gösterim; tespit kendi pencereleriyle çalışır, bundan etkilenmez.
TEMIZ_HATA_M = 1.0          # GPS hatası bunun altındaysa GPS "doğru" sayılır (sürüklenme başlangıcı için)
ANAHTAR_YOLU = os.path.expanduser(os.environ.get('CESIUM_ANAHTAR_DOSYASI', '~/.iha_cesium_token'))


def mesafe_m(a, b):
    """İki (enlem, boylam) arası yaklaşık mesafe (m); kısa mesafeler için yeterli."""
    if a is None or b is None:
        return None
    dn = (a[0] - b[0]) * M_DERECE
    de = (a[1] - b[1]) * M_DERECE * math.cos(math.radians(a[0]))
    return math.hypot(dn, de)


def cesium_anahtari():
    """Cesium ion anahtarı: ortam değişkeni ya da ~/.iha_cesium_token dosyası. Yoksa None.
    Anahtar proje klasöründe tutulmaz, git'e girmez."""
    a = os.environ.get('CESIUM_ANAHTARI', '').strip()
    if a:
        return a
    try:
        with open(ANAHTAR_YOLU, encoding='utf-8') as f:
            return f.read().strip() or None
    except OSError:
        return None


def _bildirim_durumu():
    from bildirim_izle import GOZCU
    return GOZCU.durum()


class HaritaDurumu:
    def __init__(self):
        self.kilit = threading.Lock()
        self.gercek = None       # (enlem, boylam)
        self.gps = None          # (enlem, boylam)
        self.tahmin = None       # (enlem, boylam)
        self.gps_alt = None      # GPS yüksekliği (m, deniz seviyesi)
        self.tahmin_alt = None   # ArduPilot yüksekliği (m, deniz seviyesi; barometre ağırlıklı)
        self.dikey_ofs = None    # saldırı yokken GPS - ArduPilot yükseklik farkı
        self.hata_iz = deque(maxlen=600)   # (an, gerçek konum, yatay hata, dikey hata): sürüklenme başlangıcı için
        self.olay_ozet = None    # son spoofing olayının özeti (simülasyonda)
        self._ref_gercek = None  # o olayda GPS'in henüz doğru olduğu son andaki gerçek konum
        self.spoof_kalan = None  # alarmın kapanmasına kalan süre (yeni belirti olmazsa)
        self.filtre = None       # (enlem, boylam): bizim filtrenin gerçek konum tahmini
        self.irtifa = None       # yerden yükseklik (m)
        self.tutum = (0.0, 0.0, 0.0)   # roll, pitch, yaw (radyan)
        self.uydu = None
        self.fix = None
        self.iz_gercek = deque(maxlen=IZ_MAKS)
        self.iz_gps = deque(maxlen=IZ_MAKS)    # (saat, enlem, boylam)
        self._son_iz = 0.0
        self.olaylar = deque(maxlen=60)
        self.ev = None
        self.son_guvenilir = None
        self._gps_temiz_an = None
        self.durum = {}
        self.kamera = None       # GPS-kamera-ivmeölçer kontrolünün son durumu (/ops için), kamera_isle()
        self.yukseklik_kaynak = None   # yükseklik üçgeninin son durumu (/ops için): exporter {'veri': ...} sözlüğünü bağlar
        self._hizlar = deque(maxlen=HIZ_ORT_N)   # son kamera ve GPS hızları (ekranda gösterim ortalaması için)
        self._onceki = {'spoof': False, 'jam': False, 'model': False, 'armed': 0}
        self.simdi = time.monotonic

    # --- MAVLink mesajları ---
    def mesaj(self, m):
        tip = m.get_type()
        with self.kilit:
            g = lambda ad, v=0: getattr(m, ad, v)
            if tip == 'SIMSTATE':
                if g('lat') or g('lng'):
                    self.gercek = (g('lat') / 1e7, g('lng') / 1e7)
            elif tip == 'GPS_RAW_INT':
                self.uydu, self.fix = g('satellites_visible', None), g('fix_type', None)
                if (self.fix or 0) >= 3 and (g('lat') or g('lon')):
                    self.gps = (g('lat') / 1e7, g('lon') / 1e7)
                    self.gps_alt = g('alt') / 1000.0
            elif tip == 'GLOBAL_POSITION_INT':
                if g('lat') or g('lon'):
                    self.tahmin = (g('lat') / 1e7, g('lon') / 1e7)
                self.irtifa = g('relative_alt') / 1000.0
                self.tahmin_alt = g('alt') / 1000.0
            elif tip == 'ATTITUDE':
                self.tutum = (g('roll', 0.0), g('pitch', 0.0), g('yaw', 0.0))
            else:
                return
            an = self.simdi()
            if an - self._son_iz >= 1.0 / IZ_HZ and self.irtifa is not None:
                self._son_iz = an
                h = round(self.irtifa, 2)
                if self.gercek:
                    self.iz_gercek.append((round(an, 1), round(self.gercek[0], 7), round(self.gercek[1], 7), h))
                if self.gps:
                    # 4. alan: GPS'in söylediği yükseklik (çizim için); 5. alan: aracın kendi (barometre) yüksekliği
                    self.iz_gps.append((round(an, 1), round(self.gps[0], 7), round(self.gps[1], 7), self.gps_irtifa(), h))
                self._hata_isle(an)

    def dikey_sapma(self):
        """GPS yüksekliğinin saldırı yokkenki farka göre sapması (m, işaretli: + GPS daha yukarıda) ya da None."""
        if self.gps_alt is None or self.tahmin_alt is None or self.dikey_ofs is None:
            return None
        return self.gps_alt - self.tahmin_alt - self.dikey_ofs

    def dikey_hata(self):
        d = self.dikey_sapma()
        return None if d is None else abs(d)

    def gps_irtifa(self):
        """Haritada GPS'in söylediği yerin yerden yüksekliği. Simülasyonda yükseklik saldırısı da görünsün diye
        dikey sapma eklenir; gerçek araçta (gerçek konum bilinmiyorsa) aracın yüksekliğiyle aynı çizilir."""
        if self.irtifa is None:
            return None
        d = self.dikey_sapma() if self.gercek is not None else None
        return round(self.irtifa + (d or 0.0), 2)

    def _hata_isle(self, an):
        """İz sıklığında: dikey farkın normal değerini öğren, hata izini tut, süren olayın özetini güncelle."""
        if self.gps_alt is not None and self.tahmin_alt is not None:
            f = self.gps_alt - self.tahmin_alt
            if self.dikey_ofs is None:
                self.dikey_ofs = f
            elif abs(f - self.dikey_ofs) < TEMIZ_HATA_M and not self._onceki['spoof']:
                self.dikey_ofs += 0.01 * (f - self.dikey_ofs)     # yavaş öğren; saldırıdayken öğrenme
        if self.gercek is None or self.gps is None:
            return
        yatay = mesafe_m(self.gercek, self.gps)
        dikey = self.dikey_hata() or 0.0
        self.hata_iz.append((an, self.gercek, yatay, dikey))
        oz = self.olay_ozet
        if oz is not None and oz.get('suruyor'):
            oz['en_buyuk_yatay_m'] = round(max(oz['en_buyuk_yatay_m'], yatay), 1)
            oz['en_buyuk_dikey_m'] = round(max(oz['en_buyuk_dikey_m'], dikey), 1)
            oz['en_buyuk_m'] = round(max(oz['en_buyuk_m'], math.hypot(yatay, dikey)), 1)
            if self._ref_gercek is not None:
                oz['surukleme_m'] = round(max(oz['surukleme_m'], mesafe_m(self.gercek, self._ref_gercek)), 1)

    def _olay_basla(self, an):
        """Yeni spoofing alarmı: GPS'in hâlâ doğru olduğu son anı bul (yavaş kaymada bu, alarmdan çok
        öncedir); sürüklenme o andaki gerçek konuma göre ölçülür."""
        self._ref_gercek = None
        s_ref = an
        for s, gercek, yatay, dikey in reversed(self.hata_iz):
            if yatay < TEMIZ_HATA_M and dikey < TEMIZ_HATA_M:
                self._ref_gercek, s_ref = gercek, s
                break
        if self._ref_gercek is None and self.gercek is not None:
            self._ref_gercek = self.gercek
        self.olay_ozet = {'suruyor': True, 'en_buyuk_m': 0.0, 'en_buyuk_yatay_m': 0.0,
                          'en_buyuk_dikey_m': 0.0, 'surukleme_m': 0.0}
        if self.hata_iz:
            # alarm gelene kadar biriken hata da bu olaya ait
            for s, gercek, yatay, dikey in self.hata_iz:
                if s >= s_ref:
                    self.olay_ozet['en_buyuk_yatay_m'] = round(max(self.olay_ozet['en_buyuk_yatay_m'], yatay), 1)
                    self.olay_ozet['en_buyuk_dikey_m'] = round(max(self.olay_ozet['en_buyuk_dikey_m'], dikey), 1)
                    self.olay_ozet['en_buyuk_m'] = round(max(self.olay_ozet['en_buyuk_m'], math.hypot(yatay, dikey)), 1)
                    if self._ref_gercek is not None:
                        self.olay_ozet['surukleme_m'] = round(max(self.olay_ozet['surukleme_m'],
                                                                  mesafe_m(gercek, self._ref_gercek)), 1)

    TEMIZLE_SAKLA_SN = 5.0   # temizlerken son bu kadar saniyelik iz kalır: "son güvenilir konum" ona bakar

    def temizle(self):
        """İzleri, iğneleri ve son güvenilir konumu siler (gösterimde her saldırı temiz haritada başlasın).
        Son birkaç saniyelik iz kalır: hemen ardından gelen alarmın "son güvenilir konumu" saldırıdan önceki
        bir noktadan alınabilsin (iz tamamen silinirse ilk iz noktası zaten saldırı altındaki konum olur).
        Süren bir spoofing alarmı varsa onun özeti kalır."""
        with self.kilit:
            sinir = self.simdi() - self.TEMIZLE_SAKLA_SN
            for iz in (self.iz_gercek, self.iz_gps):
                while iz and iz[0][0] < sinir:
                    iz.popleft()
            self.olaylar.clear()
            self.son_guvenilir = None
            if not self._onceki['spoof']:
                self.olay_ozet = None

    def kamera_isle(self, d):
        """kamera_tespit.KameraIzleyici.akis() sonucunu sayfa için sadeleştirip tutar (her OPTICAL_FLOW adımında).
        Sayılar olduğu gibi; eşikler de eklenir ki sayfa kendi kopyasını tutmasın."""
        from kamera_tespit import GK_ESIK, GI_ESIK, KI_ESIK
        y = lambda v, n=3: None if v is None else round(v, n)
        k = {'izleniyor': bool(d.get('izleniyor')), 'sebep': d.get('sebep'), 'alarm': bool(d.get('alarm')),
             'karar': d.get('karar'), 'esik': {str(n): e for n, e in GK_ESIK.items()},
             'gi_esik': {str(n): e for n, e in GI_ESIK.items()}, 'ki_esik': KI_ESIK}
        kh = gh = None
        if d.get('izleniyor') and d.get('kamera_hiz') is not None and d.get('gps_hiz') is not None:
            self._hizlar.append((d['kamera_hiz'], d['gps_hiz']))
            n = len(self._hizlar)
            kh = (sum(a[0][0] for a in self._hizlar) / n, sum(a[0][1] for a in self._hizlar) / n)
            gh = (sum(a[1][0] for a in self._hizlar) / n, sum(a[1][1] for a in self._hizlar) / n)
        else:
            self._hizlar.clear()
        if d.get('izleniyor'):
            k.update({'fark': {str(n): y(v) for n, v in (d.get('farklar') or {}).items()},
                      'gi': {str(n): y(v) for n, v in (d.get('gi') or {}).items()}, 'gi_bayrak': bool(d.get('gi_bayrak')),
                      'ki': y(d.get('ki')), 'ki_bayrak': bool(d.get('ki_bayrak')),
                      'kamera_hiz': None if kh is None else [y(kh[0]), y(kh[1])],   # 3 sn ortalama (gösterim)
                      'gps_hiz': None if gh is None else [y(gh[0]), y(gh[1])],
                      'hiz_ort_n': len(self._hizlar),
                      'alarm_sn': y(d.get('alarm_sn'), 1),
                      'gi_goruldu': bool(d.get('gi_goruldu')), 'ki_goruldu': bool(d.get('ki_goruldu'))})
        with self.kilit:
            self.kamera = k

    def filtre_konum(self, konum):
        with self.kilit:
            self.filtre = konum

    # --- saniyede bir: alarm durumları ---
    def kare(self, saat, armed, spoof, jam, model, tur=None, baslik=None, voltaj=None, batarya=None, mod=None,
             spoof_kalan=None, spoof_kayik=None, spoof_kayik_v=0.0, celiski=False, kal_yuk=False):
        """saat: datetime. tur: arıza türü ('motor1'..'motor4', 'batarya') ya da None.
        spoof_kalan: spoofing alarmı açıksa, yeni belirti gelmezse kapanmasına kalan süre (sn).
        spoof_kayik: sarı uyarı: geri alınmamış GPS sıçraması ya da hesaplanan kayma (m), yoksa None.
        spoof_kayik_v: sarı uyarı bir hız notundan geliyorsa GPS'in kayma hızı (m/s), yoksa 0.
        celiski: Kalman'ın alarmı sadece yükseklikte ve üçgen barometreyi gösteriyor (exporter CELISKI_SN): Kalman
        alarmı durumda kalır, ama harita bunu GPS saldırısı saymaz (iğne, "son güvenilir konum", olay özeti yok).
        kal_yuk: Kalman'ın alarmı sadece yükseklik testinden (22 Aralık): yatay konum sağlam, harita yatay GPS
        saldırısı işaretlerini çizmez; ekranlar "GPS yüksekliği şüpheli" der."""
        spoof_alarm, spoof = spoof, (spoof and not celiski and not kal_yuk)
        with self.kilit:
            an = self.simdi()
            o = self._onceki
            if armed and not o['armed']:        # yeni uçuş: izleri ve iğneleri temizle
                self.iz_gercek.clear(); self.iz_gps.clear(); self.olaylar.clear()
                self.son_guvenilir = None
                self.olay_ozet = None
                self.ev = self.gercek or self.gps
            konum = self.gercek or self.tahmin or self.gps
            if (spoof and not o['spoof']) or (jam and not o['jam']):
                # aynı GPS olayının 2 sn öncesinden kalan kısa "arıza" iğnesi: o da bu olayın parçası, kaldır
                for x in [x for x in self.olaylar if x['tur'] == 'ariza' and an - x.get('_an', -99) <= 2.5]:
                    self.olaylar.remove(x)
            if spoof and not o['spoof']:
                self._olay(saat, 'spoofing', 'GPS spoofing şüphesi', konum)
                self.son_guvenilir = self._geriden_gps(an, GUVENILIR_GERI_SN)
                self._olay_basla(an)
            if not spoof and o['spoof'] and self.olay_ozet is not None:
                self.olay_ozet['suruyor'] = False
            self.spoof_kalan = round(spoof_kalan, 1) if (spoof_alarm and spoof_kalan is not None) else None
            if jam and not o['jam']:
                self._olay(saat, 'jamming', 'GPS jamming şüphesi', konum)
                self.son_guvenilir = self._geriden_gps(an, GUVENILIR_GERI_SN)
            if model and not o['model']:
                self._olay(saat, 'ariza', baslik or 'Arıza', konum)
            kal_yuk_simdi = bool(kal_yuk and spoof_alarm)
            if kal_yuk_simdi and not o.get('kal_yuk') and not spoof:
                # yükseklik alarmı: önceki yatay saldırıdan kalan "son güvenilir konum" bu olaya ait değil
                self.son_guvenilir = None
            # GPS alarmı ve sarı uyarı bittikten 30 sn sonra "son güvenilir konum" silinir: sonraki normal uçuşta eski
            # olayın işareti "alarmdan 2 sn önce" diye durmasın (olay iğneleri geçmiş için kalır)
            if spoof_alarm or jam or spoof_kayik is not None:
                self._gps_temiz_an = None
            elif self._gps_temiz_an is None:
                self._gps_temiz_an = an
            elif self.son_guvenilir is not None and an - self._gps_temiz_an >= 30.0:
                self.son_guvenilir = None
            self._onceki = {'spoof': spoof, 'jam': jam, 'model': model, 'armed': armed, 'kal_yuk': kal_yuk_simdi}
            self.durum = {'armed': armed, 'spoof': spoof_alarm, 'celiski': bool(celiski and spoof_alarm),
                          'kal_yuk': bool(kal_yuk and spoof_alarm and not celiski),
                          'jam': jam, 'model': model, 'tur': tur,
                          'kayik': None if spoof_kayik is None else round(spoof_kayik, 1),
                          'kayik_v': round(spoof_kayik_v or 0.0, 2),
                          'baslik': baslik, 'voltaj': voltaj, 'batarya': batarya, 'mod': mod,
                          'saat': saat.strftime('%H:%M:%S')}

    def _olay(self, saat, tur, metin, konum):
        if konum is None:
            return
        self.olaylar.append({'tur': tur, 'metin': metin, 'saat': saat.strftime('%H:%M:%S'), '_an': self.simdi(),
                             'enlem': round(konum[0], 7), 'boylam': round(konum[1], 7),
                             'irtifa': round(self.irtifa or 0.0, 1),
                             'gps': [round(self.gps[0], 7), round(self.gps[1], 7)] if self.gps else None})

    def _geriden_gps(self, an, geri):
        hedef = an - geri
        aday = None
        # Yükseklik olarak aracın barometre yüksekliği: GPS yüksekliği saldırıda yanlış olabilir.
        for s, la, lo, _h_gps, h in self.iz_gps:
            if s <= hedef:
                aday = (la, lo, h)
            else:
                break
        if aday is None and self.iz_gps:
            aday = (self.iz_gps[0][1], self.iz_gps[0][2], self.iz_gps[0][4])
        return None if aday is None else {'enlem': aday[0], 'boylam': aday[1], 'irtifa': aday[2]}

    def konum_ozeti(self):
        """Uçuş kaydı (rapor) için: gerçek konum, GPS konumu, son güvenilir konum."""
        with self.kilit:
            return {'gercek': self.gercek, 'gps': self.gps, 'son_guvenilir': self.son_guvenilir}

    def json(self):
        with self.kilit:
            veri = {
                'gercek': self.gercek, 'gps': self.gps, 'tahmin': self.tahmin, 'filtre': self.filtre,
                'filtre_hatasi_m': None if (self.gercek is None or self.filtre is None) else round(mesafe_m(self.gercek, self.filtre), 2),
                'irtifa': self.irtifa, 'tutum': [round(x, 4) for x in self.tutum],
                'uydu': self.uydu, 'fix': self.fix,
                'gps_hatasi_m': None if self.gercek is None else (
                    None if self.gps is None else round(mesafe_m(self.gercek, self.gps), 2)),
                'gps_dikey_hatasi_m': None if (self.gercek is None or self.dikey_hata() is None) else round(self.dikey_hata(), 2),
                'olay_ozet': self.olay_ozet, 'spoof_kalan_sn': self.spoof_kalan, 'gps_irtifa': self.gps_irtifa(),
                'iz_gercek': [p[1:] for p in self.iz_gercek],
                'iz_gps': [p[1:4] for p in self.iz_gps],
                'olaylar': [{k: v for k, v in x.items() if k != '_an'} for x in self.olaylar],
                'son_guvenilir': self.son_guvenilir,
                'bildirim': _bildirim_durumu(),
                'ev': self.ev, 'durum': self.durum, 'kamera': self.kamera,
                'yukseklik': (self.yukseklik_kaynak or {}).get('veri'),
                'simulasyon': self.gercek is not None,
            }
        return json.dumps(veri, ensure_ascii=False).encode('utf-8')
