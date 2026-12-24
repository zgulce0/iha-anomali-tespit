"""
Yükseklik üçgeni (canlı): GPS yüksekliği - barometre - mesafe sensörü karşılaştırması.

Analiz: docs/yukseklik_ucgeni_analiz.docx (11 Aralık 2026). Bu dosya analizdeki kodun canlıda adım adım
(saniyede 10 kez) çalışan halidir; aynı eşikler, aynı kurallar.

Ne yapar:
  - Üç sensör ortak sıfıra getirilir: araç YERDEYKEN (mesafe < 0,3 m), üç sensör de geçerli ve 1 sn boyunca
    sabitken her sensörün ortalaması sıfır olur. Yerde kaldıkça sıfır yenilenir; kalkınca dondurulur.
    Havadayken kendiliğinden yeni sıfır ALINMAZ (exporter uçuş ortasında başlarsa üçgen o uçuşta kapalı kalır).
  - Mesafe eğime göre düzeltilir (cos(roll) x cos(pitch)); eğim 25 dereceyi aşarsa mesafe kullanılmaz.
  - GPS yüksekliği 0,2 sn geriden gelir: GPS(t), barometre ve mesafenin (t - 0,2 sn) değeriyle karşılaştırılır.
  - Üç kenar (GPS-baro, GPS-mesafe, baro-mesafe) için dört kontrol: son 1, 5, 20 sn'deki değişim ve
    5 sn ortalamanın sıfırdan uzaklığı (mutlak seviye). Bir kontrol eşiği aşarsa kenar "aştı" sayılır.
  - Köşe kuralı: bir sensöre bağlı iki kenar aşıp üçüncüsü aşmazsa o sensör şüpheli; başka karışım "belli değil".
  - Tutma: sıfırdan UZAKLAŞAN ani bir sıçramayla açılan sensör kararı, iki kenar sıçramadan önceki seviyeye
    dönene (ya da o seviyenin öbür tarafına geçene) kadar tutulur; dönüş 1 sn boyunca sürerse bırakılır.
  - Dönüş (23 Aralık): tutulan sensörün iki kenarı da sıçramadan önceki seviyeye döner (fark, sıçramanın %30'u
    ya da 1 sn eşiğinden küçük) ve bu 1 sn sürerse tutma bırakılır. Dönüşün kendisi de bir "değişim"dir ve
    1/5/20 sn değişim kontrollerinde 20 sn boyunca eşiği aşar; eskiden bu yüzden alarm, sensör düzeldikten
    sonra ~22 sn daha açık kalıyordu (panelde mesafe 2 katı: şalter kapandıktan 25 sn sonra kapandı). Şimdi
    dönüşten sonraki 25 sn (20 sn pencere + 5 sn ortalama) o iki kenarda değişim kontrolleri yerine sıçrama
    öncesi seviyeden uzaklığa bakılır: sensör yeniden uzaklaşırsa (bant aşılırsa) kenar yine "aştı" sayılır.
  - Alarm: aynı karar 0,3 sn sürerse açılır, 3 sn normal kalınca kapanır.
    Kırmızı (Telegram'a gider): GPS / barometre / mesafe sensörü şüpheli VE o sensörün iki kenarında
      1, 5 ya da 20 sn'lik değişim kontrollerinden biri de eşiği aşmış (zamansal kanıt).
    Sarı (sadece ekran): sensör adı var ama kanıt sadece mutlak seviye (fark yavaş oluşmuş: GPS'in kendi
      hatası da olabilir, yavaş bir saldırı da); ya da kaynak belli değil.
    Bilgi (sadece ekran): mesafe sensörü ölçemiyor.
    Bir alarm sarı açılıp sonra zamansal kanıt gelirse aynı alarm kırmızıya yükselir; kırmızıdan sarıya
    inmez (aynı olay için ikinci Telegram bildirimi olmasın). Alarm bitince sıfırlanır.

Eşikler (P1 = gerçekçiliği artırılmış sentetik hata modeli, 20 tohumun medyanı; metre):
eşik uçuşlarındaki normal en büyük değerin 1,5 katı. Simülasyondan; gerçek bir araçta yeniden ölçülmeli.
"""
import math
from collections import deque

DT = 0.1                     # adım (sn): saniyede 10 kez
GPS_GECIKME_N = 2            # GPS 0,2 sn geriden gelir (eşik uçuşlarında GPS-mesafe farkını en aza indiren)
KENARLAR = ('gb', 'gm', 'bm')
KENAR_AD = {'gb': 'GPS–barometre', 'gm': 'GPS–mesafe', 'bm': 'barometre–mesafe'}
KONTROLLER = ('K1', 'K5', 'K20', 'MUT')
KONTROL_AD = {'K1': '1 sn değişim', 'K5': '5 sn değişim', 'K20': '20 sn değişim', 'MUT': 'mutlak seviye'}
PENCERE = {'K1': 10, 'K5': 50, 'K20': 200}
ESIK = {   # P1 medyanı (m)
    ('gb', 'K1'): 1.54, ('gb', 'K5'): 2.50, ('gb', 'K20'): 3.39, ('gb', 'MUT'): 5.12,
    ('gm', 'K1'): 1.51, ('gm', 'K5'): 2.47, ('gm', 'K20'): 3.33, ('gm', 'MUT'): 4.93,
    ('bm', 'K1'): 0.15, ('bm', 'K5'): 0.40, ('bm', 'K20'): 0.66, ('bm', 'MUT'): 0.97,
}
SENSOR_KENAR = {'gps': ('gb', 'gm'), 'baro': ('gb', 'bm'), 'mesafe': ('gm', 'bm')}
SENSOR_AD = {'gps': 'GPS yüksekliği', 'baro': 'barometre', 'mesafe': 'mesafe sensörü'}
SARI_BASLIK = {'gps': 'GPS yüksekliği yavaş ayrıştı', 'baro': 'Barometre yavaş ayrıştı',
               'mesafe': 'Mesafe sensörü yavaş ayrıştı'}      # sensör adı var, kanıt sadece mutlak seviye
# İki sensör birden (24 Aralık): üçten ikisi bozukken çoğunluk kuralı çalışmaz; sıçrama kuralıyla (aşağıda) verilir.
IKILI = {frozenset(('gps', 'baro')): 'gps+baro', frozenset(('gps', 'mesafe')): 'gps+mesafe',
         frozenset(('baro', 'mesafe')): 'baro+mesafe'}
KARAR_BASLIK = {'gps': 'GPS yüksekliği şüpheli', 'baro': 'Barometre şüpheli', 'mesafe': 'Mesafe sensörü şüpheli',
                'gps+baro': 'GPS yüksekliği ve barometre şüpheli',
                'gps+mesafe': 'GPS yüksekliği ve mesafe sensörü şüpheli',
                'baro+mesafe': 'Barometre ve mesafe sensörü şüpheli',
                'belli_degil': 'Yükseklik sensörleri uyuşmuyor, kaynak belli değil',
                'mesafe_gecersiz': 'Mesafe sensörü ölçemiyor'}
SEVIYE = {'gps': 'kirmizi', 'baro': 'kirmizi', 'mesafe': 'kirmizi', 'gps+baro': 'kirmizi', 'gps+mesafe': 'kirmizi',
          'baro+mesafe': 'kirmizi', 'belli_degil': 'sari', 'mesafe_gecersiz': 'bilgi'}
MES_MIN_M, MES_MAX_M = 0.5, 40.0      # mesafe bu aralıkta geçerli (TF02-Pro 0,1-40 m; 0,5 altı: kalkış/iniş)
YERDE_M = 0.3                          # mesafe bunun altındaysa araç yerde
EGIM_MAX_DER = 25.0
SIFIR_N = 10                           # sıfır: 1 sn
SIFIR_OYNAMA_M = 0.5                   # o 1 sn'de her sensörün en büyük-en küçük farkı en fazla bu kadar
ALARM_N = 3                            # aynı karar 0,3 sn sürerse alarm
KAPANIS_N = 30                         # 3 sn normal kalınca alarm kapanır
GERI_N = 20                            # tutma referansı: alarmdan 2 sn önceki seviye
BIRAKMA_N = 10                         # tutma: dönüş 1 sn sürerse bırak (analizde 1 adım; bkz. test)
DONUS_ORAN = 0.3                       # dönüş: sıçrama öncesi seviyeye, sıçramanın bu oranından yakın
DONUS_PENCERE_N = PENCERE['K20'] + 50  # dönüşten sonra değişim kontrolleri yerine seviye bakılan süre (25 sn)
SICRAMA_M = 3.0                        # sıçrama kuralı: bir sensör yarım saniyede bundan fazla değişti
SICRAMA_N = 5                          # yarım saniye (10 Hz)


def _ort(xs, en_az):
    v = [x for x in xs if x is not None and not math.isnan(x)]
    return (sum(v) / len(v)) if len(v) >= en_az else float('nan')


def _gecerli(x):
    return x is not None and not math.isnan(x)


class YukseklikUcgeni:
    def __init__(self, esik=None, birakma_n=BIRAKMA_N):
        self.esik = dict(ESIK if esik is None else esik)
        self.birakma_n = birakma_n
        self.sifir = None                  # {'g','b','m'} ham değerler (yerde alınan)
        self._yer = deque(maxlen=SIFIR_N)  # yerdeki son ham ölçümler
        self.sifirla_ucus()
        self.durum = self._bos_durum('hazır değil (henüz yerde sıfır alınmadı)')

    # ---- uçuş başına sıfırlanan kısım ------------------------------------------------------------------
    def sifirla_ucus(self):
        self._gecikme = deque(maxlen=GPS_GECIKME_N + 1)        # (b, m, egim) son 3 adım
        self._ham = {e: deque(maxlen=50) for e in KENARLAR}     # kenar değerleri (MUT için 5 sn)
        self._m1 = {e: deque(maxlen=PENCERE['K20'] + 1 + 2) for e in KENARLAR}   # 1 sn ortalamaları geçmişi
        self._k0 = deque(maxlen=3)        # ham kararın son 3 adımı (tutma başlangıcı için)
        self.tut = None
        self.ref = {}
        self.yon = {}
        self._birak_say = 0
        self.tepe_sapma = {}              # tutma sürerken her kenarın sıçrama öncesi seviyeden en büyük uzaklığı
        self._donus_say = 0
        self.donus = None                 # {'kenarlar','ref','bant','bitis'}: dönüşten sonraki seviye bakışı
        self._sh = {k: deque(maxlen=SICRAMA_N + 1) for k in SENSOR_KENAR}   # sensör başına son 0,5 sn
        self.sicrayan = {}                # sensör -> {'ref': {diger: fark}, 'tepe', 'don', 'kref': {kenar: m1}}
        self.alarm = None                 # {'karar','seviye','bas_adim','bas_saat','tepe','kenarlar_asti'}
        self._ayni = (None, 0)            # (karar, kaç adımdır)
        self._normal_say = 0
        self.adim_no = 0

    def _bos_durum(self, sebep):
        return {'hazir': False, 'sebep': sebep, 'karar': 'normal', 'alarm': None,
                'kenarlar': {e: None for e in KENARLAR}, 'oranlar': {e: None for e in KENARLAR}}

    # ---- ana adım -----------------------------------------------------------------------------------
    def ornek(self, saat, gps_m, baro_m, mesafe_m, roll, pitch):
        """Saniyede 10 kez çağrılır, her sensörün o anki son değeriyle (yoksa / eskiyse None).
        gps_m: GPS yüksekliği (m, deniz seviyesi ya da herhangi sabit sıfır), baro_m: barometre yüksekliği (m,
        herhangi sabit sıfır), mesafe_m: mesafe sensörü (m, ham), roll/pitch: radyan. saat: sn (olay kaydı için).
        Döner: self.durum"""
        egim = (math.cos(roll) * math.cos(pitch)) if (_gecerli(roll) and _gecerli(pitch)) else float('nan')
        mes_d = mesafe_m * egim if (_gecerli(mesafe_m) and _gecerli(egim)) else float('nan')
        egim_der = math.degrees(math.acos(max(-1.0, min(1.0, egim)))) if _gecerli(egim) else float('nan')
        # yerde: mesafe 0,3 m altında VE (sıfır varsa) barometre de sıfıra yakın. Sadece mesafeye bakılsaydı,
        # havada 0 okuyan bozuk bir mesafe sensörü sıfırın havada yeniden alınmasına yol açardı.
        yerde = (_gecerli(mes_d) and mes_d < YERDE_M
                 and (self.sifir is None or (_gecerli(baro_m) and abs(baro_m - self.sifir['b']) < 1.0)))

        # 1) sıfır: yerde ve üç sensör geçerliyken
        if yerde:
            if _gecerli(gps_m) and _gecerli(baro_m):
                self._yer.append((gps_m, baro_m, mes_d))
                if len(self._yer) == SIFIR_N and all(
                        max(x[i] for x in self._yer) - min(x[i] for x in self._yer) <= SIFIR_OYNAMA_M for i in range(3)):
                    self.sifir = {'g': sum(x[0] for x in self._yer) / SIFIR_N, 'b': sum(x[1] for x in self._yer) / SIFIR_N,
                                  'm': sum(x[2] for x in self._yer) / SIFIR_N}
            else:
                self._yer.clear()
            if self.adim_no:
                self.sifirla_ucus()
            self.durum = self._bos_durum('yerde' if self.sifir is not None else
                                         'hazır değil (yerde sıfır alınamadı: sensörler geçersiz ya da oynuyor)')
            return self.durum
        self._yer.clear()
        if self.sifir is None:
            self.durum = self._bos_durum('hazır değil (araç yerdeyken sıfır alınamadı; exporter uçuş ortasında mı başladı?)')
            return self.durum

        # 2) ortak sıfır ve GPS hizalaması
        s = self.sifir
        g = gps_m - s['g'] if _gecerli(gps_m) else float('nan')
        b_simdi = baro_m - s['b'] if _gecerli(baro_m) else float('nan')
        m_simdi = mes_d - s['m'] if _gecerli(mes_d) else float('nan')
        self._gecikme.append((b_simdi, m_simdi, egim_der, mes_d))
        self.adim_no += 1
        if len(self._gecikme) <= GPS_GECIKME_N:
            self.durum = self._bos_durum('başlıyor')
            self.durum['hazir'] = True
            return self.durum
        b, m, eg, mes_ham = self._gecikme[0]

        # 3) kenarlar
        mes_gecerli = _gecerli(m) and _gecerli(mes_ham) and MES_MIN_M <= m <= MES_MAX_M and _gecerli(eg) and eg < EGIM_MAX_DER
        havada = (int(_gecerli(g) and g > 0.5) + int(_gecerli(b) and b > 0.5) + int(_gecerli(m) and m > 0.5)) >= 2
        nan = float('nan')
        x = {'gb': (g - b) if (havada and _gecerli(g) and _gecerli(b)) else nan,
             'gm': (g - m) if (mes_gecerli and _gecerli(g)) else nan,
             'bm': (b - m) if (mes_gecerli and _gecerli(b)) else nan}
        mes_gecersiz = (not (_gecerli(m) and MES_MIN_M <= m <= MES_MAX_M)) and _gecerli(g) and g > 2.0 and _gecerli(b) and b > 2.0

        F = {}
        for e in KENARLAR:
            self._ham[e].append(x[e])
            son10 = list(self._ham[e])[-10:]
            m1 = _ort(son10, 8) if len(son10) == 10 else nan
            self._m1[e].append(m1)
            hist = self._m1[e]
            for o, w in PENCERE.items():
                F[(e, o)] = abs(hist[-1] - hist[-1 - w]) if len(hist) > w else nan
            F[(e, 'MUT')] = abs(_ort(self._ham[e], 40)) if len(self._ham[e]) == 50 else nan

        # 3b) sıçrama kuralı (24 Aralık): bir drone yarım saniyede 3 m yükselip alçalamaz (6 m/s; ArduCopter'ın
        # varsayılan tırmanma hızı 2,5 m/s). Bir sensörün okuması bu kadar hızlı değiştiyse o sensör kendi başına
        # sıçramıştır; bunu söylemek için diğer sensörlerin uyuşması gerekmez. Üçten ikisi aynı anda bozulunca
        # (çoğunluk kuralı çalışmaz) iki suçluyu da bu kural verir. Dönüş: sensör, sıçramadığı bir sensöre göre
        # sıçramadan önceki farkına döner. Yavaş kaymada sıçrama yok: iki yavaş kayma birden yine "belli değil".
        deger = {'gps': g, 'baro': b, 'mesafe': m if mes_gecerli else nan}
        for k, v in deger.items():
            self._sh[k].append(v)
        for k in SENSOR_KENAR:
            h = self._sh[k]
            if k in self.sicrayan or len(h) <= SICRAMA_N or not (_gecerli(h[-1]) and _gecerli(h[0])):
                continue
            if abs(h[-1] - h[0]) > SICRAMA_M:
                ref = {o: h[0] - self._sh[o][0] for o in SENSOR_KENAR
                       if o != k and _gecerli(self._sh[o][0]) and o not in self.sicrayan}
                kref = {}
                for e in SENSOR_KENAR[k]:
                    hm = self._m1[e]
                    kref[e] = hm[-1 - SICRAMA_N - 3] if len(hm) > SICRAMA_N + 3 else nan
                self.sicrayan[k] = {'ref': ref, 'tepe': abs(h[-1] - h[0]), 'don': 0, 'kref': kref}
        for k in list(self.sicrayan):
            sk = self.sicrayan[k]
            temiz_o = [o for o in sk['ref'] if o not in self.sicrayan and _gecerli(deger[o]) and _gecerli(deger[k])]
            if not temiz_o:
                continue
            fark = max(abs((deger[k] - deger[o]) - sk['ref'][o]) for o in temiz_o)
            sk['tepe'] = max(sk['tepe'], fark)
            sk['don'] = sk['don'] + 1 if fark <= max(1.5, DONUS_ORAN * sk['tepe']) else 0
            if sk['don'] >= BIRAKMA_N:
                # döndü: dönüşün kendisi değişim kontrollerinde yeni bir değişim sayılmasın (tutmadaki gibi)
                del self.sicrayan[k]
                kenar = [e for e in SENSOR_KENAR[k] if _gecerli(sk['kref'].get(e, nan))]
                if kenar:
                    d0 = self.donus if (self.donus is not None and self.adim_no < self.donus['bitis']) else \
                        {'kenarlar': (), 'ref': {}, 'bant': {}}
                    self.donus = {'kenarlar': tuple(dict.fromkeys(tuple(d0['kenarlar']) + tuple(kenar))),
                                  'ref': {**d0['ref'], **{e: sk['kref'][e] for e in kenar}},
                                  'bant': {**d0['bant'], **{e: max(self.esik[(e, 'K1')], DONUS_ORAN * sk['tepe'])
                                                            for e in kenar}},
                                  'bitis': self.adim_no + DONUS_PENCERE_N}

        # 4) ham karar (köşe kuralı)
        bay = {e: any(_gecerli(F[(e, o)]) and F[(e, o)] > self.esik[(e, o)] for o in KONTROLLER) for e in KENARLAR}
        if self.donus is not None:
            if self.adim_no >= self.donus['bitis']:
                self.donus = None
            else:   # dönüşten sonra: bu kenarlarda değişim değil, sıçrama öncesi seviyeden uzaklık
                for e in self.donus['kenarlar']:
                    v = self._m1[e][-1]
                    bay[e] = _gecerli(v) and abs(v - self.donus['ref'][e]) > self.donus['bant'][e]
        gb, gm, bm = bay['gb'], bay['gm'], bay['bm']
        if gb and gm and not bm:
            k0 = 'gps'
        elif gb and bm and not gm:
            k0 = 'baro'
        elif gm and bm and not gb:
            k0 = 'mesafe'
        elif gb or gm or bm:
            k0 = 'belli_degil'
        elif mes_gecersiz:
            k0 = 'mesafe_gecersiz'
        else:
            k0 = 'normal'
        self._k0.append(k0)
        # sensör kararını 1/5/20 sn değişim kontrollerinden biri de destekliyor mu (yoksa sadece mutlak seviye)
        k_destek = k0 in SENSOR_KENAR and all(
            any(_gecerli(F[(e, o)]) and F[(e, o)] > self.esik[(e, o)] for o in ('K1', 'K5', 'K20')) for e in SENSOR_KENAR[k0])

        # 5) tutma
        karar = k0
        if self.tut is None:
            ani = k0 in SENSOR_KENAR and all(
                any(_gecerli(F[(e, o)]) and F[(e, o)] > self.esik[(e, o)] for o in ('K1', 'K5')) for e in SENSOR_KENAR[k0])
            if ani and len(self._k0) == 3 and all(k == k0 for k in self._k0):
                ref = {}
                for e in SENSOR_KENAR[k0]:
                    h = list(self._m1[e])
                    i = len(h) - 1
                    j = max(0, i - 2 - GERI_N)
                    seg = [v for v in h[j:i - 1] if _gecerli(v)]
                    ref[e] = seg[0] if seg else nan
                if all(_gecerli(v) for v in ref.values()) and all(
                        abs(self._m1[e][-1]) > abs(ref[e]) for e in SENSOR_KENAR[k0]):
                    self.tut, self.ref, self._birak_say, self._donus_say = k0, ref, 0, 0
                    self.tepe_sapma = {e: abs(self._m1[e][-1] - ref[e]) for e in SENSOR_KENAR[k0]}
                    self.donus = None
                    # sıçramanın yönü (kenar başına): tutma, kenar bu yönde uzak kaldıkça sürer
                    self.yon = {e: (1.0 if self._m1[e][-1] >= ref[e] else -1.0) for e in SENSOR_KENAR[k0]}
        else:
            m1s = [self._m1[e][-1] for e in SENSOR_KENAR[self.tut]]
            # hâlâ uzakta: iki kenar da sıçramadan önceki seviyeden, SIÇRAMA YÖNÜNDE, K1 eşiğinden fazla uzak.
            # Yön şartı olmazsa: yavaş kaymanın üstüne gelen bir sıçramadan sonra sensör doğru değere dönünce
            # (önceki seviyenin öbür tarafına geçince) "hâlâ uzak" sayılır ve alarm takılı kalır.
            uzak = all(_gecerli(v) for v in m1s) and all(
                (self._m1[e][-1] - self.ref[e]) * self.yon[e] > self.esik[(e, 'K1')] for e in SENSOR_KENAR[self.tut])
            for e in SENSOR_KENAR[self.tut]:
                if _gecerli(self._m1[e][-1]):
                    self.tepe_sapma[e] = max(self.tepe_sapma[e], abs(self._m1[e][-1] - self.ref[e]))
            bant = {e: max(self.esik[(e, 'K1')], DONUS_ORAN * self.tepe_sapma[e]) for e in SENSOR_KENAR[self.tut]}
            dondu = all(_gecerli(v) for v in m1s) and all(
                abs(self._m1[e][-1] - self.ref[e]) <= bant[e] for e in SENSOR_KENAR[self.tut])
            self._donus_say = self._donus_say + 1 if dondu else 0
            if self._donus_say >= BIRAKMA_N:
                # sensör sıçramadan önceki seviyesine döndü: dönüşün kendisi yeni bir değişim sayılmasın
                self.donus = {'kenarlar': SENSOR_KENAR[self.tut], 'ref': dict(self.ref), 'bant': bant,
                              'bitis': self.adim_no + DONUS_PENCERE_N}
                self.tut, self._donus_say = None, 0
                karar = 'normal'
            elif dondu:
                karar = self.tut
            elif k0 == self.tut or uzak:
                self._birak_say = 0
                karar = self.tut
            else:
                self._birak_say += 1
                if self._birak_say >= self.birakma_n:
                    self.tut = None
                else:
                    karar = self.tut

        # 5b) iki sensör birden: tam iki sensör sıçradıysa ve kenarlar bir fark gösteriyorsa ikisi de suçlu.
        # Çoğunluk kuralı bu durumda yanlış sonuç verebilir (iki sensör aynı yönde aynı kadar sıçrarsa üçüncüyü suçlar).
        if len(self.sicrayan) == 2 and (gb or gm or bm):
            karar = k0 = IKILI[frozenset(self.sicrayan)]
            self.tut = None

        # 6) alarm (gösterim): aynı karar 0,3 sn -> açılır; 3 sn normal -> kapanır
        onceki, say = self._ayni
        self._ayni = (karar, say + 1 if karar == onceki else 1)
        oranlar = {e: max((F[(e, o)] / self.esik[(e, o)] for o in KONTROLLER if _gecerli(F[(e, o)])), default=None)
                   for e in KENARLAR}
        if karar == 'normal':
            self._normal_say += 1
        else:
            self._normal_say = 0
        # zamansal kanıt: bu adımın sensör kararı (tutulan dahil) ham kararla aynı ve değişim kontrolüyle destekli
        kanit = karar if (karar in SENSOR_KENAR and k0 == karar and k_destek) else None
        if self.alarm is None:
            if karar != 'normal' and self._ayni[1] >= ALARM_N:
                self.alarm = {'karar': karar, 'seviye': None, 'bas_saat': saat, 'bas_adim': self.adim_no,
                              'ilk_karar': karar, 'kenarlar_asti': sorted(e for e in KENARLAR if bay[e]),
                              'tepe': {e: oranlar[e] for e in KENARLAR}, 'kararlar': [karar],
                              'kanit': set(), 'ilk_seviye': None, 'kirmizi_adim': None}
        else:
            a = self.alarm
            if karar != 'normal' and self._ayni[1] >= ALARM_N and karar != a['karar']:
                # sensör adı veren karar "belli değil"in, o da "mesafe ölçemiyor"un önüne geçer
                sira = {'gps': 3, 'baro': 3, 'mesafe': 3, 'gps+baro': 4, 'gps+mesafe': 4, 'baro+mesafe': 4,
                        'belli_degil': 2, 'mesafe_gecersiz': 1}
                if karar in SENSOR_KENAR and a['karar'] in IKILI.values() and len(self.sicrayan) < 2:
                    sira[karar] = 5            # ikiliden biri döndü, öteki sürüyor: tek sensör kararına iner
                if sira[karar] >= sira[a['karar']]:
                    a['karar'] = karar             # seviye aşağıda, kanıta göre belirlenir
                    if karar not in a['kararlar']:
                        a['kararlar'].append(karar)
            for e in KENARLAR:
                if bay[e] and e not in a['kenarlar_asti']:
                    a['kenarlar_asti'] = sorted(a['kenarlar_asti'] + [e])
                if oranlar[e] is not None and (a['tepe'][e] is None or oranlar[e] > a['tepe'][e]):
                    a['tepe'][e] = oranlar[e]
            if self._normal_say >= KAPANIS_N:
                self.alarm = None
        if self.alarm is not None:
            a = self.alarm
            if kanit is not None:
                a['kanit'].add(kanit)
            k = a['karar']
            if k in SENSOR_KENAR:
                # kırmızı: bu sensör için zamansal kanıt görüldü; bir kez kırmızı olan alarm sarıya inmez
                yeni = 'kirmizi' if (k in a['kanit'] or a['seviye'] == 'kirmizi') else 'sari'
            else:   # ikili kararlar doğrudan kırmızı: sıçrama kuralının kendisi zamansal kanıttır
                yeni = 'kirmizi' if a['seviye'] == 'kirmizi' else SEVIYE[k]
            if yeni == 'kirmizi' and a['kirmizi_adim'] is None:
                a['kirmizi_adim'] = self.adim_no
            a['seviye'] = yeni
            if a['ilk_seviye'] is None:
                a['ilk_seviye'] = yeni

        self.durum = {'hazir': True, 'sebep': None, 'karar': karar, 'ham_karar': k0, 'tutuluyor': self.tut,
                      'sicrayan': sorted(self.sicrayan),
                      'alarm': (dict(self.alarm, kanit=sorted(self.alarm['kanit']),
                                     sure_sn=round((self.adim_no - self.alarm['bas_adim']) * DT, 1))
                                if self.alarm else None),
                      'kenarlar': {e: (None if not _gecerli(x[e]) else round(x[e], 2)) for e in KENARLAR},
                      'oranlar': {e: (None if oranlar[e] is None else round(oranlar[e], 2)) for e in KENARLAR},
                      'asti': bay, 'k_destek': k_destek, 'havada': havada, 'mesafe_gecerli': mes_gecerli,
                      'yukseklik': {'gps': None if not _gecerli(g) else round(g, 2), 'baro': None if not _gecerli(b) else round(b, 2),
                                    'mesafe': None if not _gecerli(m) else round(m, 2)}}
        return self.durum


def yukseklik_aciklama(d):
    """Ekran ve olay raporu için metinler. d: YukseklikUcgeni.durum (alarm varken)."""
    a = d.get('alarm')
    if not a:
        return None
    k = a['karar']
    asti = ', '.join(KENAR_AD[e] for e in a['kenarlar_asti']) or '-'
    if k in SENSOR_KENAR:
        digerleri = [SENSOR_AD[s] for s in SENSOR_KENAR if s != k]
        cumle = (f"{SENSOR_AD[k][:1].upper()}{SENSOR_AD[k][1:]} diğer iki sensörden ayrıştı; {digerleri[0]} ile {digerleri[1]} "
                 f"birbiriyle uyuşuyor. Aşan kenarlar: {asti}.")
        if a['seviye'] == 'sari':
            cumle += (" Fark yavaş oluştu (1, 5 ve 20 sn'lik değişim kontrolleri eşiği aşmadı, sadece mutlak seviye); "
                      "sensörün kendi yavaş hatası da olabilir, yavaş bir saldırı da. Sarı uyarı; Telegram'a gönderilmez.")
    elif k in IKILI.values():
        a1, a2 = k.split('+')
        c = [x for x in SENSOR_KENAR if x not in (a1, a2)][0]
        cumle = (f"{SENSOR_AD[a1][:1].upper()}{SENSOR_AD[a1][1:]} ve {SENSOR_AD[a2]} yarım saniyede 3 m'den fazla "
                 f"sıçradı (bir drone bu kadar hızlı yükselip alçalamaz); {SENSOR_AD[c]} sıçramadı. Üç sensörden ikisi "
                 f"bozukken çoğunluk kuralı çalışmadığı için karar sıçrama kuralıyla verildi. Aşan kenarlar: {asti}.")
    elif k == 'belli_degil':
        cumle = (f"Yükseklik sensörleri arasında fark var ama hangisinin bozuk olduğu belli değil. "
                 f"Aşan kenarlar: {asti}.")
    else:
        cumle = 'Araç havada ama mesafe sensörü geçerli ölçüm vermiyor (0,5–40 m dışında ya da veri yok).'
    if d.get('tutuluyor'):
        cumle += ' Ani sıçramayla açıldı; sensör önceki seviyesine dönene kadar açık tutuluyor.'
    oran = ' · '.join(f"{KENAR_AD[e]} eşiğin {v:.1f} katı" for e, v in a['tepe'].items() if v is not None and v >= 1)
    baslik = SARI_BASLIK[k] if (k in SENSOR_KENAR and a['seviye'] == 'sari') else KARAR_BASLIK[k]
    return {'tur': 'yukseklik', 'karar': k, 'seviye': a['seviye'], 'baslik': baslik,
            'kisa': baslik, 'cumle': cumle, 'kenarlar_asti': a['kenarlar_asti'],
            'kenarlar_ad': [KENAR_AD[e] for e in a['kenarlar_asti']],
            'tepe_oran': oran, 'sure_sn': a['sure_sn'], 'ilk_karar': a['ilk_karar']}


def yukseklik_ozet(d):
    """Normal durumdaki kısa metin (log ve ekran çipi)."""
    if not d.get('hazir'):
        return f"kapalı ({d.get('sebep')})"
    a = d.get('alarm')
    if a:
        b = SARI_BASLIK[a['karar']] if (a['karar'] in SENSOR_KENAR and a['seviye'] == 'sari') else KARAR_BASLIK[a['karar']]
        return {'kirmizi': 'ALARM', 'sari': 'UYARI', 'bilgi': 'BİLGİ'}[a['seviye']] + f" ({b})"
    o = [v for v in d.get('oranlar', {}).values() if v is not None]
    return 'izleniyor' + (f" (en büyük fark eşiğin %{100 * max(o):.0f}'i)" if o else ' (pencereler doluyor)')
