"""
Canli kullanim icin sade Mahalanobis modeli. numpy/pandas GEREKTIRMEZ, sadece standart kutuphane.

Modeli model/mahalanobis_v1.json dosyasindan yukler ve tek bir olcum satirini puanlar:
  mesafe : olcumun "normal ucus bulutunun merkezine" uzakligi (Mahalanobis mesafesi)
  esik   : bu uzakliktan buyukse tuhaf sayilir
  alarm  : mesafe > esik
"""
import json
import math

# Ariza turu kurali (model DEGIL, elle yazilmis basit kural; simulatorun normal bataryasi icin).
# Normal batarya: voltaj = 12,6 - 0,01 x akim. Batarya arizasinda bu iliski bozulur.
# Motor arizasinda bozulmaz, sadece bir motorun PWM'i digerlerinden ayrilir.
BATARYA_BOS_V = 12.6          # akim cekilmiyorken voltaj
BATARYA_DIRENC_OHM = 0.01     # normal ic direnc: akim basina voltaj dusumu
BATARYA_ARTIK_ESIK_V = 0.05   # |olculen voltaj - beklenen voltaj| bundan buyukse batarya arizasi


class MahalanobisModeli:
    def __init__(self, veri):
        self.ozellikler = veri['ozellikler']          # sayilarin sirasi: bu sirayla verilmeli
        self.rejimler = veri['rejimler']
        self.mod_rejim = {}
        for ad, r in self.rejimler.items():
            for m in r['modlar']:
                self.mod_rejim[m] = ad

    @classmethod
    def yukle(cls, yol):
        with open(yol, encoding='utf-8') as f:
            return cls(json.load(f))

    def rejim(self, mod):
        """Ucus modundan hangi model kullanilacak? (hover / daire / yok)"""
        return self.mod_rejim.get(mod)

    def mesafe(self, rejim, x):
        r = self.rejimler[rejim]
        d = [xi - mi for xi, mi in zip(x, r['ortalama'])]
        P = r['ters_kovaryans']
        n = len(d)
        toplam = 0.0
        for i in range(n):
            satir = P[i]
            toplam += d[i] * sum(satir[j] * d[j] for j in range(n))
        return math.sqrt(max(toplam, 0.0))

    def degerlendir(self, mod, x):
        """(mesafe, esik, alarm) dondurur. Bu modda model yoksa ya da olcum eksikse None."""
        rj = self.rejim(mod)
        if rj is None:
            return None
        if any(v is None or (isinstance(v, float) and math.isnan(v)) for v in x):
            return None
        md = self.mesafe(rj, x)
        esik = self.rejimler[rj]['esik']
        return md, esik, md > esik

    def tur(self, mod, x):
        """
        Alarm veren olcumun ariza turu: 'batarya' ya da 'motor1'..'motor4'. Bu modda model yoksa None.
        x = degerlendir() ile ayni 6 sayi, ayni sirada (4 motor PWM, voltaj, akim).
          1) voltaj-akim iliskisi bozulduysa -> batarya
          2) bozulmadiysa -> CIFT KURALI:
             Quad X'te motor 1-2 ayni yonde, motor 3-4 ters yonde doner. Drone burnunu cevirirken
             (yaw) kontrolcu 1-2'yi birlikte, 3-4'u birlikte degistirir; cift icindeki iki motor esit kalir.
             Bir motor guc kaybedince kontrolcu sadece o motora daha fazla PWM verir: kendi ciftinden ayrilir.
             Bu yuzden: ici en cok ayrilan cifte bak, o ciftte PWM'i yuksek olan motor arizali.
             (Eski kural "normal ortalamadan en cok sapan motor" idi; manevra sirasinda iki motor birlikte
             saptigi icin %94 dogru cikti. Cift kurali kayitli uc ariza ucusunda %100 dogru: manevrali,
             hover ve daire. Olcum: analiz/model_egit.py --manevra-ariza.)
        """
        rj = self.rejim(mod)
        if rj is None:
            return None
        voltaj, akim = x[4], x[5]
        if abs(voltaj - (BATARYA_BOS_V - BATARYA_DIRENC_OHM * akim)) > BATARYA_ARTIK_ESIK_V:
            return 'batarya'
        fark12 = x[0] - x[1]       # motor 1 - motor 2
        fark34 = x[2] - x[3]       # motor 3 - motor 4
        if abs(fark12) >= abs(fark34):
            return 'motor1' if fark12 > 0 else 'motor2'
        return 'motor3' if fark34 > 0 else 'motor4'


class AnomaliDedektoru:
    """
    Canli kullanim: modeli bir "kapi" ile sarar.

    Model havada ogrendi: hover rejimi (v2) hover + manevrali ucus (kare, durup kalkma, yana ucus,
    yerinde donus, tirmanma), daire rejimi sabit daire ucusu. Yerde, kalkista, inista ve
    mod degisimlerinden sonraki ilk saniyelerde motor degerleri farkli olur; orada karar vermek
    yanlis alarm uretir. Bu yuzden karar sadece kapi acikken verilir:
      - motorlar calisiyor (armed)
      - irtifa en az MIN_IRTIFA_M (kalkis bitti)
      - ucus modu modelde taniniyor (v2: GUIDED/LOITER/AUTO/CIRCLE; liste model dosyasinda)
      - bu kosullar en az BEKLEME_SN saniyedir kesintisiz sagliyor (gecis anlari bitti)

    ONAY_SAYISI: model ust uste bu kadar karar (saniyede bir) sinirin ustunde derse alarm acilir.
    Ruzgarli ucusta ani esintiler 1 saniyelik yanlis alarmlar uretti (kayitta 49 tane, biri 2 sn, gerisi 1 sn).
    Ariza alarmlari ise ariza boyunca kesintisiz surdu. 3 ardisik karar kayitlardaki butun yanlis alarmlari
    sildi, 28 arizanin hepsi yine yakalandi, en fazla 3 sn gecikmeyle. Skor her saniye gosterilir;
    sadece alarm kararini bekletir. Olcum: 1 Hz kayitlarla (manevra + ruzgar ucuslari, 8 Aralik).
    """
    MIN_IRTIFA_M = 9.0
    BEKLEME_SN = 5.0
    ONAY_SAYISI = 3

    def __init__(self, model):
        self.model = model
        self.hazir_baslangic = None
        self.onceki_rejim = None
        self.ardisik = 0          # ust uste kac karar sinirin ustundeydi

    def karar(self, simdi, d):
        """
        simdi : zaman (saniye, geri sarmayan saat)
        d     : {'mod','armed','irtifa','m1'..'m4','voltaj','akim'} son bilinen degerler
        Donus : (sebep, mesafe, esik, alarm)
                sebep None ise karar verildi; degilse karar yok ve sebep yazili (mesafe/esik/alarm None).
                alarm: mesafe > esik ust uste ONAY_SAYISI kez olduysa True.
        """
        rj = self.model.rejim(d.get('mod'))
        kapi = None
        if not d.get('armed'):
            kapi = 'motorlar kapali'
        elif d.get('irtifa') is None or d['irtifa'] < self.MIN_IRTIFA_M:
            kapi = 'irtifa dusuk'
        elif rj is None:
            kapi = 'mod taninmiyor'

        if kapi is not None or rj != self.onceki_rejim:
            self.hazir_baslangic = None if kapi is not None else simdi
        self.onceki_rejim = rj if kapi is None else None

        if kapi is not None:
            self.ardisik = 0
            return kapi, None, None, None
        if simdi - self.hazir_baslangic < self.BEKLEME_SN:
            self.ardisik = 0
            return 'gecis bekleniyor', None, None, None

        x = [d['m1'], d['m2'], d['m3'], d['m4'], d['voltaj'], d['akim']]
        r = self.model.degerlendir(d['mod'], x)
        if r is None:
            return 'olcum eksik', None, None, None
        md, esik, ustunde = r
        self.ardisik = self.ardisik + 1 if ustunde else 0
        return None, md, esik, self.ardisik >= self.ONAY_SAYISI

    def tur(self, d):
        """Alarm anindaki ariza turu ('batarya' / 'motor1'..'motor4'). d: karar() ile ayni sozluk."""
        x = [d['m1'], d['m2'], d['m3'], d['m4'], d['voltaj'], d['akim']]
        return self.model.tur(d['mod'], x)