"""
GPS - kamera - ivmeolcer karsilastirmasi (canli). Olcumler: 9 Aralik ucuslari,
analiz/kamera_gps_karsilastir.py ve analiz/kamera_imu_karsilastir.py.

Uc kaynak drone'un yatay hizini soyler:
  GPS       : uydulardan; disaridan kandirilabilir.
  kamera    : asagi bakan optical flow kamerasi; akis x yerden yukseklik (mesafe sensoru) = hiz.
              Kameranin gordugu yere sahte desen konarak kandirilabilir.
  ivmeolcer : drone'un icinde; hizi degil hizin DEGISIMINI olcer, kendi toplami zamanla kayar.

Kontrol 1 (alarm): GPS hizi ile kamera hizinin farki 2, 10, 30, 60 sn'lik ortalamalarda.
Kontrol 2: GPS'in soyledigi hiz degisimi ivmeolcerle uyusuyor mu (2 ve 5 sn).
Kontrol 3: kameranin soyledigi hiz degisimi ivmeolcerle uyusuyor mu (3 sn).
Karar, Kontrol 1 alarm verince: 2 tutmuyor + 3 tutuyor -> GPS supheli; tersi -> kamera supheli;
ikisi de tutuyor ya da ikisi de tutmuyor -> belli degil (alarm yine verilir).

Hesap, kayit kodundaki (manevra_ucus.py) ile birebir ayni: her OPTICAL_FLOW mesajinda (10 Hz) bir adim;
ivmeolcer (RAW_IMU, 50 Hz) aracin saatiyle toplanir. Esikler = 1.5 x normal ucuslardaki en buyuk deger.
Bir adim gecersizse (yerden yukseklik < 2 m, kamera kalitesi 0, GPS sagliksiz, motorlar kapali)
butun pencereler sifirlanir: analizdeki "pencerede eksik olcum varsa karar yok" kuralinin aynisi.
"""
import math
from collections import deque

from spoof_tespit import govde_to_kd

# Kontrol 1: pencere (ornek, 10 Hz) -> esik (m/s). 9 Aralik sabah 4 ucus; ogleden sonraki 3 ucusta asilmadi.
GK_ESIK = {20: 0.76, 100: 0.44, 300: 0.29, 600: 0.14}
# Kontrol 2: 1 sn ortalama, 2 ve 5 sn'lik degisim -> esik (m/s). 9 Aralik ogleden sonra 3 ucus.
GI_ORT, GI_ESIK = 10, {20: 0.24, 50: 0.37}
# Kontrol 3: 3 sn ortalama, 3 sn degisim -> esik (m/s).
KI_ORT, KI_T, KI_ESIK = 30, 30, 0.80
# Olculen gecikmeler (ornek): kamera ivmeolcerden ~0.1 sn, GPS ~0.2 sn geride; kamera GPS'ten ~0.1 sn once.
MIN_MESAFE_M = 2.0
# 22 Aralık: düz uçuş testinde 7,5 m/s ve üstünde kameranın ölçtüğü hız GPS'ten %7-13 düşük kaldı (SITL optical flow
# yüksek hızda doymaya başlıyor); GPS–kamera kontrolü yanlış alarm verdi. 5 m/s'ye kadar uyum tam (%1). Kameranın
# ölçtüğü hız bu sınırın üstündeyse kontrol "izlenmiyor" der. Sınır kamera hızına bakar, GPS'e değil: saldırgan GPS
# hızını büyüterek kontrolü kapatamasın.
MAKS_KAMERA_HIZI = 6.0
GERI_BAKIS_SN = 60.0      # karar: alarmdan bu kadar onceye kadarki ivmeolcer bayraklarina da bakilir
KAPANIS_SN = 3.0          # alarm, fark bu kadar sure esigin altinda kalinca kapanir
PENCERE_AD = {20: '2 sn', 100: '10 sn', 300: '30 sn', 600: '60 sn'}
KARARLAR = ('gps', 'kamera', 'belirsiz')


class _Ortalama:
    """Son n degerin ortalamasi (kuzey, dogu). Dolmadan None."""
    def __init__(self, n):
        self.n, self.q, self.sk, self.sd = n, deque(), 0.0, 0.0

    def ekle(self, k, d):
        self.q.append((k, d))
        self.sk += k
        self.sd += d
        if len(self.q) > self.n:
            ok, od = self.q.popleft()
            self.sk -= ok
            self.sd -= od
        return (self.sk / self.n, self.sd / self.n) if len(self.q) == self.n else None

    def sifirla(self):
        self.q.clear()
        self.sk = self.sd = 0.0


class _Degisim:
    """Kaynak - ivmeolcer farkinin 'ort' ornek ortalamasi, T ornek oncesine gore ne kadar degisti (m/s)."""
    def __init__(self, ort, Tler):
        self.ort, self.Tler = _Ortalama(ort), Tler
        self.gecmis = deque(maxlen=max(Tler) + 1)

    def ekle(self, k, d):
        m = self.ort.ekle(k, d)
        if m is None:
            return {T: None for T in self.Tler}
        self.gecmis.append(m)
        sonuc = {}
        for T in self.Tler:
            if len(self.gecmis) > T:
                o = self.gecmis[-1 - T]
                sonuc[T] = math.hypot(m[0] - o[0], m[1] - o[1])
            else:
                sonuc[T] = None
        return sonuc

    def sifirla(self):
        self.ort.sifirla()
        self.gecmis.clear()


class KameraIzleyici:
    def __init__(self):
        self.mesafe_supheli_bitis = float('-inf')
        self.hizli_bitis = float('-inf')
        self.jam_bitis = float('-inf')
        self.ac_pencere = None     # alarm sürerken eşiği aşan EN KISA pencere (kapanış bu ve daha kısa pencerelere bakar)
        self.aci = None
        self.imu_vk = self.imu_vd = 0.0
        self.imu_t = None
        self.gps_v = None            # (kuzey, dogu) m/s
        self.gps_saglikli = False
        self.mesafe = None
        self.kamera_goruldu = False
        self.gk = {n: _Ortalama(n) for n in GK_ESIK}
        self.gi = _Degisim(GI_ORT, tuple(GI_ESIK))
        self.ki = _Degisim(KI_ORT, (KI_T,))
        self.onceki_kam = None       # bir onceki adimin kamera hizi (GPS ile hizalama)
        self.imu_gecmis = deque(maxlen=3)   # son 3 adimin ivmeolcer toplami (hizalama)
        self.son_gi = self.son_ki = None    # ivmeolcer bayraginin son goruldugu an (sn)
        self.alarm = False
        self.alarm_bas = None
        self.esik_alti_bas = None
        self.tepe = None             # alarm boyunca en buyuk (oran, fark, pencere)
        self.durum = {'izleniyor': False, 'sebep': 'kamera mesajı yok', 'alarm': False, 'karar': None}

    # --- mesajlar ---------------------------------------------------------------------
    def attitude(self, roll, pitch, yaw):
        self.aci = (roll, pitch, yaw)

    def raw_imu(self, xacc, yacc, zacc, time_usec):
        if self.aci is None or not time_usec:
            return
        t = time_usec / 1e6
        if self.imu_t is not None and 0 < t - self.imu_t < 0.1:
            an, ae = govde_to_kd(xacc, yacc, zacc, *self.aci)
            self.imu_vk += an * (t - self.imu_t)
            self.imu_vd += ae * (t - self.imu_t)
        self.imu_t = t

    def gps(self, vel_cms, cog_cdeg, saglikli):
        self.gps_saglikli = saglikli
        if vel_cms == 65535 or cog_cdeg == 65535:
            return
        v, rota = vel_cms / 100.0, math.radians(cog_cdeg / 100.0)
        self.gps_v = (v * math.cos(rota), v * math.sin(rota))

    def mesafe_sensoru(self, cm):
        self.mesafe = cm / 100.0

    def jamming(self, simdi):
        """GPS jamming alarmı sürerken exporter çağırır: GPS hızı güvenilmez, kontrol durur (5 sn daha).
        23 Aralık: önceden jamming sırasında uydu sayısı 3 ile 10 arasında gidip geldikçe kontrol her saniye
        "başladı / durdu" diyordu (kanıt zinciri doluyordu)."""
        self.jam_bitis = simdi + 5.0

    def mesafe_supheli(self, simdi):
        """Yükseklik üçgeni mesafe sensörünü şüpheli bulduğunda exporter çağırır. Kamera hızı = optik akış x mesafe
        sensörü yüksekliği; mesafe yanlışsa kamera hızı da yanlıştır. 23 Aralık: önceden bu durumda kamera kontrolü
        "kamera şüpheli" yanlış alarmları veriyor (toplu testte 4) ya da 6 m/s sınırında izleniyor/izlenmiyor arasında
        gidip geliyordu. Şimdi üçgenin alarmı sürdükçe ve 5 sn daha "izlenmiyor" der."""
        self.mesafe_supheli_bitis = simdi + 5.0

    # --- bir adim (her OPTICAL_FLOW mesajinda) -----------------------------------------
    def akis(self, simdi, comp_x, comp_y, kalite, armed):
        """simdi: saniye (geri sarmayan saat). Doner: self.durum."""
        self.kamera_goruldu = True
        sebep = None
        if not armed:
            sebep = 'motorlar kapalı'
        elif self.mesafe is None or self.mesafe < MIN_MESAFE_M:
            sebep = f'yerden yükseklik {MIN_MESAFE_M:g} m altında'
        elif not kalite:
            sebep = 'kamera görüntü kalitesi 0'
        elif not self.gps_saglikli or self.gps_v is None:
            sebep = 'GPS sağlıksız'
        elif self.aci is None or self.imu_t is None:
            sebep = 'ivmeölçer verisi yok'
        elif simdi < self.jam_bitis:
            sebep = 'GPS jamming şüphesi (GPS hızı güvenilmez)'
        elif simdi < self.mesafe_supheli_bitis:
            sebep = 'mesafe sensörü şüpheli (kamera hızı mesafe sensöründen hesaplanıyor)'
        elif math.hypot(comp_x, comp_y) * self.mesafe > MAKS_KAMERA_HIZI or simdi < self.hizli_bitis:
            # sınırın üstüne her çıkışta 3 sn daha izlenmez: sınır civarında açılıp kapanıp durmasın
            if math.hypot(comp_x, comp_y) * self.mesafe > MAKS_KAMERA_HIZI:
                self.hizli_bitis = simdi + 3.0
            sebep = f'hız kameranın ölçüm aralığının üstünde (>{MAKS_KAMERA_HIZI:g} m/s)'
        if sebep is not None:
            self._sifirla()
            if self.alarm:
                self._alarm_kapat()
            self.durum = {'izleniyor': False, 'sebep': sebep, 'alarm': False, 'karar': None}
            return self.durum

        roll, pitch, yaw = self.aci
        ileri, sag = comp_y * self.mesafe, -comp_x * self.mesafe
        kam = (ileri * math.cos(yaw) - sag * math.sin(yaw), ileri * math.sin(yaw) + sag * math.cos(yaw))
        imu = (self.imu_vk, self.imu_vd)
        self.imu_gecmis.append(imu)
        gps = self.gps_v

        # Kontrol 1: kamera(i-1) - GPS(i)
        farklar = {}
        if self.onceki_kam is not None:
            for n, o in self.gk.items():
                m = o.ekle(self.onceki_kam[0] - gps[0], self.onceki_kam[1] - gps[1])
                farklar[n] = None if m is None else math.hypot(*m)
        self.onceki_kam = kam
        # Kontrol 2: GPS(i) - ivmeolcer(i-2);  Kontrol 3: kamera(i) - ivmeolcer(i-1)
        gi = {T: None for T in GI_ESIK}
        ki = None
        if len(self.imu_gecmis) >= 3:
            i2 = self.imu_gecmis[-3]
            gi = self.gi.ekle(gps[0] - i2[0], gps[1] - i2[1])
        if len(self.imu_gecmis) >= 2:
            i1 = self.imu_gecmis[-2]
            ki = self.ki.ekle(kam[0] - i1[0], kam[1] - i1[1])[KI_T]

        gi_bayrak = any(v is not None and v > GI_ESIK[T] for T, v in gi.items())
        ki_bayrak = ki is not None and ki > KI_ESIK
        if gi_bayrak:
            self.son_gi = simdi
        if ki_bayrak:
            self.son_ki = simdi

        asan = [(farklar[n] / e, farklar[n], n) for n, e in GK_ESIK.items()
                if farklar.get(n) is not None and farklar[n] > e]
        if asan and not self.alarm:
            self.alarm, self.alarm_bas, self.tepe, self.ac_pencere = True, simdi, None, min(n for _, _, n in asan)
        if self.alarm:
            if asan:
                self.ac_pencere = min(self.ac_pencere, min(n for _, _, n in asan))
                en = max(asan)
                if self.tepe is None or en[0] > self.tepe[0]:
                    self.tepe = en
            # Kapanış (23 Aralık): alarmı açan pencere ve ondan KISA pencereler eşiğin altına inince. Uzun pencereler
            # (30/60 sn ortalama) bitmiş saldırıyı da içinde taşır; eskiden 1 m/s'lik tutarlı kayma bittikten sonra
            # alarm 60 sn'yi aşkın sürüyordu. Yavaş bir saldırıyı 60 sn pencere açtıysa kapanış yine 60 sn'ye bakar.
            if any(n <= self.ac_pencere for _, _, n in asan):
                self.esik_alti_bas = None
            elif self.esik_alti_bas is None:
                self.esik_alti_bas = simdi
            elif simdi - self.esik_alti_bas >= KAPANIS_SN:
                self._alarm_kapat()
                for n, o in self.gk.items():   # uzun pencereler bitmiş saldırının izini taşıyor: yeniden dolsunlar
                    if any(farklar.get(m) is not None and farklar[m] > GK_ESIK[m] for m in GK_ESIK if m >= n):
                        o.sifirla()

        karar = None
        if self.alarm:
            sinir = self.alarm_bas - GERI_BAKIS_SN
            g = self.son_gi is not None and self.son_gi >= sinir
            c = self.son_ki is not None and self.son_ki >= sinir
            karar = 'gps' if (g and not c) else 'kamera' if (c and not g) else 'belirsiz'

        # Grafana/ekran icin: her pencerede fark / esik orani (en buyugu)
        oranlar = {n: (farklar[n] / e if farklar.get(n) is not None else None) for n, e in GK_ESIK.items()}
        self.durum = {
            'izleniyor': True, 'sebep': None, 'alarm': self.alarm, 'karar': karar,
            'farklar': farklar, 'oranlar': oranlar,
            'gi': gi, 'gi_bayrak': gi_bayrak, 'ki': ki, 'ki_bayrak': ki_bayrak,
            'kamera_hiz': kam, 'gps_hiz': gps,
            'tepe': self.tepe, 'alarm_sn': (simdi - self.alarm_bas) if self.alarm else None,
            'gi_goruldu': self.alarm and self.son_gi is not None and self.son_gi >= self.alarm_bas - GERI_BAKIS_SN,
            'ki_goruldu': self.alarm and self.son_ki is not None and self.son_ki >= self.alarm_bas - GERI_BAKIS_SN,
        }
        return self.durum

    def _alarm_kapat(self):
        self.alarm, self.alarm_bas, self.esik_alti_bas, self.tepe, self.ac_pencere = False, None, None, None, None

    def _sifirla(self):
        for o in self.gk.values():
            o.sifirla()
        self.gi.sifirla()
        self.ki.sifirla()
        self.onceki_kam = None
        self.imu_gecmis.clear()


# --- operator ekrani ---------------------------------------------------------------------
def _tr(x, b):
    return f'{x:.{b}f}'.replace('.', ',')


BILGI_NOTU = ('Bilgi (ölçüm sonucu değil): GPS saldırısı uzaktan yapılabilir; kamera saldırısı '
              'kameranın gördüğü yerde bir düzenek ister.')


def kamera_aciklama(d):
    """Ekran icin metin (aciklama.jamming_aciklama ile ayni yapi). d: KameraIzleyici.durum (alarm varken)."""
    karar = d.get('karar') or 'belirsiz'
    tepe = d.get('tepe') or (0.0, 0.0, 20)
    _, fark, n = tepe
    gi_metin = 'uyuşmuyor' if d.get('gi_goruldu') else 'uyuşuyor'
    ki_metin = 'uyuşmuyor' if d.get('ki_goruldu') else 'uyuşuyor'
    ortak = (f"GPS hızı ile kamera hızı {PENCERE_AD[n]}'lik ortalamada {_tr(fark, 2)} m/s ayrıştı "
             f"(sınır {_tr(GK_ESIK[n], 2)}). ")
    if karar == 'gps':
        baslik = 'GPS şüpheli: GPS hızı kamerayla uyuşmuyor'
        cumle = ortak + "GPS'in söylediği hız değişimini ivmeölçer görmedi; kamera ivmeölçerle uyuşuyor."
        kisa = "GPS hızı kamera ve ivmeölçerle çelişiyor"
        oneri = {'metin': 'GPS hızına ve konumuna güvenme.',
                 'alt': 'GPS ile kamera yeniden uyuşunca alarm kalkar.'}
        anons = 'GPS şüpheli. GPS hızı kamerayla uyuşmuyor.'
    elif karar == 'kamera':
        baslik = 'Kamera şüpheli: kamera hızı GPS ile uyuşmuyor'
        cumle = ortak + "Kameranın söylediği hız değişimini ivmeölçer görmedi; GPS ivmeölçerle uyuşuyor."
        kisa = 'Kamera hızı GPS ve ivmeölçerle çelişiyor'
        oneri = {'metin': 'Kamera hız ölçümüne güvenme.',
                 'alt': 'GPS ile kamera yeniden uyuşunca alarm kalkar.'}
        anons = 'Kamera şüpheli. Kamera hızı GPS ile uyuşmuyor.'
    else:
        baslik = 'GPS ile kamera uyuşmuyor (kaynak belli değil)'
        cumle = (ortak + "İvmeölçer hangisinin yanlış olduğunu ayırt edemedi (yavaş değişimleri kendi kaymasından "
                 "ayıramaz). " + BILGI_NOTU)
        kisa = 'GPS ve kamera hızı çelişiyor'
        oneri = {'metin': 'GPS ve kamera çelişiyor; ikisine de tek başına güvenme.',
                 'alt': 'GPS ile kamera yeniden uyuşunca alarm kalkar.'}
        anons = 'GPS ile kamera uyuşmuyor. Kaynak belli değil.'
    return {'tur': 'gps_kamera', 'karar': karar, 'baslik': baslik, 'cumle': cumle, 'kisa': kisa,
            'oneri': oneri, 'anons': anons,
            'cipler': [['GPS–KAMERA FARKI', f"{_tr(fark, 2)} m/s ({PENCERE_AD[n]}, sınır {_tr(GK_ESIK[n], 2)})"],
                       ['GPS–İVMEÖLÇER', gi_metin],
                       ['KAMERA–İVMEÖLÇER', ki_metin],
                       ['KARAR', {'gps': 'GPS şüpheli', 'kamera': 'Kamera şüpheli',
                                  'belirsiz': 'belli değil'}[karar]]]}


KARAR_KISA = {'gps': 'GPS şüpheli', 'kamera': 'kamera şüpheli', 'belirsiz': 'kaynak belli değil'}


def gps_birlesik(kalman, kalman_kalan, kayik_m, kamera_d, bolum, yuk=None, yuk_ozet=None):
    """Ekrandaki tek GPS alarmı: Kalman (spoof_tespit) ve GPS-kamera kontrolü aynı şeridi paylaşır.
    Sadece GÖSTERİM: iki kontrolün hesabı ve kararı değişmez; Telegram kuralları ayrı ayrı çalışır.

    kalman      : spoof_tespit.spoofing_aciklama() sözlüğü (Kalman alarmı açıksa) ya da None
    kalman_kalan: Kalman alarmının yeni belirti olmazsa kapanmasına kalan sn, ya da None
    kayik_m     : Kalman'ın sarı uyarısı (geri alınmamış GPS kayması, m) ya da None
    kamera_d    : KameraIzleyici.durum
    bolum       : {'bas': sn, 'kal': bool, 'kam': bool, 'yuk': bool} bu GPS alarmı boyunca hangi kontrollerin
                  açıldığı (exporter tutar); süre ilk açılandan sayılır.
    yuk         : yükseklik üçgeni "GPS yüksekliği şüpheli" diyorsa yukseklik_tespit.yukseklik_aciklama(), yoksa None
    yuk_ozet    : yükseklik üçgeninin kısa durumu (yukseklik_ozet), alarm yokken satırda gösterilir
    Başlık: Kalman açıksa ya da kamera kontrolü "GPS şüpheli" diyorsa hep "GPS şüpheli" (biri kapanıp
    diğeri sürünce başlık değişmesin). Sadece kamera kontrolü açık ve kararı başka ise onun başlığı."""
    kam_on = bool(kamera_d.get('alarm'))
    kam = kamera_aciklama(kamera_d) if kam_on else None
    karar = kamera_d.get('karar') if kam_on else None
    # her kontrolün o anki durumu (operatör ikisini ayrı satırda görür)
    # 22 Aralık: satırlar neyi ölçtüklerini söyler; normal sonuç da bir bulgu olarak yazılır (dışarıdan bakan
    # biri "üçgen normal" ile "Kalman alarm"ı çelişki sanmasın: biri yüksekliğe, diğeri konuma bakıyor)
    kal_yuk = kalman is not None and 'yükseklik' in kalman['baslik']
    yuk_saglam = (yuk is None and bool(yuk_ozet) and yuk_ozet.startswith('izleniyor'))
    if kalman is not None:
        k_durum = 'alarm: ' + kalman['kisa']          # ör. "GPS konumu sıçradı", "GPS yüksekliği barometreyle çelişiyor"
        if kalman_kalan is not None:
            k_durum += f", yeni belirti olmazsa {kalman_kalan:.0f} sn sonra kapanır"
    elif kayik_m is not None:
        k_durum = f"kırmızı kapandı; dikkat: GPS konumu doğrulanamıyor ({_tr(kayik_m, 0)} m sıçrama beklenen yere dönmedi)"
    elif bolum.get('kal'):
        k_durum = 'kapandı (yeni belirti görmedi)'
    else:
        k_durum = 'GPS konumu, hızı ve yüksekliği ivmeölçerle tutarlı'
    if kam_on:
        c_durum = 'alarm: GPS hızı kamera ile uyuşmuyor (' + KARAR_KISA[karar] + ')'
    elif not kamera_d.get('izleniyor'):
        c_durum = f"kapalı ({kamera_d.get('sebep')})"
    elif bolum.get('kam'):
        c_durum = 'kapandı (GPS ile kamera yeniden uyuşuyor)'
    else:
        c_durum = 'GPS hızı kamera ile uyuşuyor' + (' (bu kontrol hızı karşılaştırır; konumdaki sıçrama ya da kaymayı '
                                                    'görmez)' if (kalman is not None and not kal_yuk) else '')
    if yuk is not None:
        y_durum = 'alarm: ' + (yuk.get('baslik') or 'GPS yüksekliği şüpheli').lower().replace('gps', 'GPS')
    elif yuk_ozet and yuk_ozet.startswith(('ALARM', 'UYARI', 'BİLGİ')):
        # üçgen başka bir sensörü gösteriyor (barometre / mesafe) ya da sarı: "normal" yazılmaz (21 Aralık düzeltmesi)
        seviye, _, ad = yuk_ozet.partition(' (')
        y_durum = {'ALARM': 'alarm', 'UYARI': 'sarı uyarı', 'BİLGİ': 'bilgi'}[seviye] + ': ' + ad.rstrip(')').lower()
    elif bolum.get('yuk'):
        y_durum = ('kapandı: GPS yüksekliği yeniden uyuşuyor; olay Kalman kapanınca biter' if kal_yuk
                   else 'kapandı (sensörler yeniden uyuşuyor)')
    elif yuk_ozet and yuk_ozet.startswith('kapalı'):
        y_durum = yuk_ozet
    else:
        y_durum = 'yükseklik sağlam: GPS, barometre ve mesafe sensörü uyuşuyor'
    kontroller = [['KALMAN', k_durum], ['KAMERA KONTROLÜ', c_durum], ['YÜKSEKLİK ÜÇGENİ', y_durum]]
    # alarmda olan kontrol(ler) önce (ekranda ilk çip vurgulu gösterilir)
    kontroller.sort(key=lambda r: not r[1].startswith('alarm'))

    gps_basligi = kalman is not None or karar == 'gps' or yuk is not None
    if gps_basligi and kalman is None and not kam_on:
        # sadece yükseklik üçgeni alarmda
        sozluk = {'tur': 'yukseklik', 'baslik': 'GPS şüpheli · yükseklik', 'cumle': yuk['cumle'], 'kisa': yuk['kisa'],
                  'oneri': {'et': 'NOT', 'metin': 'Barometre ile mesafe sensörü birbiriyle uyuşuyor.',
                            'alt': 'ArduPilot yüksekliği barometreden alıyor (EK3_SRC1_POSZ = 1). '
                                   'Üç sensör yeniden uyuşunca alarm kalkar.'},
                  'anons': 'GPS şüpheli. GPS yüksekliği diğer iki sensörle uyuşmuyor.'}
    elif gps_basligi:
        yatay = (kalman is not None and not kal_yuk) or karar == 'gps'
        dikey = kal_yuk or yuk is not None
        alt_baslik = ' · konum ve yükseklik' if (yatay and dikey) else ' · yükseklik' if dikey else ' · yatay konum'
        if kalman is not None and kam_on:
            cumle = f"İki kontrol de alarmda. Kalman: {kalman['kisa']}. Kamera kontrolü: {kam['cumle']}"
        elif kalman is not None:
            cumle = kalman['cumle']
        else:
            cumle = kam['cumle'] + (' Kalman alarmı kapandı (yeni belirti görmedi); kamera kontrolü GPS\'i hâlâ '
                                    'şüpheli buluyor.' if bolum.get('kal') else '')
        celiski = karar == 'kamera'      # Kalman GPS diyor, kamera kontrolü kamerayı şüpheli buluyor (seyrek)
        sozluk = {'tur': 'spoofing' if kalman is not None else 'gps_kamera',
                  'baslik': 'GPS şüpheli (kamera kontrolü çelişiyor)' if celiski else 'GPS şüpheli' + alt_baslik,
                  'cumle': cumle,
                  'kisa': (kalman or kam)['kisa'],
                  'oneri': ({'metin': 'GPS ve kamera çelişiyor; ikisine de tek başına güvenme.',
                             'alt': 'İki kontrol de normale dönünce alarm kalkar.'} if celiski else
                            {'metin': ('GPS yüksekliğine güvenme; yatay konum tutarlı.' if not yatay else
                                       'GPS konumuna ve yüksekliğine güvenme.' if dikey else
                                       'GPS ' + ('konumuna ve hızına' if (karar == 'gps' or 'hızı' in (kalman or {}).get('kisa', ''))
                                                 else 'konumuna') + ' güvenme'
                                       + ('; GPS yüksekliği sağlam.' if yuk_saglam else '.')),
                             'alt': 'Kontroller normale dönünce alarm kalkar.'}),
                  'anons': 'GPS şüpheli. GPS hızına ve konumuna güvenme.'}
    else:
        sozluk = dict(kam)
    # çipler: önce iki kontrolün durumu, sonra açık olan kontrol(ler)in kanıtı
    ek = (kalman['cipler'] if kalman is not None else []) + (kam['cipler'] if kam_on else []) + (
        [['AŞAN KENARLAR', ', '.join(yuk['kenarlar_ad'])]] if yuk is not None else [])
    sozluk['cipler'] = kontroller + ek
    sozluk['kontroller'] = kontroller
    sozluk['karar'] = karar
    return sozluk


def kamera_ozet(d, goruldu=True):
    """Ekranin normal durumundaki kucuk cip ve log satiri icin kisa metin."""
    if not goruldu:
        return 'kamera yok (OPTIK=1 değil mi?)'
    if not d.get('izleniyor'):
        return f"kapalı ({d.get('sebep')})"
    if d.get('alarm'):
        return 'ALARM (' + {'gps': 'GPS şüpheli', 'kamera': 'kamera şüpheli', 'belirsiz': 'belli değil'}[d['karar']] + ')'
    o = [v for v in d.get('oranlar', {}).values() if v is not None]
    return 'izleniyor' + (f" (en büyük fark eşiğin %{100 * max(o):.0f}'i)" if o else ' (pencereler doluyor)')
