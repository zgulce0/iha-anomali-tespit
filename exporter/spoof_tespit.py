"""
GPS spoofing tespiti: kendi Kalman filtremiz (dogrusal, 6 durumlu) + NIS (chi-kare) testleri.

Bu dosya hem canli sistemde (exporter.py) hem cevrimdisi analizde (analiz/spoof_analiz.py)
kullanilir; iki yerde ayni kod calisir.

Not: Bu bir EKF degil, duz (dogrusal) Kalman filtresi. Model dogrusal oldugu icin "genisletilmis"
surume gerek yok: IMU ivmesi govde ekseninden kuzey/dogu eksenine filtreden ONCE cevrilir.
ArduPilot'un kendi filtresi ise EKF'dir (EKF3).

Durum x = [kuzey, dogu, v_kuzey, v_dogu, b_kuzey, b_dogu]  (metre, m/s, metre)
  b: GPS'in kendi konum hatasi. Gercek bir GPS alicisi birkac metre YAVASCA gezinir (NEO-M8N
     veri sayfasi: 2,0-2,5 m CEP). Bu hata ayri bir durum olarak modellenir (birinci derece
     Gauss-Markov: std SIG_B, zaman sabiti TAU_B). Boylece filtre bu dogal gezinmeyi saldiri sanmaz.
  Tahmin   : IMU ivmesi ile konum/hiz; b yavasca sifira doner.
  Duzeltme : once GPS hizi (olcum = v), sonra GPS konumu (olcum = konum + b).
Yenilik nu = olcum - tahmin,  S = H P H' + R,  NIS = nu' S^-1 nu  (2 serbestlik derecesi).

Uc test (herhangi biri alarm acar, alarm kilit_sn saniye acik kalir):
  hiz   : GPS HIZ yeniligi NIS_v > ESIK_V, TEK olcum. GPS hizi bir anda degisip ivmeolcer
          bunu gormezse yakalar (konum ve hizi birlikte kaydiran saldiri).
          Eskiden "13,82, art arda 2 olcum" idi. Daire ucusunda filtre yeni hiza ilk olcumde buyuk olcude
          uydugu icin ikinci olcum sinirin altina dusuyor, 0,5 m/s tutarli kayma %22'de kaliyordu; tek olcum
          kuraliyla %97 (analiz/spoof_roc.py, Aralik 2026). Tek olcumun motor arizasi sarsintisiyla yanlis
          alarm acip acmadigi ayrica olculdu (spoof_testi.py --ariza, 24 ariza, analiz/ariza_spoof.py):
          hic alarm yok, en yuksek hiz NIS 1,9.
  anlik : GPS KONUM yeniligi NIS > 9.21, art arda 3 olcum. Ani sicrama.
  yavas : kestirilen GPS hatasi b, alicinin kendi hatasi icin beklenenden buyuk:
          |b|^2 / SIG_B^2 > ESIK_B  (|b| > ~7 m). Yavas kayma b'de birikir.

Geri alinmamis sicrama (SARI uyari, alarm degil; Aralik 2026):
  Filtre buyuk bir sicramadan 0,8 sn sonra kendini yeni konuma gore sifirlar. Eskiden sicramayi bununla
  "unutuyordu": GPS 10 m kayik KALSA bile alarm 30 sn sonra kapaniyor, ekran "normal" diyordu
  (spoof_demo.py secenek 7). Simdi: kirmizi alarm KAPALIYKEN gelen ve ani sicrama olarak siniflanan bir
  sicrama, filtre sifirlanirken NOT edilir (sicramadan onceki konum + b + hiz x sure = "GPS nerede
  olmaliydi"; GPS'in yeni yeriyle farki). Not tutulurken gelen sonraki sicramalar nota eklenir
  (5 m + 5 m parcali sicrama 10 m olur). |not| > SAPMA_SINIRI (~7,3 m) iken SARI uyari: "GPS sicramasi geri
  alinmadi". Uyari, GPS geri donunce (ters sicrama notu sinirin altina indirir) ya da izleme kesilince
  (inis) kalkar. Konumun geri donusunde kirmizi alarm YINE acilir (bilerek): bir sicramanin "donus" mu yoksa
  eski bir notu tesadufen sifirlayan yeni bir saldiri mi oldugu ayirt edilemez (bkz. asagidaki hiz notu).
  Kirmizi alarmi hiz testi ya da yavas kayma actiysa not TUTULMAZ, ve o alarm surerken gelen sicramalar
  acik bir nota da EKLENMEZ: tutarli/yavas kaymada filtrenin kendi konumu da saldiriyla kayar; saldiri bitince
  GPS'in geri donusu sicrama gibi gorunur (ilk surumde not bu donuslerle 491 m'ye buyudu: analiz/sari_iz.py,
  29 Kasim daire ucusu, 8 Aralik 2026). Kirmizi alarm kapanirken not sinirin altindaysa (ornek: 5 m sicrayip
  geri donen GPS'ten kalan 0,6 m) not silinir.
  HIZ NOTU (8 Aralik 2026): tutarli kaymada hiz testi yalniz ilk olcumde tetiklenir, filtre GPS'in yeni hizina
  uyar ve kirmizi alarm 30 sn sonra kapanir, saldiri surse bile (spoof_demo.py secenek 8 ile goruldu: 0,5 m/s,
  60 sn; son 29 sn ekran "normal", ArduPilot araci 30 m surukledi). Simdi hiz testi tetiklendiginde GPS hizindaki
  aciklanamayan degisim (olcum - IMU tahmini) not edilir ve not, gecen sure ile carpilip kaymaya eklenir:
  "GPS kayiyor, simdiye kadar ~x m". GPS hizi geri donunce (ters hiz sicramasi notu sifirlar) o hiz sicramasi
  kirmizi alarm acmaz; konumun geri donusu da birikmis kaymayi sifirlar. Hiz geri donup konum kayik kalirsa
  not sicrama notu gibi surer.
  BILINEN SINIR: Yakalanamayan bir kaymadan (ornegin 0,2 m/s tutarli) sonra GPS'in dogruya donusu, ivmeolcer
  icin "GPS sicradi ve kaldi" ile AYNI gorunur (ikinci bir konum kaynagi olmadan ayirt edilemez). Bu durumda
  sari uyari inise kadar kalir; metni iki ihtimali de soyler. Optical flow bunu ayirt edecek.

Esikler ve neden:
  9.21  : chi-kare (2 sd) %99. Art arda 3 olcum sarti tek olcumluk gurultuyu eler.
  ESIK_V: chi-kare (2 sd), olasilik 1e-6 = 27.63, tek olcum: olcum basina yanlis alarm olasiligi
          ~1e-6 (eski kuraldaki %0,1 x %0,1 ile ayni; filtre kalibreyse; 5 Hz'de saatte ~0,02).
  ESIK_B: chi-kare (2 sd) %99.99 = 18.42.

Yukseklik (irtifa) spoofing'i: IrtifaDedektor (asagida). GPS'in bildirdigi yukseklik, barometre ve IMU'nun
dikey ivmesiyle karsilastirilir. Ayni yontemin dikey hali: durum [h, v_yukari, b_z], olcumler barometre (h)
ve GPS yuksekligi (h + b_z). b_z, GPS ile barometrenin yavas gezinen yukseklik farki.
  anlik : GPS yukseklik yeniligi NIS_z > 6.63 (chi-kare 1 sd %99), art arda 3 olcum.
  yavas : |b_z|^2 / SIG_BZ^2 > 15.14 (chi-kare 1 sd %99.99), yani |b_z| > ~11.7 m.

Kalibrasyon (analiz/spoof_kalibrasyon.py): simulatorun GPS'i hatasizdir, bu yuzden kayitli ucuslara
gercekci GPS hatasi (NEO-M8N: 2,0 m CEP -> eksen basina ~1,7 m, yavas gezinme; hiz 0,05 m/s)
eklenerek denendi. Normal ucusta hiz NIS ortalamasi ~2,05 (teori: 2) cikti, yani hiz testi
chi-kare varsayimina uyuyor. Gezinmenin hizi (zaman sabiti) bilinmiyor; 30, 100 ve 300 sn denendi.
Onceki surum (4 durum, pencere ortalamasi + CUSUM) hatasiz GPS'te cok hizliydi ama gercekci GPS
hatasiyla saatte 40-70 yanlis alarm verdi; bu yuzden degistirildi.
"""
import math
import time
from collections import deque

import numpy as np

G = 9.80665
M_DERECE = 111320.0          # 1 derece enlem ~ 111.32 km
CHI2_99_2SD = 9.21
ESIK_V = 27.63              # eski kural: 13.82, art arda 2 olcum (ayni 1e-6)
SIG_A_SEYREK = 1.0           # iki GPS olcumu arasinda ivme ornegi azsa tahmin bu kadar belirsiz sayilir (m/s2)
ESIK_B = 18.42
V_DONUS = 0.15             # m/s: hiz notu + yeni hiz sicramasi bundan kucukse GPS hizi geri donmus sayilir (secim)
HIZ_OLAYI_SN = 2.0         # sn: hiz testinin ardisik tetiklemeleri bu araliktan yakinsa ayni olay sayilir (secim)
# Yukseklik testi (1 serbestlik derecesi)
CHI2_99_1SD = 6.63
ESIK_BZ = 15.14
# GPS'in dikey hatasi yatayindan buyuktur (uydular hep ustte). NEO-M8N veri sayfasi dikey dogruluk vermiyor;
# yaygin kabul dikeyin yatayin ~1,5-2 kati oldugu (eksen basina 1,7 m -> ~3 m). Barometrenin yavas kaymasi da
# bu farkin icinde. Varsayimdir; analiz/spoof_roc.py bunu farkli degerlerle dener.
SIG_BZ = 3.0


DR_TAU_SN = 60.0         # donus olcusu (dr): olay yokken filtre konumuna bu zaman sabitiyle yaklasir
DR_MIN_M = 3.0           # GPS bu konumdan en az bu kadar uzakken gelen sicrama "donus" olabilir
DONUS_KILIT_SN = 5.0     # GPS saldiridan onceki yerine donunce alarm bu kadar sonra kapanir (yeni belirti olmazsa)
DONUS_ORAN = 0.3         # yukseklik donusu: GPS-barometre farki sicramadan onceki farkin bu oranina indi
DONUS_MIN_M = 3.0        # bundan kucuk bir farkin "donusu" aranmaz
DONUS_SUKUNET_SN = 10.0  # yukseklik donusunden sonra bu sure, fark yeniden olusmadikca kilit uzamaz

class SpoofDedektor:
    def __init__(self, sig_a=0.1, sig_w=0.15, sig_v=0.05, sig_b=1.7, tau_b=300.0,
                 esik_v=ESIK_V, esik_b=ESIK_B, sifirla_sn=0.8, anlik_n=3, hiz_n=1, kilit_sn=10.0, k_a=0.15):
        """sig_a: IMU ivme belirsizligi (m/s2), sig_w: GPS konum titresimi (m), sig_v: GPS hiz gurultusu (m/s),
        sig_b / tau_b: GPS'in yavas gezinen hatasi (m / sn)."""
        self.sig_a, self.sig_b, self.tau_b, self.k_a = sig_a, sig_b, tau_b, k_a
        self.R_p = np.eye(2) * sig_w ** 2
        self.R_v = np.eye(2) * sig_v ** 2
        self.Hp = np.zeros((2, 6)); self.Hp[0, 0] = self.Hp[1, 1] = self.Hp[0, 4] = self.Hp[1, 5] = 1.0
        self.Hv = np.zeros((2, 6)); self.Hv[0, 2] = self.Hv[1, 3] = 1.0
        self.esik_v, self.esik_b = esik_v, esik_b
        self.sifirla_sn, self.anlik_n, self.hiz_n, self.kilit_sn = sifirla_sn, anlik_n, hiz_n, kilit_sn
        self.asim_v = 0
        self.sapma_siniri = math.sqrt(esik_b) * sig_b     # metre (~7,3)
        self.x = None
        self.t = None
        self.kilit_bitis = -1.0
        self.dr = None                          # donus olcusu: hizla ilerletilen konum (bkz. _dr_donus)
        self.dr_gecersiz = False                # GPS hizi suphelendi: dr de bozulmus olabilir
        self.son_tetik = None
        self.tepe = None             # alarm boyunca testlerin en yuksek degerleri (ekranda kanit olarak)
        self.nis_onceki = 0.0
        self.son_sicrama = None      # konum NIS'inin bir adimda sinirin cok ustune firladigi son an
        self.son_asim = None         # konum NIS'inin sinirin ustunde oldugu son an
        self.asim, self.asim_bas = 0, None
        self.kayik = np.zeros(2)     # not: kabul edilen ve geri alinmamis sicramalarin toplami (kuzey, dogu; m)
        self.not_aktif = False       # not tutuluyor mu (kirmizi alarmi bir ani sicrama acti)
        self._on = None              # sinir ilk asildiginda: (t, konum, hiz, b, alarm acik miydi, ani sicrama mi)
        self.donus_olayi = False     # su anki sicrama notu geri aliyor (GPS geri donuyor): kirmizi alarm acmaz
        self.alarm_hiz = False       # acik kirmizi alarm surerken hiz testi tetiklendi mi
        # Hiz notu konum notundan AYRI tutulur: once yakalanamayan bir kaymanin donusu (konum notu) ardindan
        # tutarli kayma (hiz notu) gelirse ikisi birbirini yanlislikla sifirlamasin.
        self.vnot_aktif = False      # hiz notu var mi
        self.kayik_v = np.zeros(2)   # hiz notundan biriken kayma (m)
        self.v_not = np.zeros(2)     # hiz notu: GPS hizindaki aciklanamayan degisim (kuzey, dogu; m/s)
        self.v_pencere = None        # suren hiz olayi: {'t_son', 'v_ref' (IMU ile ilerletilen hiz), 'taban'}

    def _baslat(self, zp, zv):
        self.x = np.array([zp[0], zp[1], zv[0], zv[1], 0.0, 0.0])
        self.P = np.diag([self.sig_b ** 2] * 2 + [self.R_v[0, 0]] * 2 + [self.sig_b ** 2] * 2)
        self.asim, self.asim_bas = 0, None
        self.asim_v = 0
        self.nis_onceki = 0.0

    def sifirla(self):
        """Izleme kesilince (yere inis, GPS kaybi) cagrilir: filtre bir sonraki olcumde bastan baslar.
        Acik alarm kilidi korunur. Geri alinmamis sicrama notu silinir (sari uyari kalkar)."""
        self.x = None
        self._not_sil()
        self._on = None
        self.donus_olayi = False
        self.dr = None
        self.dr_gecersiz = False

    def _not_sil(self):
        self._knot_sil()
        self._vnot_sil()

    def _knot_sil(self):
        self.kayik = np.zeros(2)
        self.not_aktif = False

    def _vnot_sil(self):
        self.kayik_v = np.zeros(2)
        self.v_not = np.zeros(2)
        self.v_pencere = None
        self.vnot_aktif = False

    def hiz_notu(self):
        """Hiz notunun buyuklugu (m/s); yoksa ya da GPS hizi geri donduyse 0."""
        return float(np.hypot(*self.v_not)) if self.vnot_aktif else 0.0

    def _kv(self):
        return float(np.hypot(*self.kayik_v)) if self.vnot_aktif else 0.0

    def _kp(self):
        return float(np.hypot(*self.kayik)) if self.not_aktif else 0.0

    def kayik_m(self):
        """Geri alinmamis sicrama (m); not yoksa 0."""
        return self._kv() if self._kv() > self.sapma_siniri or self.hiz_notu() > 0 else self._kp()

    def kayik_uyari(self):
        """Sari uyari: geri alinmamis sicrama ya da hiz notundan biriken kayma sinirdan buyuk mu."""
        return self._kv() > self.sapma_siniri or self._kp() > self.sapma_siniri

    def _guncelle(self, z, H, R):
        nu = z - H @ self.x
        S = H @ self.P @ H.T + R
        nis = float(nu @ np.linalg.solve(S, nu))
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ nu
        self.P = (np.eye(6) - K @ H) @ self.P
        return nis

    def adim(self, t, zp, zv, a_ne, imu_seyrek=False, ivme_std=0.0):
        """t: sn, zp: GPS konum (kuzey, dogu) m, zv: GPS hiz (kuzey, dogu) m/s,
        a_ne: IMU ivmesi (kuzey, dogu) m/s2. imu_seyrek: bu aralikta ivme ornegi az geldi (tahmin
        daha belirsiz sayilir). ivme_std: bu araliktaki ivme orneklerinin standart sapmasi (m/s2).
        Manevra sirasinda IMU tahmini daha belirsizdir (aci ve zamanlama hatasi ivmeyle buyur); bu yuzden
        ivme belirsizligi sig_a^2 + (k_a*|a|)^2 + ivme_std^2 alinir. Duz ucusta (ivme ~0) sig_a kalir; spoofing
        ivme yaratmadigi icin tespit hassasiyeti duz ucusta degismez.
        Sonuc sozlugu dondurur."""
        zp = np.asarray(zp, dtype=float); zv = np.asarray(zv, dtype=float); a_ne = np.asarray(a_ne, dtype=float)
        if self.x is None:
            self.t = t
            self._baslat(zp, zv)
            return dict(self._sonuc(t, 0.0, 0.0, 0.0, False, False, False, True),
                        kayik_m=self.kayik_m(), kayik_uyari=self.kayik_uyari(), bastir=False, donus=False,
                        hiz_notu=self.hiz_notu(), bastir_v=False)
        dt = t - self.t
        if dt <= 1e-3:                       # ayni olcum tekrar geldi
            return dict(self._sonuc(t, 0.0, 0.0, self._sapma(), False, False, False, False),
                        kayik_m=self.kayik_m(), kayik_uyari=self.kayik_uyari(), bastir=False, donus=False,
                        hiz_notu=self.hiz_notu(), bastir_v=False)
        self.t = t
        if self.vnot_aktif:
            self.kayik_v = self.kayik_v + self.v_not * dt    # hiz notu: GPS her adimda bu kadar daha kayiyor
        phi = math.exp(-dt / self.tau_b)
        F = np.eye(6); F[0, 2] = F[1, 3] = dt; F[4, 4] = F[5, 5] = phi
        B = np.zeros((6, 2)); B[0, 0] = B[1, 1] = dt * dt / 2; B[2, 0] = B[3, 1] = dt
        if imu_seyrek:
            sig_a2 = SIG_A_SEYREK ** 2
        else:
            sig_a2 = self.sig_a ** 2 + (self.k_a * float(np.hypot(*a_ne))) ** 2 + ivme_std ** 2
        Q = B @ B.T * sig_a2
        Q[4, 4] = Q[5, 5] = self.sig_b ** 2 * (1 - phi * phi)
        self.x = F @ self.x + B @ a_ne
        self.P = F @ self.P @ F.T + Q
        if self.v_pencere is not None:
            if t - self.v_pencere['t_son'] > HIZ_OLAYI_SN:
                self.v_pencere = None                    # hiz olayi bitti: not sabitlendi
            else:
                self.v_pencere['v_ref'] = self.v_pencere['v_ref'] + a_ne * dt   # sadece IMU ile ilerleyen hiz
        x_once = self.x.copy()                            # olcumden onceki tahmin (sicrama notu icin)
        nis_v = self._guncelle(zv, self.Hv, self.R_v)     # test: hiz
        nis = self._guncelle(zp, self.Hp, self.R_p)       # test: anlik
        # Sicrama mi kayma mi? Sicramada NIS, en az 1 sn sakin gectikten sonra tek adimda sinirin ustune
        # firlar (onceki degerin en az 4 kati). Hizli kaymada ise sinir sik sik asilir, sakin donem olmaz.
        # Bu ayrim sadece ekrandaki aciklama icindir, alarm kararini degistirmez.
        if nis > CHI2_99_2SD:
            sakin = self.son_asim is None or t - self.son_asim > 1.0
            if sakin and nis >= 4 * max(self.nis_onceki, 1.0):
                self.son_sicrama = t
            self.son_asim = t
        self.nis_onceki = nis
        # Ivme verisi seyrekse hiz testi karar vermez: IMU'nun gormedigi bir sarsinti saldiri sanilmasin.
        self.asim_v = self.asim_v + 1 if (nis_v > self.esik_v and not imu_seyrek) else 0
        hiz = self.asim_v >= self.hiz_n
        bastir_v = False
        if hiz:
            # Hiz olayi: ilk tetiklemede referans hiz = olcumden onceki tahmin; olay boyunca (son tetiklemeden
            # HIZ_OLAYI_SN gecene kadar) referans sadece IMU ile ilerletilir. Not = olay oncesi not + (GPS hizi -
            # referans). Boylece filtre yeni hiza adim adim uyarken gelen ardisik tetiklemeler cift sayilmaz.
            if self.v_pencere is None:
                self.v_pencere = {'v_ref': x_once[2:4].copy(), 'taban': self.v_not.copy() if self.vnot_aktif
                                  else np.zeros(2)}
            self.v_pencere['t_son'] = t
            aday = self.v_pencere['taban'] + (zv - self.v_pencere['v_ref'])
            if float(np.hypot(*self.v_pencere['taban'])) > 0 and float(np.hypot(*aday)) < V_DONUS:
                self.v_not = np.zeros(2)             # GPS hizi geri dondu: kirmizi alarm acmaz
                hiz, bastir_v = False, True
            elif nis <= CHI2_99_2SD and self.asim == 0:
                # Tutarli kaymanin imzasi: hiz celisiyor ama konum tutarli. Konum da sicradiysa (sicrama, bir
                # saldirinin donusu, ArduPilot'un o ana tepkisi) hiz notu tutulmaz: o anki hiz farki gercek
                # manevrayi da icerebilir ve not hic kapanmayabilir (hover kaydi, yavas 1 m/s'nin donusu,
                # 8 Aralik 2026: 0,39 m/s'lik sahte not ucus sonuna kadar 5832 m birikti).
                if not self.vnot_aktif:              # hiz notu basliyor
                    self.kayik_v, self.vnot_aktif = np.zeros(2), True
                self.v_not = aday
        if nis > CHI2_99_2SD:
            self.asim += 1
            if self.asim_bas is None:
                self.asim_bas = t
                p0, b0 = x_once[0:2].copy(), x_once[4:6].copy()
                acikti = t <= self.kilit_bitis
                # acik alarm bir kayma saldirisi mi: alarmi hiz/sapma testi acti ya da alarm surerken hiz testi
                # tetiklendi (ust uste binen saldirilar: ornegin onceki sicramanin alarmi surerken tutarli kayma)
                kayma_alarmi = acikti and (self.son_tetik in ('hiz', 'yavas') or self.alarm_hiz)
                self._on = (t, p0, x_once[2:4].copy(), b0, acikti, self.son_sicrama == t, kayma_alarmi)
                # Sari uyari varken gelen sicrama notu sinirin altina indiriyorsa: GPS geri donuyor
                ilk = zp - (p0 + b0)
                s_ = self.sapma_siniri
                # Kirmizi alarm yalniz tutarli kaymanin donusunde bastirilir: hiz notu bu olayda geri dondu VE konum
                # sicramasi biriken kaymayi sifirliyor (ikisinin birden tesaduf olmasi zor). Konum notunun (sicrama)
                # donusunde bastirma YOK: daire kaydinda yeni bir 25 m'lik saldiri eski bir notu tesadufen sifirladi
                # ve kirmizi alarm acilmadi (8 Aralik 2026). Kacirmaktansa donuste fazladan kirmizi alarm.
                self.donus_olayi = ((self.vnot_aktif and self.hiz_notu() == 0 and self._kv() > s_ and
                                     float(np.hypot(*(self.kayik_v + ilk))) <= s_) or self._dr_donus(p0 + b0, zp))
        else:
            self.asim, self.asim_bas = 0, None
            self._on = None
            self.donus_olayi = False
        bastir = self.donus_olayi
        anlik = self.asim >= self.anlik_n and not bastir   # tek bir gurultu sicramasi degil, art arda 3 olcum
        sapma = self._sapma()
        yavas = (sapma / self.sig_b) ** 2 > self.esik_b and not bastir
        sifirlandi = donus = False
        if self.asim_bas is not None and t - self.asim_bas >= self.sifirla_sn - 1e-6:
            # 0,8 sn surekli buyuk sicrama: yeni konuma yeniden basla. Once kabul edilen sicramayi olc:
            # sicramadan onceki konum + b + hiz x gecen sure = GPS'in olmasi gereken yer.
            if self._on is not None:
                t0, p0, v0, b0, acikti, ani, kayma_alarmi = self._on
                sicrama = zp - (p0 + b0 + v0 * (t - t0))
                s_ = self.sapma_siniri
                if self._kv() > s_ and float(np.hypot(*(self.kayik_v + sicrama))) <= s_:
                    self._vnot_sil()                 # GPS konumu kaymadan geri dondu: hiz notu kapanir
                    donus = True
                elif self._kp() > s_ and float(np.hypot(*(self.kayik + sicrama))) <= s_:
                    self._knot_sil()                 # GPS geri dondu (notu sifirlayan sicrama): sari uyari kalkar
                    donus = True
                elif self._dr_donus(p0 + b0 + v0 * (t - t0), zp):
                    if self.not_aktif:               # GPS son guvenilir konumun devamina dondu (bkz. _dr_donus)
                        self._knot_sil()
                    donus = True
                elif kayma_alarmi:
                    pass                             # kayma saldirisinin sonunda GPS'in geri donusu: not edilmez
                elif self.not_aktif:                 # not suruyor: bu sicrama nota eklenir
                    self.kayik = self.kayik + sicrama
                elif not acikti and ani:             # kirmizi alarmi bu sicrama acti: not tutmaya basla
                    self.kayik, self.not_aktif = sicrama, True
            self._baslat(zp, zv)
            self._on = None
            self.donus_olayi = False
            sifirlandi = True
        sonuc = self._sonuc(t, nis, nis_v, sapma, anlik, yavas, hiz, sifirlandi)
        if donus and t <= self.kilit_bitis:
            # GPS saldiridan onceki yerine dondu (not sifirlandi ya da filtrenin konumuyla yeniden uyustu): bu ters
            # sicrama yeni bir saldiri sayilip kilidi 30 sn uzatmasin. 23 Aralik: eskiden GPS sicramasi bittikten
            # sonra alarm 31 sn daha suruyordu (panel, saglam olcum).
            self.kilit_bitis = min(self.kilit_bitis, t + DONUS_KILIT_SN)
        # dr hizla ilerler; olay yokken filtrenin konumuna 60 sn'lik sabitle yaklasir, olay surerken yaklasmaz
        olay = t <= self.kilit_bitis or self.not_aktif or self.vnot_aktif or self.asim_bas is not None
        if self.vnot_aktif or (hiz and self.asim == 0):
            # sadece konum tutarliyken gelen hiz celiskisi (tutarli kaymanin imzasi). Konum sicrarken simulatorde GPS
            # hizi da bir an ziplar; o an dr gecersiz sayilirsa donus tam gerektigi anda taninmaz (24 Aralik).
            self.dr_gecersiz = True           # GPS hizi IMU ile celisti: hizla ilerletilen konum da bozulmus olabilir
        if self.dr is None or (self.dr_gecersiz and not olay):
            self.dr = self.x[0:2].copy()      # olay bitti: GPS'e yeniden guveniliyor, dr bastan kurulur
            self.dr_gecersiz = False
        else:
            self.dr = self.dr + self.x[2:4] * dt
            if not olay:
                self.dr = self.dr + (self.x[0:2] - self.dr) * min(1.0, dt / DR_TAU_SN)
        sonuc.update(kayik_m=self.kayik_m(), kayik_uyari=self.kayik_uyari(), bastir=bastir, donus=donus,
                     hiz_notu=self.hiz_notu(), bastir_v=bastir_v)
        return sonuc

    def _dr_donus(self, z_beklenen, zp):
        """Bu sicrama, GPS'in saldiridan onceki yerine donusu mu? (23-24 Aralik)
        Olcu (self.dr): hizla ilerletilen bir konum. Olay yokken filtrenin konumuna yavasca (60 sn) yaklasir, olay
        (alarm, sari not, buyuk yenilik) surerken yaklasmaz. Konum saldirisi GPS hizini bozmaz; bu konum, filtrenin
        GPS konumuyla surekli duzeltilen tahmininden farkli olarak kaymayi cok az icine alir. Neden gerekli: ivmeolcer sabit hizla kayan
        bir hatayi goremez (ivme yok) ve mutlak konumu olcmez; filtre yavas kaymanin bir kismini konumuna karistirir.
        Ornek (24 Aralik, panel): kaymanin ustune sicrama bitince GPS 29,6 m geri sicradi; sicrama notu 10,7 m,
        kestirilen kayma 8,5 m, filtre konumuna karisan ~10 m. Eskiden bu donus 30 sn kirmizi alarm ve ardindan
        (GPS dogruyken) sari "dogrulanamiyor" uyarisi veriyordu; kayma alarm gelmeden bittiginde de ayni sey oluyordu.
        Donus sayilir: GPS bu konumdan en az 3 m uzakken (bosluk) sicrayip ona yaklasti: kalan uzaklik
        7,3 m'den ve bosluk x 0,4 + 1,5 m'den kucuk. Normal ucusta bosluk kucuktur; gercek bir saldiri sicramasi
        (>= 7 m) GPS'i bu konumdan uzaklastirir, yaklastiramaz.
        Bedel: tam bu konuma dusen yeni bir saldiri sicramasi o an alarm acmaz. GPS hizini da bozan saldirida
        (tutarli kayma) bu konum da bozulur: hiz testi tetiklenince dr gecersiz sayilir, olay bitince bastan kurulur
        (24 Aralik: tutarli kaymadan kalan 10 m'lik dr hatasi, sonraki gercek sicramayi "donus" saydirmisti)."""
        if self.dr is None or self.dr_gecersiz:
            return False
        bosluk = float(np.hypot(*(z_beklenen - self.dr)))
        kalan = float(np.hypot(*(zp - self.dr)))
        return bosluk >= DR_MIN_M and kalan <= min(self.sapma_siniri, 0.4 * bosluk + 1.5)

    def _sapma(self):
        """Kestirilen GPS hatasinin buyuklugu (metre)."""
        return 0.0 if self.x is None else float(math.hypot(self.x[4], self.x[5]))

    def _sonuc(self, t, nis, nis_v, sapma, anlik, yavas, hiz, sifirlandi):
        if anlik or yavas or hiz:
            yeni = t > self.kilit_bitis              # onceki alarm bitmisti: yeni bir olay
            self.kilit_bitis = t + self.kilit_sn
            # Ne oldu? Son 1 sn icinde ani bir sicrama goruldiyse 'anlik', yoksa konum adim adim kaymistir.
            sicrama = self.son_sicrama is not None and t - self.son_sicrama <= 1.0
            tetik = 'hiz' if hiz else ('anlik' if sicrama else 'yavas')
            if yeni:
                self.alarm_hiz = False
            self.alarm_hiz = self.alarm_hiz or hiz
            if yeni or self.tepe is None:
                self.son_tetik = tetik
                self.tepe = dict(nis=nis, nis_v=nis_v, sapma=sapma)
        alarm = t <= self.kilit_bitis
        if not alarm and self.not_aktif and self._kp() <= self.sapma_siniri:
            self._knot_sil()
        if not alarm and self.vnot_aktif and self.hiz_notu() == 0 and self._kv() <= self.sapma_siniri:
            self._vnot_sil()                          # kirmizi alarm kapandi, sinirin altinda kalan artik not silinir
        if alarm and self.tepe is not None:
            self.tepe = dict(nis=max(self.tepe['nis'], nis), nis_v=max(self.tepe['nis_v'], nis_v),
                             sapma=max(self.tepe['sapma'], sapma))
        return dict(nis=nis, nis_v=nis_v, sapma=sapma, anlik=anlik, yavas=yavas, hiz=hiz,
                    alarm=alarm, tetik=self.son_tetik if alarm else None,
                    tepe=dict(self.tepe) if (alarm and self.tepe) else None, sifirlandi=sifirlandi)


class IrtifaDedektor:
    """Yukseklik spoofing'i: GPS yuksekligi barometre ve IMU ile karsilastirilir (dogrusal Kalman, 3 durum).

    Durum x = [h, v, b_z]: yukseklik (m, yukari +), dikey hiz (m/s), GPS-barometre yavas farki (m).
      Tahmin   : IMU'nun dikey ivmesi ile h ve v; b_z yavasca sifira doner (Gauss-Markov).
      Duzeltme : once barometre (olcum = h), sonra GPS yuksekligi (olcum = h + b_z).
    Barometre ve IMU disaridan sahte sinyalle degistirilemez; GPS yuksekligi degistirilebilir.
    Testler (SpoofDedektor ile ayni mantik, 1 serbestlik derecesi):
      anlik : GPS yukseklik yeniligi NIS_z > esik_z, art arda anlik_n olcum (ani sicrama)
      yavas : |b_z| / sig_bz kare > esik_bz (yavas kayma b_z'de birikir)
    Not: ArduPilot yuksekligi varsayilan olarak barometreden alir (EK3_SRC1_POSZ = 1). Bu yuzden yukseklik
    spoofing'i bu ayarla ucusu bozmaz; ama GPS yuksekligi kullanan bir arac (EK3_SRC1_POSZ = 3, RTK)
    ya da GPS yuksekligini gosteren bir yer istasyonu yaniltilir. Test, saldirinin varligini gosterir."""

    REF_SN = 3.0             # GPS ile barometrenin sifir farki: arac 3 sn dikeyde sabitken olculur
    REF_OYNAMA_M = 0.5       # o 3 sn'de barometre yuksekligi en fazla bu kadar degismis olmali
    GECIKME_BELIRSIZ_SN = 0.1  # GPS olcumunun zamanlama belirsizligi: tirmanirken/alcalirken GPS yuksekligi
                               # bu kadar eski olabilir; olcum belirsizligine (0,1 sn x dikey hiz) eklenir

    def __init__(self, sig_a=0.1, sig_baro=0.3, sig_wz=0.2, sig_bz=SIG_BZ, tau_bz=300.0,
                 esik_z=CHI2_99_1SD, esik_bz=ESIK_BZ, anlik_n=3, sifirla_sn=0.8, kilit_sn=10.0, k_a=0.15):
        self.sig_a, self.sig_bz, self.tau_bz, self.k_a = sig_a, sig_bz, tau_bz, k_a
        self._ref = deque()      # (t, h_baro, h_gps): sifir farkini bulmak icin son olcumler
        self.R_baro, self.R_gps = sig_baro ** 2, sig_wz ** 2
        self.esik_z, self.esik_bz, self.anlik_n, self.sifirla_sn, self.kilit_sn = esik_z, esik_bz, anlik_n, sifirla_sn, kilit_sn
        self.fark_siniri = math.sqrt(esik_bz) * sig_bz      # metre (~11,7)
        self.x = None
        self.t = None
        self.ofs = None              # ilk anda GPS yuksekligi - barometre yuksekligi (ikisinin sifiri farkli)
        self.kilit_bitis = -1.0
        self.tepe = None
        self.asim, self.asim_bas = 0, None
        self._fark_on = None
        self.donus_bitis = -1.0      # donusten sonraki sukunet: bu ana kadar yeni bir fark olusmadikca kilit uzamaz

    def _baslat(self, h_baro, h_gps):
        self.x = np.array([h_baro, 0.0, h_gps - self.ofs - h_baro])
        self.P = np.diag([self.R_baro, 0.5 ** 2, self.R_baro + self.R_gps])
        self.asim, self.asim_bas = 0, None

    def sifirla(self):
        """Izleme kesilince: bastan baslar (yukseklik farkinin sifiri da yeniden olculur)."""
        self.x = None
        self.ofs = None
        self._ref.clear()

    def hazir(self):
        return self.ofs is not None

    def _referans(self, t, h_baro, h_gps):
        """GPS yuksekligi deniz seviyesinden, barometre kalkis noktasindan olcer: aradaki sabit farki bul.
        Arac dikeyde hareket ederken GPS'in gecikmesi farki bozar; bu yuzden REF_SN boyunca barometre
        REF_OYNAMA_M'den az degistiyse farklarin ortalamasi alinir."""
        self._ref.append((t, h_baro, h_gps))
        while self._ref and t - self._ref[0][0] > self.REF_SN:
            self._ref.popleft()
        if t - self._ref[0][0] < self.REF_SN - 0.25:
            return False
        bar = [b for _, b, _ in self._ref]
        if max(bar) - min(bar) > self.REF_OYNAMA_M:
            return False
        self.ofs = sum(g - b for _, b, g in self._ref) / len(self._ref)
        return True

    def _guncelle(self, z, H, R):
        nu = z - H @ self.x
        S = float(H @ self.P @ H) + R
        K = self.P @ H / S
        self.x = self.x + K * nu
        self.P = self.P - np.outer(K, H @ self.P)
        return nu * nu / S

    def adim(self, t, h_baro, h_gps, a_yukari, imu_seyrek=False, ivme_std=0.0):
        """t: sn, h_baro: barometre yuksekligi (m), h_gps: GPS yuksekligi (m), a_yukari: IMU dikey ivme (m/s2)."""
        if self.x is None:
            if self.ofs is None and not self._referans(t, h_baro, h_gps):
                return None                          # sifir farki henuz olculmedi: test calismiyor
            self.t = t
            self._baslat(h_baro, h_gps)
            return self._sonuc(t, 0.0, False, False)
        dt = t - self.t
        if dt <= 1e-3:
            return self._sonuc(t, 0.0, False, False)
        self.t = t
        phi = math.exp(-dt / self.tau_bz)
        F = np.array([[1.0, dt, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, phi]])
        B = np.array([dt * dt / 2, dt, 0.0])
        sig_a2 = SIG_A_SEYREK ** 2 if imu_seyrek else self.sig_a ** 2 + (self.k_a * a_yukari) ** 2 + ivme_std ** 2
        Q = np.outer(B, B) * sig_a2
        Q[2, 2] = self.sig_bz ** 2 * (1 - phi * phi)
        self.x = F @ self.x + B * a_yukari
        self.P = F @ self.P @ F.T + Q
        self._guncelle(h_baro, np.array([1.0, 0.0, 0.0]), self.R_baro)
        R_gps = self.R_gps + (self.GECIKME_BELIRSIZ_SN * self.x[1]) ** 2
        nis = self._guncelle(h_gps - self.ofs, np.array([1.0, 0.0, 1.0]), R_gps)
        if nis > self.esik_z:
            self.asim += 1
            if self.asim_bas is None:
                self.asim_bas = t
                self._fark_on = float(self.x[2])   # sicramadan onceki GPS-barometre farki (guncellemeden once degil,
                                                   # ama ilk olcumun etkisi kucuk)
        else:
            self.asim, self.asim_bas = 0, None
        anlik = self.asim >= self.anlik_n
        yavas = (self.x[2] / self.sig_bz) ** 2 > self.esik_bz
        donus = False
        if self.asim_bas is not None and t - self.asim_bas >= self.sifirla_sn - 1e-6:
            self.x[0], self.x[2] = h_baro, h_gps - self.ofs - h_baro     # yeni farka yeniden basla
            self.P = np.diag([self.R_baro, self.P[1, 1], self.R_baro + self.R_gps])
            self.asim, self.asim_bas = 0, None
            # Donus (23 Aralik): alarm acikken GPS yuksekligi barometreyle yeniden uyustu (fark, sicramadan onceki
            # farkin %30'undan kucuk). Eskiden bu ters sicrama kilidi 30 sn daha uzatiyordu.
            fo = self._fark_on
            donus = (t <= self.kilit_bitis and fo is not None and abs(fo) >= DONUS_MIN_M
                     and abs(float(self.x[2])) <= DONUS_ORAN * abs(fo))
        sonuc = self._sonuc(t, nis, anlik, yavas)
        if donus:
            self.kilit_bitis = min(self.kilit_bitis, t + DONUS_KILIT_SN)
            self.donus_bitis = t + DONUS_SUKUNET_SN
        elif t <= self.donus_bitis:
            # Donusten sonra arac yeni yuksekligine gecerken (barometre arizasi bitince ArduPilot 10 m alcaliyor)
            # filtre kisa sure buyuk yenilik gorur; bu, GPS-barometre farki yeniden olusmadikca yeni saldiri sayilmaz.
            if abs(self.fark()) >= DONUS_MIN_M:
                self.donus_bitis = -1.0
            else:
                self.kilit_bitis = min(self.kilit_bitis, max(self.donus_bitis - DONUS_SUKUNET_SN + DONUS_KILIT_SN, t))
        return sonuc

    def fark(self):
        """Kestirilen GPS-barometre yukseklik farki (m, isaretli: + GPS daha yukarida)."""
        return 0.0 if self.x is None else float(self.x[2])

    def _sonuc(self, t, nis, anlik, yavas):
        fark = self.fark()
        if anlik or yavas:
            if t > self.kilit_bitis or self.tepe is None:
                self.tepe = dict(nis_z=nis, fark_z=abs(fark))
            self.kilit_bitis = t + self.kilit_sn
        alarm = t <= self.kilit_bitis
        if alarm and self.tepe is not None:
            self.tepe = dict(nis_z=max(self.tepe['nis_z'], nis), fark_z=max(self.tepe['fark_z'], abs(fark)))
        return dict(nis_z=nis, fark_z=fark, anlik_z=anlik, yavas_z=yavas, alarm=alarm,
                    tepe=dict(self.tepe) if (alarm and self.tepe) else None)


def basinc_yukseklik(p_hpa, p0_hpa):
    """Barometre: basinctan yukseklik (m), p0 aninda 0 (standart atmosfer formulu)."""
    return 44330.77 * (1.0 - (p_hpa / p0_hpa) ** 0.190263)


def govde_to_kd(ax_mg, ay_mg, az_mg, roll, pitch, yaw):
    """Govde eksenindeki ivme (milli-g) ve acilar (radyan) -> kuzey/dogu ivmesi (m/s2)."""
    fx, fy, fz = ax_mg * G / 1000, ay_mg * G / 1000, az_mg * G / 1000
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    an = cy * cp * fx + (cy * sp * sr - sy * cr) * fy + (cy * sp * cr + sy * sr) * fz
    ae = sy * cp * fx + (sy * sp * sr + cy * cr) * fy + (sy * sp * cr - cy * sr) * fz
    return an, ae


def govde_to_yukari(ax_mg, ay_mg, az_mg, roll, pitch):
    """Govde eksenindeki ivme (milli-g) -> dikey ivme (m/s2, yukari +, yercekimi cikarilmis)."""
    fx, fy, fz = ax_mg * G / 1000, ay_mg * G / 1000, az_mg * G / 1000
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    return -(-sp * fx + cp * sr * fy + cp * cr * fz + G)


class SpoofIzleyici:
    """Canli sistem icin: MAVLink mesajlarini toplar, her yeni GPS olcumunde dedektoru bir adim calistirir.

    Izleme kosulu (kapi): motorlar calisiyor, irtifa >= MIN_IRTIFA_M, GPS saglikli (3D fix, >= 6 uydu)
    ve jamming alarmi yok. Kosul bozulunca filtre sifirlanir, kosul gelince bastan baslar."""
    MIN_IRTIFA_M = 2.0
    MIN_IMU = 3              # iki GPS olcumu arasinda en az bu kadar ivme ornegi (50 Hz'de ~10 gelir)
    GPS_GECIKME_SN = 0.1     # GPS olcumu ~100 ms gecikmeli gelir (SITL: SIM_GPS1_LAG_MS=100; u-blox benzer).
                             # Ivme de ayni kadar geriden alinir; yoksa manevra anlarinda IMU ile GPS celisir.

    def __init__(self, kilit_sn=30.0, det=None, det_z=None):
        """det, det_z: istenirse farkli ayarli dedektorler (analiz icin); verilmezse varsayilanlar."""
        self.det = det or SpoofDedektor(kilit_sn=kilit_sn)
        self.det_z = det_z or IrtifaDedektor(kilit_sn=kilit_sn)
        self.ref = None                  # (enlem0, boylam0, cos(enlem0)): yerel koordinat merkezi
        self.aci = None                  # (roll, pitch, yaw) radyan
        self.ivme = None                 # (kuzey, dogu) m/s2, iki GPS olcumu arasindaki ivmelerin ortalamasi
        self.ivme_z = 0.0                # ayni araliktaki dikey ivme ortalamasi (yukari +)
        self.ivme_std_z = 0.0
        self._ivmeler = deque()          # (saat, kuzey, dogu, yukari): zaman damgali ivme ornekleri
        self._basinclar = deque()        # (saat, basinc hPa): barometre ornekleri
        self.p0 = None                   # ilk barometre basinci: barometre yuksekligi buna gore
        self._son_baro = None
        self._son_gps_saat = None
        self.imu_sayisi = 0              # son GPS araligindaki ivme ornegi sayisi
        self.ivme_std = 0.0              # o orneklerin standart sapmasi (m/s2)
        self.son = None                  # son adimin sonucu
        self.son_z = None                # yukseklik testinin son sonucu (barometre ya da GPS yuksekligi yoksa None)
        self.aktif = False

    def attitude(self, roll, pitch, yaw):
        self.aci = (roll, pitch, yaw)

    def raw_imu(self, xacc, yacc, zacc, saat=None):
        if self.aci is not None:
            an, ae = govde_to_kd(xacc, yacc, zacc, *self.aci)
            au = govde_to_yukari(xacc, yacc, zacc, self.aci[0], self.aci[1])
            self._ivmeler.append((time.monotonic() if saat is None else saat, an, ae, au))
            while len(self._ivmeler) > 500:
                self._ivmeler.popleft()

    def _ivme_al(self, saat):
        """Bir onceki GPS olcumu ile bu olcum arasindaki ivmelerin ortalamasi, GPS gecikmesi kadar geriden.
        Tek ornek yerine ortalama: tek ornek titresimden etkilenir."""
        bit = saat - self.GPS_GECIKME_SN
        bas = (self._son_gps_saat - self.GPS_GECIKME_SN) if self._son_gps_saat is not None else bit - 1.0
        self._son_gps_saat = saat
        sec = [(a, b, c) for s_, a, b, c in self._ivmeler if bas < s_ <= bit]
        self.imu_sayisi = len(sec)
        self.ivme_std = self.ivme_std_z = 0.0
        while self._ivmeler and self._ivmeler[0][0] <= bit:
            self._ivmeler.popleft()
        if sec:
            n = len(sec)
            self.ivme = (sum(a for a, _, _ in sec) / n, sum(b for _, b, _ in sec) / n)
            self.ivme_z = sum(c for _, _, c in sec) / n
            if n > 1:
                self.ivme_std = math.sqrt(sum((a - self.ivme[0]) ** 2 + (b - self.ivme[1]) ** 2 for a, b, _ in sec)
                                          / (n - 1) / 2)
                self.ivme_std_z = math.sqrt(sum((c - self.ivme_z) ** 2 for _, _, c in sec) / (n - 1))
        self._baro_bas, self._baro_bit = bas, bit
        return self.ivme if self.ivme is not None else (0.0, 0.0)

    def baro(self, basinc_hpa, saat=None):
        """SCALED_PRESSURE geldiginde cagrilir (press_abs, hPa). saat: aracin zaman damgasi (sn)."""
        if not basinc_hpa or basinc_hpa <= 0:
            return
        if self.p0 is None:
            self.p0 = basinc_hpa
        self._basinclar.append((time.monotonic() if saat is None else saat, basinc_hpa))
        while len(self._basinclar) > 200:
            self._basinclar.popleft()

    def _baro_al(self):
        """Ivme ile ayni aralikta (GPS gecikmesi kadar geriden) barometre yuksekliklerinin ortalamasi."""
        sec = [p for s_, p in self._basinclar if self._baro_bas < s_ <= self._baro_bit]
        while self._basinclar and self._basinclar[0][0] <= self._baro_bit - 1.0:
            self._basinclar.popleft()
        if sec:
            self._son_baro = basinc_yukseklik(sum(sec) / len(sec), self.p0)
        elif self._basinclar:
            self._son_baro = basinc_yukseklik(self._basinclar[-1][1], self.p0)
        return self._son_baro

    def gps(self, t, lat_e7, lon_e7, vel_cms, cog_cdeg, kapi_acik, saat=None, alt_mm=None):
        """GPS_RAW_INT geldiginde cagrilir. Sonuc sozlugu (ya da kapi kapaliysa None) dondurur.
        t: GPS'in kendi zaman damgasi (sn); saat: mesajin geldigi an (bilgisayar saati, ivme eslemesi icin).
        alt_mm: GPS yuksekligi (mm); verilirse ve barometre geliyorsa yukseklik testi de calisir."""
        saat = time.monotonic() if saat is None else saat
        if not kapi_acik or vel_cms == 65535:
            if self.aktif:
                self.det.sifirla()
                self.det_z.sifirla()
            self.aktif = False
            self.son = None
            self.son_z = None
            return None
        lat, lon = lat_e7 / 1e7, lon_e7 / 1e7
        if self.ref is None:
            self.ref = (lat, lon, math.cos(math.radians(lat)))
        n = (lat - self.ref[0]) * M_DERECE
        e = (lon - self.ref[1]) * M_DERECE * self.ref[2]
        v = vel_cms / 100.0
        rota = math.radians(cog_cdeg / 100.0) if cog_cdeg != 65535 else 0.0
        zv = (v * math.cos(rota), v * math.sin(rota))
        self.aktif = True
        ivme = self._ivme_al(saat)
        seyrek = self.imu_sayisi < self.MIN_IMU
        sonuc = self.det.adim(t, (n, e), zv, ivme, imu_seyrek=seyrek, ivme_std=self.ivme_std)
        h_baro = self._baro_al() if self.p0 is not None else None
        if alt_mm is not None and h_baro is not None:
            self.son_z = self.det_z.adim(t, h_baro, alt_mm / 1000.0, self.ivme_z, imu_seyrek=seyrek,
                                         ivme_std=self.ivme_std_z)
        self.son = birlestir(sonuc, self.son_z)
        return self.son

    def tahmin_konum(self):
        """Filtrenin aracın GERÇEK konumu için tahmini (enlem, boylam): GPS'ten, filtrenin kestirdiği GPS
        hatası çıkarılmış hali. Gerçek bir araçta da hesaplanabilir. Filtre çalışmıyorsa None."""
        x = getattr(self.det, 'x', None)
        if not self.aktif or x is None or self.ref is None:
            return None
        return (self.ref[0] + x[0] / M_DERECE, self.ref[1] + x[1] / (M_DERECE * self.ref[2]))

    def kayik(self):
        """Sari uyari: geri alinmamis GPS sicramasi varsa metre cinsinden buyuklugu, yoksa None."""
        return self.det.kayik_m() if self.det.kayik_uyari() else None

    def kayik_hiz(self):
        """Sari uyari bir hiz notundan geliyorsa (GPS hala kayiyor) hiz, m/s; yoksa 0."""
        return self.det.hiz_notu() if self.det.kayik_uyari() else 0.0

    def tam_sifirla(self):
        """Yeni ucus (motorlar calistirildi) ya da GPS zaman tabani degisti: filtreler VE acik alarm kilidi
        sifirlanir (sifirla()'dan farki: kilit de silinir). 22 Aralik eklendi."""
        self.det.sifirla()
        self.det_z.sifirla()
        self.det.kilit_bitis = -1.0
        self.det_z.kilit_bitis = -1.0
        self.aktif = False
        self.son = None
        self.son_z = None

    def alarm(self, t):
        """Kilit suresi dolmadiysa True (izleme kesilse bile acik alarm kilit suresince surer)."""
        return t <= self.det.kilit_bitis or t <= self.det_z.kilit_bitis

    def kalan_sn(self, t):
        """Alarm aciksa: yeni belirti gelmezse kapanmasina kalan sure (sn). Alarm yoksa None.
        Her yeni belirti sureyi bastan baslatir; yani bu 'son belirtiden bu yana' bir geri sayimdir."""
        b = max(self.det.kilit_bitis, self.det_z.kilit_bitis)
        return None if t > b else b - t


def birlestir(sonuc, sonuc_z):
    """Yatay ve dikey testin sonucunu tek sozlukte toplar. Yatay alarm yoksa ve dikey varsa tetik 'irtifa'."""
    s = dict(sonuc)
    if sonuc_z is None:
        s.update(nis_z=0.0, fark_z=0.0, irtifa=False)
        return s
    s.update(nis_z=sonuc_z['nis_z'], fark_z=sonuc_z['fark_z'], irtifa=sonuc_z['anlik_z'] or sonuc_z['yavas_z'])
    if sonuc_z['alarm']:
        if not s['alarm']:
            s['alarm'], s['tetik'], s['tepe'] = True, 'irtifa', None
        s['tepe'] = dict(s['tepe'] or {}, **sonuc_z['tepe'])
    return s


TETIK_METNI = {
    'hiz': 'GPS hızı bir anda değişti ama ivmeölçer bunu görmedi.',
    'anlik': 'GPS konumu bir anda sıçradı; ivmeölçer böyle bir hareket görmedi.',
    'yavas': 'GPS konumu yavaşça kaydı; kayma, bir GPS alıcısının kendi hatasından beklenenden büyük ve hız ile ivme bunu açıklamıyor.',
    'irtifa': 'GPS\'in bildirdiği yükseklik, barometre ve ivmeölçerle çelişiyor.',
}


SAPMA_SINIRI = SpoofDedektor().sapma_siniri
FARK_Z_SINIRI = IrtifaDedektor().fark_siniri


def _tr(x, basamak):
    """Sayiyi Turkce yazar: 12.7 -> '12,7'."""
    return f'{x:.{basamak}f}'.replace('.', ',')


def kayik_aciklama(m, v=0.0):
    """Operatör ekranı için SARI uyarı metni: GPS sıçraması geri alınmadı (m metre) ya da, hız notu varsa
    (v m/s > 0), GPS kaymaya devam ediyor."""
    if v and v > 0:
        return {'baslik': 'GPS kaymaya devam ediyor',
                'kisa': f'GPS ~{_tr(m, 0)} m kaydı ({_tr(v, 1)} m/s)',
                'cumle': (f'Hız testi GPS hızında ivmeölçerin görmediği {_tr(v, 1)} m/s\'lik bir değişim buldu. '
                          f'Sistem o andan beri GPS\'in yaklaşık {_tr(m, 0)} m kaydığını hesaplıyor; kırmızı alarm '
                          'kapanmış olsa da saldırı sürüyor olabilir.'),
                'oneri': {'metin': 'GPS konumuna güvenme; konumu başka bir kaynakla (görüş, kamera) doğrula.',
                          'alt': 'GPS hızı ve konumu geri dönerse ya da araç inerse uyarı kalkar.'},
                'alt': 'kırmızı alarm kapandı, kayma sürüyor',
                'cipler': [['HESAPLANAN KAYMA', f'~{_tr(m, 0)} m'],
                           ['KAYMA HIZI', f'{_tr(v, 1)} m/s']]}
    # 22 Aralık: başlık iddia değil durum söyler. Bu uyarı en sık bir kayma saldırısının sonunda çıkıyor: GPS doğru
    # yere döndü ama sıçramadan önceki konum da kaymayla zaten yanlış olduğu için dönüş "yeni sıçrama" gibi görünüyor.
    return {'baslik': 'GPS konumu doğrulanamıyor',
            'kisa': f'GPS {_tr(m, 1)} m sıçradı, beklenen yere dönmedi',
            'cumle': (f'GPS konumu {_tr(m, 1)} m sıçradı ve sistemin beklediği yere dönmedi. İki ihtimal var: saldırı '
                      'bitti ve GPS doğru konuma döndü (sıçramadan önceki konum fark edilmemiş bir kaymayla zaten '
                      'yanlıştı), ya da GPS hâlâ yanlış. İvmeölçer bu ikisini ayırt edemez.'),
            'oneri': {'metin': 'GPS konumu doğrulanamıyor.',
                      'alt': 'GPS geri dönerse ya da araç inerse uyarı kalkar.'},
            'alt': 'kırmızı alarm kapandı, GPS konumu doğrulanamıyor',
            'cipler': [['GERİ ALINMAMIŞ SIÇRAMA', f'{_tr(m, 1)} m (sınır {_tr(SAPMA_SINIRI, 1)})'],
                       ['KALKAR', 'GPS dönünce ya da inişte']]}


def spoofing_aciklama(sonuc):
    """Operatör ekranı için metin (aciklama.jamming_aciklama ile aynı yapı).
    Değerler, alarm boyunca görülen EN YÜKSEK değerlerdir: filtre sıçramadan sonra yeni konuma
    oturunca anlık değerler sıfıra iner, kanıt olarak onlar gösterilirse anlamsız olur."""
    sonuc = sonuc or {}
    tetik = sonuc.get('tetik') or 'yavas'
    tepe = sonuc.get('tepe') or sonuc
    sapma = tepe.get('sapma') or 0.0
    nis = tepe.get('nis') or 0.0
    nis_v = tepe.get('nis_v') or 0.0
    if tetik == 'irtifa':
        return {'tur': 'spoofing', 'baslik': 'GPS spoofing şüphesi (yükseklik)',
                'cumle': TETIK_METNI[tetik] + ' Olası neden: sahte GPS sinyali.',
                'kisa': 'GPS yüksekliği barometreyle çelişiyor',
                'oneri': {'metin': 'GPS yüksekliğine güvenme; barometre yüksekliğini kullan.',
                          'alt': 'Yatay konumu da başka bir kaynakla doğrula.'},
                'anons': 'GPS spoofing şüphesi. Yükseklik tutmuyor.',
                'cipler': [['TEST', 'yükseklik'],
                           ['EN YÜKSEK YÜKSEKLİK NIS', f"{_tr(tepe.get('nis_z') or 0.0, 1)} (sınır {_tr(CHI2_99_1SD, 2)})"],
                           ['EN BÜYÜK GPS–BAROMETRE FARKI', f"{_tr(tepe.get('fark_z') or 0.0, 1)} m (sınır {_tr(FARK_Z_SINIRI, 1)})"]]}
    return {'tur': 'spoofing', 'baslik': 'GPS spoofing şüphesi',
            'cumle': TETIK_METNI[tetik] + ' Olası neden: sahte GPS sinyali.',
            'kisa': {'hiz': 'GPS hızı ile ivmeölçer çelişiyor', 'anlik': 'GPS konumu sıçradı',
                     'yavas': 'GPS konumu sürekli kayıyor'}[tetik],
            'oneri': {'metin': 'GPS konumuna güvenme, araç sandığı yerde olmayabilir.',
                      'alt': 'Konumu başka bir kaynakla (görüş, kamera) doğrula.'},
            'anons': 'GPS spoofing şüphesi. Konuma güvenme.',
            'cipler': [['TEST', {'hiz': 'hız yeniliği', 'anlik': 'ani sıçrama', 'yavas': 'yavaş kayma'}[tetik]],
                       ['EN YÜKSEK KONUM NIS', f'{_tr(nis, 1)} (sınır 9,21)'],
                       ['EN YÜKSEK HIZ NIS', f'{_tr(nis_v, 1)} (sınır {_tr(ESIK_V, 1)})'],
                       ['EN YÜKSEK GPS SAPMASI', f'{_tr(sapma, 1)} m (sınır {_tr(SAPMA_SINIRI, 1)})']]}
