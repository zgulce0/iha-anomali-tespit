# ===========================================================================
# BU DOSYA NE YAPAR?
# Bildirim zincirinin (exporter -> Prometheus -> Alertmanager -> Telegram) çalışıp çalışmadığını 10 sn'de bir
# kontrol eder ve sonucu operatör ekranına verir. Neden gerekli: Prometheus ya da Alertmanager kapanırsa
# Telegram'a hiçbir alarm gitmez ve bunu Telegram'dan öğrenmenin yolu yoktur (21 Aralık: Prometheus 35 dk
# kapalı kaldı, kimse fark etmedi). Ekran bu durumda "Telegram bildirimi çalışmıyor" yazar.
#
# Kontroller (hepsi bu bilgisayardaki adreslere; Docker'daki Prometheus/Alertmanager portları açık):
#   1. Prometheus açık mı, exporter'ı okuyabiliyor mu   (up{job="drone_exporter"} == 1)
#   2. Prometheus'un alarm kuralları hatasız mı          (/api/v1/rules: health "ok")
#   3. Alertmanager açık mı                              (/-/ready)
#   4. Alertmanager'ın gönderimleri hata veriyor mu      (alertmanager_notifications_failed_total arttı mı;
#                                                         son 2 dk içinde arttıysa "Telegram gönderimi hata veriyor")
# Telegram'ın kendisine istek atılmaz (token bu programda yok ve olmamalı).
# Adresler: PROMETHEUS_URL, ALERTMANAGER_URL ortam değişkenleriyle değiştirilebilir.
# ===========================================================================
import json
import os
import threading
import time
import urllib.parse
import urllib.request

PROMETHEUS_URL = os.environ.get('PROMETHEUS_URL', 'http://127.0.0.1:9090')
ALERTMANAGER_URL = os.environ.get('ALERTMANAGER_URL', 'http://127.0.0.1:9093')
ARALIK_SN = 10
HATA_HATIRLA_SN = 120          # bir gönderim hatası bu kadar süre ekranda kalır
ZAMAN_ASIMI_SN = 2


class BildirimGozcusu:
    def __init__(self, prom=PROMETHEUS_URL, am=ALERTMANAGER_URL, aralik=ARALIK_SN):
        self.prom, self.am, self.aralik = prom.rstrip('/'), am.rstrip('/'), aralik
        self._kilit = threading.Lock()
        self._durum = {'durum': 'bilinmiyor', 'neden': 'henüz kontrol edilmedi', 'saat': None}
        self._son_hata_sayisi = None
        self._hata_ani = None

    def durum(self):
        with self._kilit:
            return dict(self._durum)

    def _oku(self, url):
        with urllib.request.urlopen(url, timeout=ZAMAN_ASIMI_SN) as r:
            return r.read().decode('utf-8', 'replace')

    def kontrol(self):
        sorunlar = []
        try:
            q = urllib.parse.quote('up{job="drone_exporter"}')
            sonuc = json.loads(self._oku(f'{self.prom}/api/v1/query?query={q}'))['data']['result']
            if not sonuc:
                sorunlar.append("Prometheus exporter'ı okumuyor")
            elif float(sonuc[0]['value'][1]) != 1.0:
                sorunlar.append("Prometheus exporter'a ulaşamıyor")
            gruplar = json.loads(self._oku(f'{self.prom}/api/v1/rules'))['data']['groups']
            if any(k.get('health') != 'ok' for g in gruplar for k in g.get('rules', [])):
                sorunlar.append('Prometheus alarm kuralı hata veriyor')
        except Exception:
            sorunlar.append('Prometheus kapalı')
        try:
            self._oku(f'{self.am}/-/ready')
            m = self._oku(f'{self.am}/metrics')
            hata = sum(float(s.rsplit(' ', 1)[1]) for s in m.splitlines()
                       if s.startswith('alertmanager_notifications_failed_total'))
            if self._son_hata_sayisi is not None and hata > self._son_hata_sayisi:
                self._hata_ani = time.monotonic()
            self._son_hata_sayisi = hata
            if self._hata_ani is not None and time.monotonic() - self._hata_ani < HATA_HATIRLA_SN:
                sorunlar.append('Telegram gönderimi hata veriyor')
        except Exception:
            sorunlar.append('Alertmanager kapalı')
        with self._kilit:
            onceki = self._durum['durum']
            self._durum = {'durum': 'sorun' if sorunlar else 'ok', 'neden': '; '.join(sorunlar) or None,
                           'saat': time.strftime('%H:%M:%S')}
        if self._durum['durum'] != onceki:
            print(f"{time.strftime('%H:%M:%S')} BİLDİRİM ZİNCİRİ: "
                  + ('çalışıyor' if not sorunlar else 'ÇALIŞMIYOR (' + '; '.join(sorunlar) + ')'), flush=True)

    def baslat(self):
        def dongu():
            while True:
                try:
                    self.kontrol()
                except Exception as hata:          # gözcü hiçbir zaman exporter'ı durdurmaz
                    with self._kilit:
                        self._durum = {'durum': 'bilinmiyor', 'neden': f'kontrol edilemedi ({hata})',
                                       'saat': time.strftime('%H:%M:%S')}
                time.sleep(self.aralik)
        threading.Thread(target=dongu, daemon=True, name='bildirim_gozcusu').start()


GOZCU = BildirimGozcusu()
