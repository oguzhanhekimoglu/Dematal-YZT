"""Kaynak: Drive "demetal görüntü işleme/kodlar/serit.py" (osm.py şerit modülü), değiştirilmeden alındı.


3 Boyutlu (3D) Zemin Projeksiyonlu ve Kuşbakışı (BEV) Şerit Takip Modülü (OpenCV + NumPy).

Temel Özellikler
----------------
* Gerçek 3B Zemin Geometrisi (`SeritTakipci3D`): ZED2 kamera iç kalibrasyonu (fx, fy, cx, cy)
  ve montaj eğimiyle beyaz şerit piksellerini ışın-zemin kesişimi (Ray-Plane Intersection)
  üzerinden metre cinsinden 3B araç koordinatlarına `(X_ileri, Y_sol, Z=0)` taşır.
* Yakın Mesafe Yüksek Hassasiyet (`1.4m .. 8.5m`): Uzak ufuk gürültüsünü keser, yakın yolu
  `0.45m` 3B dilimler ve `0.18m` toleranslı 40-iterasyon RANSAC ile hassas şekilde inceler.
* 3B Dönel Kavşak (`TT-37` / Sol Ada Kaldırımı), 3B Engel Koridoru Kontrolü, Pure Pursuit
  direksiyon kontrolü, 3B AR kamera projeksiyonu ve etkileşimli 3B sahne görselleştirmesi.
* `SeritTakipci`: Kalibrasyon aracı ve 2B BEV uyumluluğu için korunmuştur.
"""
from collections import deque
import json
import math
import os
import warnings
import cv2
import numpy as np

try:
    warnings.simplefilter("ignore", np.exceptions.RankWarning)
except AttributeError:
    pass

# Durum sabitleri
IKI_SERIT = "3D IKI SERIT"
TEK_SERIT = "3D TEK SERIT"
YOL_ALANI = "3D YOL ALANI"
KAVSAK = "3D KAVSAK"
TAHMIN = "3D HAFIZA"
KAYIP = "KAYIP"


# ------------------------------------------------------------------
# Pure Pursuit Yardımcıları (ROS bağımsız saf fonksiyonlar)
# ------------------------------------------------------------------
def pure_pursuit_nokta_aci_deg(
    x_bakis_m: float,
    y_bakis_m: float,
    aks_mesafesi_m: float = 1.50,
    kamera_arka_aks_m: float = 0.0,
    aci_kazanc: float = 1.0,
    max_aci_deg: float = 25.0,
) -> float:
    """Arka aks referanslı bisiklet Pure Pursuit direksiyon açısı (derece, REP-103: + sol).

    `pikselden_3d_zemine()` X koordinatını kamera orijininden ileri (`x_bakis_m`),
    Y koordinatını araç merkez çizgisinden sola (`y_bakis_m`, `cam_y_ofset` eklenmiş)
    üretir. Bisiklet modelinde `delta = atan(L * 2*y / ld^2)` formülü ARKA AKS
    (`base_link`) referanslı olduğundan bakış noktası `x_arka = x_bakis_m + kamera_arka_aks_m`
    ile arka aksa taşınır; `ld^2 = x_arka^2 + y_bakis_m^2` hesaplanır.

    Not (`aci_kazanc` / eski `×1.85`): Orijinal `osm.py` hem sabit `aks_mesafesi_m=2.10`
    kullanıyor, hem de sonucu `1.85` ile çarpıp `x_bakis`'i arka aksa taşımıyordu.
    `×1.85` çarpanı muhtemelen ağır EMA yumuşatma (`0.42*ham + 0.58*onceki`, ±4.5°/kare)
    gecikmesini veya çerçeve uyumsuzluğunu telafi etmek için eklenmişti; ancak CARLA
    aracında (`L=1.50 m`, kamera-arka aks ≈ `1.70 m`) sabit yarıçaplı virajda bile
    açıyı ~2.6×–5× büyütüp ±30°'ye doyuruyordu (`kaynak_secici` >12° farkla şeridi
    reddediyordu). Varsayılan `aci_kazanc=1.0` saf kinematik formülü verir.
    """
    x_arka = float(x_bakis_m) + float(kamera_arka_aks_m)
    y = float(y_bakis_m)
    ld2 = max(1.0, x_arka * x_arka + y * y)
    pp_kappa = (2.0 * y) / ld2
    ham_aci = math.degrees(math.atan(float(aks_mesafesi_m) * pp_kappa)) * float(aci_kazanc)
    sinir = abs(float(max_aci_deg))
    return float(max(-sinir, min(sinir, ham_aci)))


def pure_pursuit_egrisi_hesapla(
    hedef_3d,
    aks_mesafesi_m: float = 1.50,
    kamera_arka_aks_m: float = 1.70,
    aci_kazanc: float = 1.0,
    max_aci_deg: float = 25.0,
):
    """3B şerit merkez polinomundan (`y(x_cam) = a*x^2 + b*x + c`) Pure Pursuit açısı üretir.

    Döner: `(ham_aci_deg, x_bakis_m, y_bakis_m)` — `x_bakis_m` görselleştirme (`kamera_ar_ciz`)
    için kamera çerçevesinde kalır; açı hesabı içeride `kamera_arka_aks_m` ile arka aksa taşınır.
    """
    a = float(hedef_3d[0])
    b = float(hedef_3d[1])
    c = float(hedef_3d[2])
    yol_kappa = 2.0 * a
    x_bakis = float(np.clip(5.2 - abs(yol_kappa) * 18.0, 3.2, 5.2))
    y_bakis = a * x_bakis * x_bakis + b * x_bakis + c
    ham_aci = pure_pursuit_nokta_aci_deg(
        x_bakis,
        y_bakis,
        aks_mesafesi_m=aks_mesafesi_m,
        kamera_arka_aks_m=kamera_arka_aks_m,
        aci_kazanc=aci_kazanc,
        max_aci_deg=max_aci_deg,
    )
    if abs(ham_aci) < 1.2 and abs(yol_kappa) < 0.010:
        ham_aci = 0.0
    return ham_aci, x_bakis, y_bakis


def eski_pure_pursuit_aci_deg(x_bakis_m: float, y_bakis_m: float) -> float:
    """Eski osm Pure Pursuit formülü — YALNIZ çevrimdışı karşılaştırma testi içindir.

    Eski kod: `L=2.10 m`, arka aks ofseti yok (`x_arka = x_bakis`), sonuç `×1.85`, ±35° kırpma.
    """
    x = float(x_bakis_m)
    y = float(y_bakis_m)
    pp_kappa = (2.0 * y) / max(1.0, x * x + y * y)
    ham_aci = math.degrees(math.atan(2.10 * pp_kappa)) * 1.85
    return float(max(-35.0, min(35.0, ham_aci)))


class SeritTakipci:
    """CLAHE + Top-Hat beyaz şerit maskeleyici ve 2B BEV yedek takipçi."""

    def __init__(self, ayar_dosyasi="ayarlar.json", hedef_cikis_no=2):
        self.BEV_W = 640
        self.BEV_H = 720
        self.SRC_UST_Y = 0.56
        self.SRC_ALT_Y = 0.96
        self.SRC_UST_X = (0.18, 0.82)
        self.SRC_ALT_X = (0.02, 0.98)

        self.serit_genislik_px = 240.0
        self.merkez_oran = 0.48

        self.tophat_kernel = 11
        self.tophat_min_esik = 13
        self.yan_kontrast_esik = 9.5
        self.min_bilesen_alan = 12
        self.min_bilesen_uzunluk = 9
        self.min_egim = 0.10
        self.max_egim = 6.00
        self.clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))

        self.beyaz_max_sat = 52
        self.kotu_zemin_esik = 0.32

        if ayar_dosyasi and os.path.exists(ayar_dosyasi):
            self._ayarlari_yukle(ayar_dosyasi)

    def _ayarlari_yukle(self, yol):
        try:
            with open(yol, "r", encoding="utf-8") as f:
                veri = json.load(f)
            ust_y = float(veri.get("SRC_UST_Y", self.SRC_UST_Y))
            alt_y = float(veri.get("SRC_ALT_Y", self.SRC_ALT_Y))
            if 0.0 <= ust_y < alt_y - 0.03 <= 1.0:
                self.SRC_UST_Y, self.SRC_ALT_Y = ust_y, alt_y
            if "SRC_UST_X" in veri and len(veri["SRC_UST_X"]) == 2:
                ux0, ux1 = sorted(map(float, veri["SRC_UST_X"]))
                if 0.0 <= ux0 < ux1 <= 1.0:
                    self.SRC_UST_X = (ux0, ux1)
            if "SRC_ALT_X" in veri and len(veri["SRC_ALT_X"]) == 2:
                ax0, ax1 = sorted(map(float, veri["SRC_ALT_X"]))
                if 0.0 <= ax0 < ax1 <= 1.0:
                    self.SRC_ALT_X = (ax0, ax1)
            self.tophat_min_esik = float(veri.get("tophat_min_esik", self.tophat_min_esik))
            self.beyaz_max_sat = int(veri.get("beyaz_max_sat", self.beyaz_max_sat))
            self.serit_genislik_px = float(veri.get("serit_genislik_px", self.serit_genislik_px))
            if "merkez_oran" in veri:
                self.merkez_oran = float(np.clip(float(veri["merkez_oran"]), 0.20, 0.80))
        except Exception:
            pass

    def maske_uret(self, frame, engel_kutulari=None):
        """Gölgeye dayanıklı (CLAHE + Top-Hat + Yanal Kontrast) hassas beyaz şerit maskesi üretir."""
        h, w = frame.shape[:2]
        y0 = int(np.clip(h * self.SRC_UST_Y, 0, max(0, h - 2)))
        y1 = int(np.clip(h * self.SRC_ALT_Y, y0 + 1, h))
        roi = frame[y0:y1, :]
        if roi.size == 0:
            return np.zeros((h, w), np.uint8)

        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        lab = cv2.cvtColor(roi, cv2.COLOR_BGR2LAB)

        L_ham = lab[:, :, 0]
        L_eq = self.clahe.apply(L_ham)
        L = cv2.GaussianBlur(L_eq, (3, 3), 0)

        # Yanal kontrast: ince beyaz şerit çizgisi sağ/solundaki asfalttan belirgin parlaktır
        kv = max(9, int(round(w * 0.028)) | 1)
        yan_min = cv2.erode(L, cv2.getStructuringElement(cv2.MORPH_RECT, (kv, 3)))
        yan_kontrast = L.astype(np.float32) - yan_min.astype(np.float32)

        tk = max(7, int(round(w * 0.017)) | 1)
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (tk, tk))
        tophat = cv2.morphologyEx(L, cv2.MORPH_TOPHAT, k)
        orta = float(np.percentile(tophat, 90))
        esik = float(np.clip(0.45 * orta + 6.0, self.tophat_min_esik, 44.0))

        m_bool = (
            (tophat > esik)
            & (yan_kontrast >= self.yan_kontrast_esik)
            & (L_ham > 105)
            & (hsv[:, :, 1] < self.beyaz_max_sat)
        )

        m = np.zeros(L.shape, np.uint8)
        m[m_bool] = 255

        # Yeşil çim, toprak ve kırmızı-beyaz plastik bariyer komşuluğunu ele
        yesil = cv2.inRange(hsv, (32, 50, 35), (90, 255, 255)) > 0
        kahve = cv2.inRange(hsv, (4, 60, 40), (26, 255, 220)) > 0
        kirmizi1 = cv2.inRange(hsv, (0, 105, 55), (11, 255, 255)) > 0
        kirmizi2 = cv2.inRange(hsv, (167, 105, 55), (180, 255, 255)) > 0
        bariyer = cv2.dilate((kirmizi1 | kirmizi2).astype(np.uint8), np.ones((9, 9), np.uint8)) > 0
        kotu_roi = cv2.blur((yesil | kahve | bariyer).astype(np.float32), (13, 13))
        kotu = np.zeros((h, w), np.float32)
        kotu[y0:y1, :] = kotu_roi

        tam = np.zeros((h, w), np.uint8)
        tam[y0:y1, :] = m
        if engel_kutulari:
            for bx1, by1, bx2, by2 in engel_kutulari:
                pad = 6
                cv2.rectangle(
                    tam,
                    (max(0, int(bx1) - pad), max(0, int(by1) - pad)),
                    (min(w - 1, int(bx2) + pad), min(h - 1, int(by2) + pad)),
                    0,
                    -1,
                )
        return self._bilesen_filtrele(tam, kotu)

    def _bilesen_filtrele(self, ikili, kotu=None):
        """Yatay dur/yaya çizgilerini ve zemin dışı gürültüyü eler; iki şeridi de korur."""
        n, etiket, stat, _ = cv2.connectedComponentsWithStats(ikili, connectivity=8)
        temiz = np.zeros_like(ikili)
        sol_adaylar, sag_adaylar = [], []
        w_ikili = ikili.shape[1]
        olcek = max(0.5, w_ikili / 1280.0)
        min_alan = max(8, int(round(self.min_bilesen_alan * olcek * olcek)))
        min_uz = max(6, int(round(self.min_bilesen_uzunluk * olcek)))

        for i in range(1, n):
            x, y, bw, bh, alan = stat[i]
            if alan < min_alan or max(bw, bh) < min_uz:
                continue
            if min(bw, bh) > int(24 * olcek) and alan > 0.45 * bw * bh:
                continue
            yy, xx = np.nonzero(etiket[y:y + bh, x:x + bw] == i)
            if yy.size == 0:
                continue
            if kotu is not None and float(kotu[yy + y, xx + x].mean()) > self.kotu_zemin_esik:
                continue
            pts = np.column_stack([xx + x, yy + y]).astype(np.float32)
            vx, vy, _, _ = cv2.fitLine(pts, cv2.DIST_L2, 0, 0.01, 0.01).ravel()
            dxdy = float(vx / vy) if abs(float(vy)) > 1e-3 else 99.0
            if abs(dxdy) < self.min_egim or abs(dxdy) > self.max_egim:
                continue
            if (x + bw * 0.5) < (w_ikili * 0.5):
                sol_adaylar.append((i, dxdy))
            else:
                sag_adaylar.append((i, dxdy))

        for grup in (sol_adaylar, sag_adaylar):
            if len(grup) >= 4:
                egimler = np.array([g[1] for g in grup], dtype=np.float32)
                ort, std = float(np.mean(egimler)), float(np.std(egimler))
                for idx, dxdy in grup:
                    if std < 1e-3 or abs((dxdy - ort) / std) <= 2.0:
                        temiz[etiket == idx] = 255
            else:
                for idx, _ in grup:
                    temiz[etiket == idx] = 255
        return temiz


class SeritTakipci3D:
    """
    ZED2 kamera kalibrasyonu ile 3 Boyutlu (`X_ileri, Y_sol, Z=0` metre) şerit takip,
    dönel kavşak ada takibi, Pure Pursuit direksiyon ve 3B sahne oluşturucu.
    """

    def __init__(
        self,
        kalib,
        ayar_dosyasi="ayarlar.json",
        aks_mesafesi_m=1.50,
        kamera_arka_aks_m=1.70,
        aci_kazanc=1.0,
        max_aci_deg=25.0,
    ):
        self.kalib_w = int(kalib.get("width", 640))
        self.kalib_h = int(kalib.get("height", 360))
        self.kalib_fx = float(kalib.get("fx", 262.17))
        self.kalib_fy = float(kalib.get("fy", 262.17))
        self.kalib_cx = float(kalib.get("cx", 325.52))
        self.kalib_cy = float(kalib.get("cy", 180.83))
        self.pitch = float(kalib.get("pitch_rad", math.radians(-3.10)))
        self.cam_h = float(kalib.get("kamera_yukseklik_m", 0.86))
        self.cam_y_ofset = float(kalib.get("kamera_y_ofset_m", 0.06))

        # İşlem çözünürlüğü (640x360 saf ZED2 çözünürlüğünde çok yüksek FPS sağlar)
        self.islem_w = 640
        self.islem_h = 360

        self.maskeci = SeritTakipci(ayar_dosyasi=ayar_dosyasi)
        # Yakın-orta bölgeye odaklan (uzak ufuk çizgisi üstünü kes)
        self.maskeci.SRC_UST_Y = max(0.56, self.maskeci.SRC_UST_Y)
        self.maskeci.SRC_ALT_Y = min(0.97, max(0.92, self.maskeci.SRC_ALT_Y))
        self.merkez_oran = 0.48  # 0.50 = tam şerit ortası, <0.50 hafif sol (bariyerden güvenli pay)

        # 3B Analiz Menzili (Metre) -> Uzak gürültüyü yoksayıp yakın şeritleri hassas inceler
        self.MIN_X_M = 1.40
        self.MAX_X_M = 8.50
        self.MAX_Y_M = 4.40

        # 3B Şerit Durumu ve Fiziksel Araç Parametreleri
        self.sol_3d = None
        self.sag_3d = None
        self.serit_genislik_m = 2.90
        self._gen_ornekler = []
        self.baslangic_genislik_m = None
        self.aks_mesafesi_m = float(aks_mesafesi_m)
        self.kamera_arka_aks_m = float(kamera_arka_aks_m)
        self.aci_kazanc = float(aci_kazanc)
        self.max_aci_deg = float(max_aci_deg)
        self._onceki_direksiyon = 0.0
        self.kayip_sayac = 0
        self.HAFIZA_KARE = 25

        self.durum = KAYIP
        self.guven = 0.0
        self.viraj_yonu = "DUZ"
        self.viraj_siddeti = 0.0
        self.son_noktalar_3d = np.empty((0, 3), dtype=np.float32)
        self.arac_izi = deque(maxlen=250)

        # Dönel Kavşak (TT-37) Durumu
        self.kavsak_modu = False
        self.kavsak_kare = 0
        self.iki_iyi_sayac = 0
        self.son_ada_3d = None

        # 3B Sanal Kamera Açıları (Sağ Panel)
        self.cam3d_yaw = 0.0
        self.cam3d_pitch = 0.46
        self.cam3d_mesafe = 8.6

    def pp_parametreleri_ayarla(
        self,
        aks_mesafesi_m=None,
        kamera_arka_aks_m=None,
        aci_kazanc=None,
        max_aci_deg=None,
    ):
        """Pure Pursuit fiziksel araç parametrelerini günceller."""
        if aks_mesafesi_m is not None and float(aks_mesafesi_m) > 0.0:
            self.aks_mesafesi_m = float(aks_mesafesi_m)
        if kamera_arka_aks_m is not None and float(kamera_arka_aks_m) >= 0.0:
            self.kamera_arka_aks_m = float(kamera_arka_aks_m)
        if aci_kazanc is not None and float(aci_kazanc) > 0.0:
            self.aci_kazanc = float(aci_kazanc)
        if max_aci_deg is not None and float(max_aci_deg) > 0.0:
            self.max_aci_deg = float(max_aci_deg)

    def _olcekli_kamera(self, w, h):
        sx = float(w) / max(1, self.kalib_w)
        sy = float(h) / max(1, self.kalib_h)
        return self.kalib_fx * sx, self.kalib_fy * sy, self.kalib_cx * sx, self.kalib_cy * sy

    # ------------------------------------------------------------------
    # 1. GERÇEK 3B GEOMETRİ: 2D Piksel <-> 3D Araç Zemini (X_ileri, Y_sol, Z)
    # ------------------------------------------------------------------
    def pikselden_3d_zemine(self, u, v, w=None, h=None, tum_aralik=False):
        """
        Kamera piksellerini `(u, v)` Z=0 zemin düzlemindeki gerçek 3B araç koordinatlarına
        `(X_ileri, Y_sol)` (metre) dönüştürür. Sağ-el kuralı tam korunur.
        """
        w = self.islem_w if w is None else w
        h = self.islem_h if h is None else h
        fx, fy, cx, cy = self._olcekli_kamera(w, h)

        u = np.asarray(u, dtype=np.float32)
        v = np.asarray(v, dtype=np.float32)
        x_c = (u - cx) / fx
        y_c = (v - cy) / fy
        z_c = np.ones_like(x_c)

        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        dx = cp * z_c - sp * y_c
        dy = -x_c
        dz = -sp * z_c - cp * y_c

        gecerli = dz < -0.022
        X = np.zeros_like(dx)
        Y = np.zeros_like(dy)
        t = np.zeros_like(dx)
        t[gecerli] = -self.cam_h / dz[gecerli]
        X[gecerli] = t[gecerli] * dx[gecerli]
        Y[gecerli] = t[gecerli] * dy[gecerli] + self.cam_y_ofset

        if tum_aralik:
            aralik = gecerli & (X >= 0.8) & (X <= 16.0) & (np.abs(Y) <= 8.0)
            return X, Y, aralik

        aralik = gecerli & (X >= self.MIN_X_M) & (X <= self.MAX_X_M) & (np.abs(Y) <= self.MAX_Y_M)
        return X[aralik], Y[aralik]

    def piksel_nokta_3d(self, u, v, w, h):
        """Tek bir piksel noktasının (örn. engel alt merkezi) 3B `(X_m, Y_m)` zemin karşılığını döndürür."""
        X, Y, ok = self.pikselden_3d_zemine([u], [v], w=w, h=h, tum_aralik=True)
        if bool(ok[0]):
            return float(X[0]), float(Y[0])
        return None, None

    def dunyadan_piksele(self, X, Y, Z=None, w=None, h=None):
        """3B araç koordinatlarını `(X_ileri, Y_sol, Z_yukari)` kamera görüntüsüne projekte eder."""
        w = self.islem_w if w is None else w
        h = self.islem_h if h is None else h
        fx, fy, cx, cy = self._olcekli_kamera(w, h)

        X = np.asarray(X, dtype=np.float32)
        Y = np.asarray(Y, dtype=np.float32)
        Z = np.zeros_like(X, dtype=np.float32) if Z is None else np.asarray(Z, dtype=np.float32)

        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        dz = Z - self.cam_h
        dy = Y - self.cam_y_ofset

        x_c = -dy
        y_c = -sp * X - cp * dz
        z_c = cp * X - sp * dz

        ok = z_c > 0.45
        if not np.any(ok):
            return np.empty((0, 2), dtype=np.int32)
        u = cx + fx * (x_c[ok] / z_c[ok])
        v = cy + fy * (y_c[ok] / z_c[ok])
        icinde = (u >= -w * 0.35) & (u <= w * 1.35) & (v >= h * 0.35) & (v <= h * 1.08)
        return np.column_stack([u[icinde], v[icinde]]).astype(np.int32)

    # ------------------------------------------------------------------
    # 2. HASSAS 3B ŞERİT UYDURMA, KAVŞAK VE ENGEL KORİDORU
    # ------------------------------------------------------------------
    @staticmethod
    def _eval3d(fit, X):
        return fit[0] * X * X + fit[1] * X + fit[2]

    def _ransac_fit_3d(self, xs, ys):
        if len(xs) < 18:
            return None, 0.0
        yayilim_m = float(xs.max() - xs.min())
        if yayilim_m < 1.25:
            return None, 0.0

        derece = 2 if (yayilim_m > 2.6 and len(xs) >= 36) else 1
        ornek_say = derece + 1
        if len(xs) < ornek_say:
            return None, 0.0

        en_iyi = None
        en_cok = 0
        rng = np.random.default_rng(42)

        for _ in range(40):
            sec = rng.choice(len(xs), size=ornek_say, replace=False)
            try:
                aday = np.polyfit(xs[sec], ys[sec], derece)
            except np.linalg.LinAlgError:
                continue
            ic = np.abs(np.polyval(aday, xs) - ys) < 0.18  # 18 cm hassas 3B iç nokta toleransı
            c = int(ic.sum())
            if c > en_cok:
                en_cok = c
                en_iyi = ic

        if en_iyi is not None and en_cok >= 14:
            xs, ys = xs[en_iyi], ys[en_iyi]

        fit = np.polyfit(xs, ys, derece)
        if derece == 1:
            fit = np.array([0.0, fit[0], fit[1]], dtype=np.float64)
        elif abs(fit[0]) < 0.0018:
            f1 = np.polyfit(xs, ys, 1)
            fit = np.array([0.0, f1[0], f1[1]], dtype=np.float64)
        elif abs(fit[0]) > 0.055:
            # Aşırı parabolik bükülmeyi yumuşak şekilde fiziksel viraj sınırına (min R~9m) kırp
            a_sinir = math.copysign(0.055, float(fit[0]))
            kalan_y = ys - a_sinir * xs * xs
            b1, c1 = np.polyfit(xs, kalan_y, 1)
            fit = np.array([a_sinir, float(b1), float(c1)], dtype=np.float64)

        guven = float(min(1.0, len(xs) / 220.0) * min(1.0, yayilim_m / 5.2))
        return fit, guven

    def kavsak_modu_ayarla(self, acik):
        self.kavsak_modu = bool(acik)
        self.kavsak_kare = 0
        self.iki_iyi_sayac = 0
        if not acik:
            self.son_ada_3d = None

    def _ada_kaldirimi_3d(self, kucuk_bgr):
        """Dönel kavşakta sol ortadaki yeşil adanın iç bordür sınırını 3B zemine taşır."""
        h, w = kucuk_bgr.shape[:2]
        hsv = cv2.cvtColor(kucuk_bgr, cv2.COLOR_BGR2HSV)
        yesil = cv2.inRange(hsv, (24, 30, 25), (96, 255, 255))
        yesil = cv2.morphologyEx(yesil, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))

        y_bas = int(np.clip(h * 0.58, 0, h - 2))
        y_bit = int(np.clip(h * 0.96, y_bas + 1, h))
        x_max = int(w * 0.46)

        us, vs = [], []
        for y in range(y_bas, y_bit, 2):
            nz = np.flatnonzero(yesil[y, :x_max])
            if nz.size >= 4:
                us.append(float(nz[-1] + 6.0))
                vs.append(float(y))
        if len(us) < 12:
            return None, 0.0

        X, Y = self.pikselden_3d_zemine(us, vs, w=w, h=h)
        ok = (Y > -0.4) & (Y < 3.8)
        X, Y = X[ok], Y[ok]
        if len(X) < 12:
            return None, 0.0
        return self._ransac_fit_3d(X, Y)

    def _normal_oteleme(self, fit, ofset_m):
        """3B şerit eğrisini `1.5m .. 8.5m` aralığında eğriye dik (normal) yönde `ofset_m` öteler."""
        xs_n = np.linspace(self.MIN_X_M, self.MAX_X_M, 22)
        ys_n = self._eval3d(fit, xs_n)
        egim = 2.0 * fit[0] * xs_n + fit[1]
        norm = np.sqrt(1.0 + egim * egim)
        nx = xs_n - (egim / norm) * ofset_m
        ny = ys_n + (1.0 / norm) * ofset_m
        ok = (nx >= 0.8) & (nx <= 9.5)
        if int(ok.sum()) < 6:
            d = fit.copy()
            d[2] += ofset_m
            return d
        deg = 2 if abs(fit[0]) >= 0.002 else 1
        f = np.polyfit(nx[ok], ny[ok], deg)
        diger = np.array(f, dtype=np.float64) if deg == 2 else np.array([0.0, f[0], f[1]], dtype=np.float64)
        x_k = np.linspace(1.8, 8.2, 10)
        fark = (self._eval3d(diger, x_k) - self._eval3d(fit, x_k)) * np.sign(ofset_m)
        if np.any(fark < abs(ofset_m) * 0.65):
            diger = fit.copy()
            diger[2] += ofset_m
        return diger

    def koridorda_mi_3d(self, x_m, y_m):
        """`(x_m, y_m)` 3B zemin noktasının takip edilen şeridin içinde olup olmadığını kontrol eder."""
        if x_m is None or y_m is None:
            return False
        if not (0.8 <= x_m <= 8.8):
            return False
        if self.sol_3d is not None and self.sag_3d is not None:
            x_ref = float(np.clip(x_m, self.MIN_X_M, self.MAX_X_M))
            sol_y = float(self._eval3d(self.sol_3d, x_ref))
            sag_y = float(self._eval3d(self.sag_3d, x_ref))
            # Şerit çizgilerinin hemen dışındaki bariyer/sandalye/park araçlarını dışla
            return (sag_y + 0.12) <= y_m <= (sol_y - 0.05)
        return abs(y_m) <= 1.15

    def guncelle(self, frame_bgr, engel_kutulari=None, telemetri=None):
        """Kareyi 3B zemin nokta bulutuna çevirir ve 3B şerit/Pure Pursuit durumunu günceller."""
        fh, fw = frame_bgr.shape[:2]
        if fw != self.islem_w or fh != self.islem_h:
            kucuk = cv2.resize(frame_bgr, (self.islem_w, self.islem_h))
            sx = self.islem_w / float(fw)
            sy = self.islem_h / float(fh)
            olcekli_kutular = (
                [(x1 * sx, y1 * sy, x2 * sx, y2 * sy) for x1, y1, x2, y2 in engel_kutulari]
                if engel_kutulari
                else None
            )
        else:
            kucuk = frame_bgr
            olcekli_kutular = engel_kutulari

        if telemetri and telemetri.get("konum") is not None:
            self.arac_izi.append(telemetri["konum"])

        maske = self.maskeci.maske_uret(kucuk, engel_kutulari=olcekli_kutular)
        vs, us = maske.nonzero()

        if len(us) > 0:
            X, Y = self.pikselden_3d_zemine(us, vs, w=self.islem_w, h=self.islem_h)
        else:
            X, Y = np.empty(0, dtype=np.float32), np.empty(0, dtype=np.float32)

        if len(X) > 0:
            adim = max(1, len(X) // 850)
            self.son_noktalar_3d = np.column_stack([X[::adim], Y[::adim], np.zeros_like(X[::adim])])
        else:
            self.son_noktalar_3d = np.empty((0, 3), dtype=np.float32)

        ref_gen = self.baslangic_genislik_m or self.serit_genislik_m

        # Yakın bölgede (X <= 5.6m) sol (+Y) ve sağ (-Y) iç şerit tabanlarını bul
        sol_taban_y = sag_taban_y = None
        if len(X) >= 16:
            yakin = X <= 5.6
            y_ust_sinir = min(3.8, ref_gen * 1.25)
            merkez_y = (
                0.5 * (float(self._eval3d(self.sol_3d, 2.8)) + float(self._eval3d(self.sag_3d, 2.8)))
                if (self.sol_3d is not None and self.kayip_sayac < 8)
                else -0.35
            )
            yakin_sol = Y[yakin & (Y > max(-0.15, merkez_y + 0.35)) & (Y < y_ust_sinir)]
            yakin_sag = Y[yakin & (Y < min(0.15, merkez_y - 0.35)) & (Y > -y_ust_sinir)]
            if len(yakin_sol) >= 5:
                sol_taban_y = float(np.percentile(yakin_sol, 25))
            if len(yakin_sag) >= 5:
                sag_taban_y = float(np.percentile(yakin_sag, 75))

        def _serit_izle_3d(taban_y, onceki_fit, sol_mu):
            """`1.4m .. 8.5m` arasında `0.45m` ince 3B dilimlerle küme seçerek şeridi takip eder."""
            if len(X) < 16:
                return None, 0.0
            if taban_y is None and onceki_fit is not None and self.kayip_sayac < 8:
                taban_y = float(self._eval3d(onceki_fit, 2.8))
            if taban_y is None:
                return None, 0.0
            if sol_mu and taban_y > 3.9:
                return None, 0.0
            if (not sol_mu) and taban_y < -3.9:
                return None, 0.0

            secilen_x, secilen_y = [], []
            y_iz = taban_y
            dy_dx = float(2.0 * onceki_fit[0] * 2.8 + onceki_fit[1]) if onceki_fit is not None else 0.0
            bos = 0
            for x0 in np.arange(self.MIN_X_M, self.MAX_X_M, 0.45):
                x1 = min(self.MAX_X_M, x0 + 0.60)
                koridor = 0.58 + 0.22 * min(abs(dy_dx), 1.3) + 0.08 * min(bos, 4)
                dilim = (X >= x0) & (X <= x1) & (np.abs(Y - y_iz) < koridor)
                if np.count_nonzero(dilim) >= 3:
                    xs_d, ys_d = X[dilim], Y[dilim]
                    # Dilim içinde komşu şerit kümesi varsa y_iz'e en yakın kümeyi seç
                    sirali_y = np.sort(ys_d)
                    kopuk = np.flatnonzero(np.diff(sirali_y) > 0.32)
                    if kopuk.size > 0:
                        sinirlar = np.concatenate([[0], kopuk + 1, [len(sirali_y)]])
                        en_iyi_m = None
                        en_kucuk_d = 1e9
                        en_aralik = (sirali_y[0], sirali_y[-1])
                        for k in range(len(sinirlar) - 1):
                            p = sirali_y[sinirlar[k]:sinirlar[k + 1]]
                            if len(p) < 2:
                                continue
                            m = float(np.median(p))
                            if abs(m - y_iz) < en_kucuk_d:
                                en_kucuk_d = abs(m - y_iz)
                                en_iyi_m = m
                                en_aralik = (p[0] - 0.05, p[-1] + 0.05)
                        if en_iyi_m is not None:
                            kume_mask = (ys_d >= en_aralik[0]) & (ys_d <= en_aralik[1])
                            xs_d, ys_d = xs_d[kume_mask], ys_d[kume_mask]
                            y_yeni = en_iyi_m
                        else:
                            y_yeni = float(np.median(ys_d))
                    else:
                        y_yeni = float(np.median(ys_d))

                    yeni_egim = (y_yeni - y_iz) / 0.45
                    dy_dx = 0.50 * dy_dx + 0.50 * float(np.clip(yeni_egim, -1.2, 1.2))
                    y_iz = y_yeni
                    secilen_x.append(xs_d)
                    secilen_y.append(ys_d)
                    bos = 0
                else:
                    y_iz += dy_dx * 0.45
                    dy_dx *= 0.92
                    bos += 1
                    if bos >= 6:
                        break
            if not secilen_x:
                return None, 0.0
            return self._ransac_fit_3d(np.concatenate(secilen_x), np.concatenate(secilen_y))

        sol_fit, gs = _serit_izle_3d(sol_taban_y, self.sol_3d, True)
        sag_fit, gg = _serit_izle_3d(sag_taban_y, self.sag_3d, False)

        yeni_sol = yeni_sag = None

        # Dönel kavşak modunda sol ada bordürünü 3B takip et
        if self.kavsak_modu:
            self.kavsak_kare += 1
            ada_fit, ada_g = self._ada_kaldirimi_3d(kucuk)
            if ada_fit is not None:
                self.son_ada_3d = ada_fit.copy() if self.son_ada_3d is None else (0.65 * ada_fit + 0.35 * self.son_ada_3d)
                yeni_sol = self.son_ada_3d.copy()
                yeni_sag = self._normal_oteleme(yeni_sol, -ref_gen)
                self.durum = KAVSAK
                self.guven = max(0.45, ada_g)
            elif self.son_ada_3d is not None and self.kavsak_kare < 180:
                yeni_sol = self.son_ada_3d.copy()
                yeni_sag = self._normal_oteleme(yeni_sol, -ref_gen)
                self.durum = KAVSAK
                self.guven = 0.55

            # Çıkışta kararlı çift beyaz şerit görülünce normal 3B moda dön
            if self.kavsak_kare > 45 and sol_fit is not None and sag_fit is not None:
                gen_c = self._eval3d(sol_fit, np.array([2.5, 5.0, 7.5])) - self._eval3d(sag_fit, np.array([2.5, 5.0, 7.5]))
                if np.all((gen_c > 1.9) & (gen_c < 4.0)) and min(gs, gg) >= 0.45:
                    self.iki_iyi_sayac += 1
                    if self.iki_iyi_sayac >= 10:
                        self.kavsak_modu_ayarla(False)
                else:
                    self.iki_iyi_sayac = 0
            elif self.kavsak_kare > 260:
                self.kavsak_modu_ayarla(False)

        # Normal 3B İki Şerit / Tek Şerit Kararı
        if yeni_sol is None and sol_fit is not None and sag_fit is not None:
            x_test = np.array([2.2, 4.8, 7.6])
            genler = self._eval3d(sol_fit, x_test) - self._eval3d(sag_fit, x_test)
            lo = 1.85 if self.baslangic_genislik_m is None else self.baslangic_genislik_m * 0.70
            hi = 3.95 if self.baslangic_genislik_m is None else self.baslangic_genislik_m * 1.30
            if np.all(genler > lo) and np.all(genler < hi):
                ws, wg = max(0.12, gs) ** 2, max(0.12, gg) ** 2
                a_ort = (ws * sol_fit[0] + wg * sag_fit[0]) / (ws + wg)
                b_ort = (ws * sol_fit[1] + wg * sag_fit[1]) / (ws + wg)
                x_ref = 3.0
                c_sol = float(self._eval3d(sol_fit, x_ref)) - (a_ort * x_ref * x_ref + b_ort * x_ref)
                c_sag = float(self._eval3d(sag_fit, x_ref)) - (a_ort * x_ref * x_ref + b_ort * x_ref)
                yeni_sol = np.array([a_ort, b_ort, c_sol], dtype=np.float64)
                yeni_sag = np.array([a_ort, b_ort, c_sag], dtype=np.float64)

                med_gen = float(np.median(genler))
                self.serit_genislik_m = 0.82 * self.serit_genislik_m + 0.18 * med_gen
                if self.baslangic_genislik_m is None or len(self._gen_ornekler) < 18:
                    self._gen_ornekler.append(med_gen)
                    self.baslangic_genislik_m = float(np.median(self._gen_ornekler))
                self.durum = IKI_SERIT
                self.guven = float(min(gs, gg))

        if yeni_sol is None and (sol_fit is not None or sag_fit is not None):
            ofset = self.baslangic_genislik_m or self.serit_genislik_m
            if sag_fit is not None and (sol_fit is None or gg >= gs):
                yeni_sag = sag_fit
                yeni_sol = self._normal_oteleme(sag_fit, +ofset)
                self.guven = float(gg * 0.82)
            else:
                yeni_sol = sol_fit
                yeni_sag = self._normal_oteleme(sol_fit, -ofset)
                self.guven = float(gs * 0.82)
            self.durum = TEK_SERIT

        if yeni_sol is not None:
            self.kayip_sayac = 0
            x_k = np.linspace(1.8, 8.0, 10)
            gen_k = self._eval3d(yeni_sol, x_k) - self._eval3d(yeni_sag, x_k)
            ref_w = self.baslangic_genislik_m or self.serit_genislik_m
            if np.any(gen_k < ref_w * 0.60) or np.any(gen_k > ref_w * 1.45):
                if gg >= gs:
                    yeni_sol = yeni_sag.copy()
                    yeni_sol[2] += ref_w
                else:
                    yeni_sag = yeni_sol.copy()
                    yeni_sag[2] -= ref_w

            # Ani yanal sıçrama koruması (maksimum 0.45m/kare)
            if self.sol_3d is not None:
                eski_m = 0.5 * (float(self._eval3d(self.sol_3d, 2.5)) + float(self._eval3d(self.sag_3d, 2.5)))
                yeni_m = 0.5 * (float(self._eval3d(yeni_sol, 2.5)) + float(self._eval3d(yeni_sag, 2.5)))
                fark = yeni_m - eski_m
                if abs(fark) > 0.45:
                    duz = fark - math.copysign(0.45, fark)
                    yeni_sol = yeni_sol.copy()
                    yeni_sag = yeni_sag.copy()
                    yeni_sol[2] -= duz
                    yeni_sag[2] -= duz

            egri_buyukluk = max(abs(yeni_sol[0]), abs(yeni_sag[0]))
            ema = 0.52 if egri_buyukluk > 0.012 else 0.30
            if self.sol_3d is None:
                self.sol_3d, self.sag_3d = yeni_sol, yeni_sag
            else:
                self.sol_3d = ema * yeni_sol + (1.0 - ema) * self.sol_3d
                self.sag_3d = ema * yeni_sag + (1.0 - ema) * self.sag_3d
        else:
            self.kayip_sayac += 1
            if self.sol_3d is not None and self.kayip_sayac <= self.HAFIZA_KARE:
                self.durum = TAHMIN
                self.guven = max(0.1, self.guven * 0.88)
            else:
                self.durum = KAYIP
                self.guven = 0.0
                self.sol_3d = self.sag_3d = None
                return self._sonuc_olustur(0.0, 0.0, 999.0)

        # 3B Hedef Merkez Eğrisi, Gerçek Yol Eğriliği ve Pure Pursuit Direksiyon
        hedef_3d = (1.0 - self.merkez_oran) * self.sol_3d + self.merkez_oran * self.sag_3d
        yol_kappa = float(2.0 * hedef_3d[0])
        yaricap_m = 999.0 if abs(yol_kappa) < 1e-3 else min(999.0, abs(1.0 / yol_kappa))
        self.viraj_siddeti = float(np.clip(abs(yol_kappa) / 0.08, 0.0, 1.0))
        if yol_kappa > 0.014:
            self.viraj_yonu = "SOLA"
        elif yol_kappa < -0.014:
            self.viraj_yonu = "SAGA"
        else:
            self.viraj_yonu = "DUZ"

        ham_aci, x_bakis, y_bakis = pure_pursuit_egrisi_hesapla(
            hedef_3d,
            aks_mesafesi_m=self.aks_mesafesi_m,
            kamera_arka_aks_m=self.kamera_arka_aks_m,
            aci_kazanc=self.aci_kazanc,
            max_aci_deg=self.max_aci_deg,
        )
        cte_m = float(self._eval3d(hedef_3d, 2.6))

        hedef_aci = 0.42 * ham_aci + 0.58 * self._onceki_direksiyon
        adim_aci = float(np.clip(hedef_aci - self._onceki_direksiyon, -4.5, 4.5))
        direksiyon = self._onceki_direksiyon + adim_aci
        self._onceki_direksiyon = direksiyon
        return self._sonuc_olustur(direksiyon, cte_m, yaricap_m, x_bakis=x_bakis, y_bakis=y_bakis)

    def _sonuc_olustur(self, direksiyon, cte_m, yaricap_m, x_bakis=4.5, y_bakis=0.0):
        return {
            "bulundu": self.durum != KAYIP and self.sol_3d is not None,
            "durum": self.durum,
            "guven": self.guven,
            "direksiyon": direksiyon,
            "cte_m": cte_m,
            "yaricap_m": yaricap_m,
            "genislik_m": self.baslangic_genislik_m or self.serit_genislik_m,
            "viraj_yonu": self.viraj_yonu,
            "viraj_siddeti": self.viraj_siddeti,
            "x_bakis": x_bakis,
            "y_bakis": y_bakis,
        }

    # ------------------------------------------------------------------
    # 3. GÖRSELLEŞTİRME: SOL = 3B AR KAMERA, SAĞ = CANLI 3B SAHNE
    # ------------------------------------------------------------------
    def kamera_ar_ciz(self, frame_bgr, sonuc):
        """3B şerit koridorunu, metre cetvelini ve Pure Pursuit yayını kamera karesine projekte eder."""
        h, w = frame_bgr.shape[:2]
        cikti = frame_bgr.copy()
        if self.sol_3d is None:
            return cikti

        katman = np.zeros_like(cikti)
        xs = np.linspace(self.MIN_X_M, self.MAX_X_M, 34, dtype=np.float32)
        sol_y = self._eval3d(self.sol_3d, xs)
        sag_y = self._eval3d(self.sag_3d, xs)
        ort_y = (1.0 - self.merkez_oran) * sol_y + self.merkez_oran * sag_y

        p_sol = self.dunyadan_piksele(xs, sol_y, w=w, h=h)
        p_sag = self.dunyadan_piksele(xs, sag_y, w=w, h=h)
        p_ort = self.dunyadan_piksele(xs, ort_y, w=w, h=h)

        renk_harita = {
            IKI_SERIT: (0, 205, 85),
            TEK_SERIT: (0, 195, 220),
            KAVSAK: (255, 80, 200),
            TAHMIN: (0, 140, 255),
        }
        renk = renk_harita.get(self.durum, (0, 180, 90))

        if len(p_sol) >= 2 and len(p_sag) >= 2:
            poly = np.vstack([p_sol, np.flipud(p_sag)])
            cv2.fillPoly(katman, [poly], renk)

        # 3m, 5m ve 8m gerçek 3B zemin mesafe basamakları
        for d in (3.0, 5.0, 8.0):
            ys_d = np.array([self._eval3d(self.sag_3d, d), self._eval3d(self.sol_3d, d)], dtype=np.float32)
            pts_d = self.dunyadan_piksele(np.array([d, d], dtype=np.float32), ys_d, w=w, h=h)
            if len(pts_d) == 2:
                cv2.line(katman, tuple(pts_d[0]), tuple(pts_d[1]), (255, 255, 160), 1, cv2.LINE_AA)
                cv2.putText(cikti, f"{int(d)}m", (int(pts_d[0][0]) + 4, int(pts_d[0][1])),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 160), 1)

        if len(p_sol) >= 2:
            cv2.polylines(katman, [p_sol], False, (255, 255, 255), 3, cv2.LINE_AA)
        if len(p_sag) >= 2:
            cv2.polylines(katman, [p_sag], False, (255, 255, 255), 3, cv2.LINE_AA)
        if len(p_ort) >= 2:
            cv2.polylines(katman, [p_ort], False, (0, 0, 255), 3, cv2.LINE_AA)

        # 3B Pure Pursuit yönlendirme yayı ve ileri bakış halkası
        xb = float(sonuc.get("x_bakis", 4.5))
        yb = float(sonuc.get("y_bakis", 0.0))
        yay_x = np.linspace(1.3, xb, 18, dtype=np.float32)
        t = (yay_x - 1.3) / max(0.5, xb - 1.3)
        yay_y = (t * t) * yb
        p_yay = self.dunyadan_piksele(yay_x, yay_y, w=w, h=h)
        if len(p_yay) >= 2:
            cv2.polylines(katman, [p_yay], False, (255, 255, 0), 2, cv2.LINE_AA)
        p_hedef = self.dunyadan_piksele([xb], [yb], w=w, h=h)
        if len(p_hedef) == 1:
            hx, hy = int(p_hedef[0][0]), int(p_hedef[0][1])
            cv2.circle(katman, (hx, hy), 7, (255, 255, 0), -1)
            cv2.circle(katman, (hx, hy), 10, (255, 255, 255), 2)

        return cv2.addWeighted(cikti, 1.0, katman, 0.34, 0)

    def sahne_3d_ciz(self, gen=640, yuk=360, sonuc=None, engeller_3d=None, isiklar_3d=None, tabelalar_3d=None):
        """Döndürülebilir 3B perspektif sahnede şeritleri, aracı, ışıkları, tabelaları ve engelleri çizer."""
        tuval = np.full((yuk, gen, 3), (18, 20, 26), dtype=np.uint8)

        cy, sy = math.cos(self.cam3d_yaw), math.sin(self.cam3d_yaw)
        cp, sp = math.cos(self.cam3d_pitch), math.sin(self.cam3d_pitch)
        hedef = np.array([4.6, 0.0, 0.0], dtype=np.float32)
        cam_pos = hedef + np.array([
            -self.cam3d_mesafe * cp * cy,
            -self.cam3d_mesafe * cp * sy,
            self.cam3d_mesafe * sp + 1.1,
        ], dtype=np.float32)

        ileri = hedef - cam_pos
        ileri /= max(1e-6, float(np.linalg.norm(ileri)))
        dunya_yukari = np.array([0.0, 0.0, 1.0], dtype=np.float32)
        sag = np.cross(ileri, dunya_yukari)
        sag /= max(1e-6, float(np.linalg.norm(sag)))
        yukari = np.cross(sag, ileri)

        f3d = gen * 0.86
        cx3, cy3 = gen * 0.5, yuk * 0.58

        def proj(pts_xyz):
            pts = np.asarray(pts_xyz, dtype=np.float32).reshape(-1, 3)
            rel = pts - cam_pos
            z_c = rel @ ileri
            x_c = rel @ sag
            y_c = -(rel @ yukari)
            ok = z_c > 0.3
            if not np.any(ok):
                return np.empty((0, 2), dtype=np.int32), ok
            u = cx3 + f3d * (x_c[ok] / z_c[ok])
            v = cy3 + f3d * (y_c[ok] / z_c[ok])
            return np.column_stack([u, v]).astype(np.int32), ok

        # 1. 3B zemin metre ızgarası (X: 0..9m, Y: -5..+5m)
        for xm in range(0, 10, 2):
            p, _ = proj([[float(xm), -5.0, 0.0], [float(xm), 5.0, 0.0]])
            if len(p) == 2:
                cv2.line(tuval, tuple(p[0]), tuple(p[1]), (40, 44, 54), 1, cv2.LINE_AA)
                cv2.putText(tuval, f"{xm}m", (int(p[1][0]) + 3, int(p[1][1])),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.34, (115, 125, 140), 1)
        for ym in range(-4, 5, 2):
            p, _ = proj([[0.0, float(ym), 0.0], [9.0, float(ym), 0.0]])
            if len(p) == 2:
                cv2.line(tuval, tuple(p[0]), tuple(p[1]), (34, 38, 48), 1, cv2.LINE_AA)

        # 2. 3B beyaz şerit nokta bulutu
        if len(self.son_noktalar_3d) > 0:
            p_pts, _ = proj(self.son_noktalar_3d)
            ic = (p_pts[:, 0] >= 0) & (p_pts[:, 0] < gen) & (p_pts[:, 1] >= 0) & (p_pts[:, 1] < yuk)
            p_ic = p_pts[ic]
            tuval[p_ic[:, 1], p_ic[:, 0]] = (120, 210, 255)

        # 3. 3B şerit poligonu ve merkez yörüngesi
        if self.sol_3d is not None:
            xs = np.linspace(1.0, self.MAX_X_M, 30, dtype=np.float32)
            sol_y = self._eval3d(self.sol_3d, xs)
            sag_y = self._eval3d(self.sag_3d, xs)
            ort_y = (1.0 - self.merkez_oran) * sol_y + self.merkez_oran * sag_y
            z0 = np.zeros_like(xs)

            p_sol, _ = proj(np.column_stack([xs, sol_y, z0]))
            p_sag, _ = proj(np.column_stack([xs, sag_y, z0]))
            p_ort, _ = proj(np.column_stack([xs, ort_y, z0 + 0.03]))

            if len(p_sol) >= 2 and len(p_sag) >= 2:
                yol_katman = tuval.copy()
                poly = np.vstack([p_sol, np.flipud(p_sag)])
                cv2.fillPoly(yol_katman, [poly], (0, 145, 65))
                tuval = cv2.addWeighted(yol_katman, 0.36, tuval, 0.64, 0)

            if len(p_sol) >= 2:
                cv2.polylines(tuval, [p_sol], False, (255, 255, 255), 2, cv2.LINE_AA)
            if len(p_sag) >= 2:
                cv2.polylines(tuval, [p_sag], False, (255, 255, 255), 2, cv2.LINE_AA)
            if len(p_ort) >= 2:
                cv2.polylines(tuval, [p_ort], False, (0, 0, 255), 2, cv2.LINE_AA)

        # 4. 3B yakın engeller (araç / yaya / koni kutuları)
        if engeller_3d:
            for xm, ym, sinif, koridorda in engeller_3d:
                if xm is None or ym is None or xm > 9.5:
                    continue
                gx = 0.90 if sinif in ("car", "truck", "bus") else 0.30
                gy = 0.75 if sinif in ("car", "truck", "bus") else 0.25
                gz = 1.25 if sinif in ("car", "truck", "bus") else 1.55
                kutu = np.array([
                    [xm - gx, ym - gy, 0.0], [xm + gx, ym - gy, 0.0], [xm + gx, ym + gy, 0.0], [xm - gx, ym + gy, 0.0],
                    [xm - gx, ym - gy, gz],  [xm + gx, ym - gy, gz],  [xm + gx, ym + gy, gz],  [xm - gx, ym + gy, gz],
                ], dtype=np.float32)
                pk, _ = proj(kutu)
                c = (0, 0, 255) if koridorda else (0, 200, 120)
                if len(pk) == 8:
                    for a, b in ((0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7)):
                        cv2.line(tuval, tuple(pk[a]), tuple(pk[b]), c, 2, cv2.LINE_AA)
                    cv2.putText(tuval, f"{sinif} {xm:.1f}m", (int(pk[4][0]), max(15, int(pk[4][1]) - 4)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.35, c, 1)

        # 5. 3B trafik ışığı direkleri (Sol / Orta / Sağ)
        if isiklar_3d:
            renk_map = {"KIRMIZI": (0, 0, 255), "SARI": (0, 215, 255), "YESIL": (0, 255, 0), "BELIRSIZ": (175, 175, 175)}
            for xm, ym, zm, irenk in isiklar_3d:
                p_direk, _ = proj([[xm, ym, 0.0], [xm, ym, zm]])
                if len(p_direk) == 2:
                    c = renk_map.get(irenk, (0, 220, 255))
                    cv2.line(tuval, tuple(p_direk[0]), tuple(p_direk[1]), (160, 165, 175), 2, cv2.LINE_AA)
                    cv2.circle(tuval, tuple(p_direk[1]), 6, c, -1)
                    cv2.circle(tuval, tuple(p_direk[1]), 8, (255, 255, 255), 1)

        # 6. 3B trafik tabelaları
        if tabelalar_3d:
            for xm, ym, kod in tabelalar_3d:
                p_tab, _ = proj([[xm, ym, 0.0], [xm, ym, 1.65]])
                if len(p_tab) == 2:
                    cv2.line(tuval, tuple(p_tab[0]), tuple(p_tab[1]), (200, 160, 220), 2, cv2.LINE_AA)
                    tx, ty = int(p_tab[1][0]), int(p_tab[1][1])
                    cv2.rectangle(tuval, (tx - 7, ty - 7), (tx + 7, ty + 7), (255, 80, 220), -1)
                    cv2.putText(tuval, kod.split("_")[0], (tx + 9, ty + 3),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.34, (255, 150, 240), 1)

        # 7. 3B Ego Araç Tel Kafes Kutusu
        arac_kose = np.array([
            [-1.05, -0.62, 0.0], [1.05, -0.62, 0.0], [1.05, 0.62, 0.0], [-1.05, 0.62, 0.0],
            [-1.05, -0.62, 1.0], [1.05, -0.62, 1.0], [1.05, 0.62, 1.0], [-1.05, 0.62, 1.0],
        ], dtype=np.float32)
        pk, _ = proj(arac_kose)
        if len(pk) == 8:
            for a, b in ((0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7)):
                cv2.line(tuval, tuple(pk[a]), tuple(pk[b]), (0, 235, 255), 2, cv2.LINE_AA)

        cv2.putText(tuval, "3D SAHNE: SERIT + ISIK + TABELA + ENGEL (A/D/W/X/+/-)",
                    (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.39, (0, 235, 255), 1)
        if sonuc:
            r_txt = f"R={sonuc['yaricap_m']:.0f}m ({sonuc['viraj_yonu']})" if sonuc["yaricap_m"] < 250 else "DUZ"
            cv2.putText(tuval, f"Serit Gen: {sonuc['genislik_m']:.2f}m | 3D CTE: {sonuc['cte_m']:+.2f}m | {r_txt}",
                        (10, yuk - 11), cv2.FONT_HERSHEY_SIMPLEX, 0.41, (225, 235, 245), 1)
        return tuval
