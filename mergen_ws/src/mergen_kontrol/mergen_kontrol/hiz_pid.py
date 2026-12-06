# -*- coding: utf-8 -*-
"""Ortak hiz PID kontrolcusu ve direksiyon acisi normalizasyonu (ROS'tan bagimsiz).

CARLA koprusundeki (carla_bridge.py) PI mantiginin birebir tasinmis halidir;
ek olarak cikis doyumunda kosullu entegrasyon anti-windup ve fren esigi icerir.
"""


def aci_to_steer(aci_rad: float, max_steer_rad: float, ters_isaret: bool = False) -> float:
    """Sanal on tekerlek acisini (rad) [-1, 1] direksiyon komutuna cevirir.

    REP-103 standardinda +aci_rad sola donustur.
    CARLA gibi +steer saga donen ortamlarda ters_isaret=True verilir.
    """
    if max_steer_rad <= 0.0:
        return 0.0
    oran = float(aci_rad) / float(max_steer_rad)
    if ters_isaret:
        oran = -oran
    return max(-1.0, min(1.0, oran))


class HizPID:
    """Hedef hiz (m/s) -> (gaz [0..max_throttle], fren [0..max_brake]) PID kontrolcusu."""

    def __init__(
        self,
        kp: float = 0.25,
        ki: float = 0.05,
        kd: float = 0.0,
        max_throttle: float = 0.6,
        max_brake: float = 1.0,
        integral_sinir: float = 5.0,
        fren_esigi: float = 0.0,
    ):
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.max_throttle = max(0.0, float(max_throttle))
        self.max_brake = max(0.0, float(max_brake))
        self.integral_sinir = max(0.0, float(integral_sinir))
        self.fren_esigi = max(0.0, float(fren_esigi))
        self.integral = 0.0
        self._onceki_hata = None

    def sifirla(self):
        """Integral birikimini ve turev gecmisini sifirlar."""
        self.integral = 0.0
        self._onceki_hata = None

    def hesapla(self, hedef_hiz: float, mevcut_hiz: float, dt: float):
        """(throttle, brake) dondurur. dt <= 0 ise (0.0, 0.0) doner."""
        if dt <= 0.0:
            return 0.0, 0.0

        hata = float(hedef_hiz) - float(mevcut_hiz)
        if self._onceki_hata is not None and self.kd != 0.0:
            turev = (hata - self._onceki_hata) / dt
        else:
            turev = 0.0
        self._onceki_hata = hata

        yeni_integral = max(
            -self.integral_sinir,
            min(self.integral_sinir, self.integral + hata * dt),
        )
        u_aday = self.kp * hata + self.ki * yeni_integral + self.kd * turev

        # Kosullu entegrasyon anti-windup: cikis doyumdayken ayni yonde integral biriktirme
        ust_doyum = u_aday > self.max_throttle and hata > 0.0
        alt_doyum = u_aday < -self.max_brake and hata < 0.0
        if not (ust_doyum or alt_doyum):
            self.integral = yeni_integral

        u = self.kp * hata + self.ki * self.integral + self.kd * turev
        if u >= 0.0:
            return min(u, self.max_throttle), 0.0
        if -u <= self.fren_esigi:
            return 0.0, 0.0
        return 0.0, min(-u, self.max_brake)


def yonlu_hiz_hesapla(hiz_pid: HizPID, hedef_hiz: float, mevcut_hiz: float, dt: float, onceki_geri: bool):
    """Ileri (>=0) ve geri (<0) hedef hiz icin (throttle, brake, reverse, yeni_geri) dondurur.

    Yon degisiminde veya dur komutu geldiginde HizPID integralini sifirlar.
    """
    v_hedef = float(hedef_hiz)
    v_olculen = abs(float(mevcut_hiz))
    if abs(v_hedef) <= 1e-6:
        hiz_pid.sifirla()
        return 0.0, hiz_pid.max_brake, False, False

    geri = v_hedef < 0.0
    if geri != bool(onceki_geri):
        hiz_pid.sifirla()
    thr, brk = hiz_pid.hesapla(abs(v_hedef), v_olculen, dt)
    return float(thr), float(brk), geri, geri
