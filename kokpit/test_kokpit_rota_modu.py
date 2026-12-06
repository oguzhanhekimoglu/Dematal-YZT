# -*- coding: utf-8 -*-
"""Kokpit rota modu, otomatik lokalizasyon/davranis acilisi ve agac kapatma testleri."""
import os
import sys
from unittest.mock import MagicMock

_BURASI = os.path.dirname(os.path.realpath(__file__))
if _BURASI not in sys.path:
    sys.path.insert(0, _BURASI)

import kokpit as K  # noqa: E402
import moduller as M  # noqa: E402


class _SahteDugum:
    def __init__(self):
        self.modlar = []
        self.kaynaklar = []
        self.ayarlar = []
        self.cartlar = []

    def mod_iste(self, m):
        self.modlar.append(m)

    def kaynak_iste(self, k):
        self.kaynaklar.append(k)

    def kontrol_ayar_gonder(self, **kw):
        self.ayarlar.append(kw)

    def cart_gonder(self, *args):
        self.cartlar.append(args)


class _SahteModul:
    def __init__(self, ad, baslik=None, durum='kapali', bagimlilar=()):
        self.ad = ad
        self.baslik = baslik or ad
        self._durum = durum
        self._bag = bagimlilar
        self.s = MagicMock()
        self.s.calisiyor.return_value = durum in ('basliyor', 'calisiyor', 'uyari')
        self.rota_modu = False
        self.ac_say = 0
        self.kapat_say = 0

    def durum(self):
        return self._durum, ''

    def bagimlilar(self):
        return self._bag

    def hazir_mi(self):
        return True, ''

    def geojson_yolu(self):
        return os.path.join(M.ROTA_DIR, 'ucuncutur.geojson')

    def ac(self):
        self.ac_say += 1
        self._durum = 'basliyor'
        self.s.calisiyor.return_value = True
        return 'cmd ' + self.ad

    def kapat(self):
        self.kapat_say += 1
        self._durum = 'kapali'
        self.s.calisiyor.return_value = False
        if self.ad == 'davranis':
            self.rota_modu = False


def _sahte_kokpit(sim_turu='carla', lok_durum='calisiyor', dav_durum='kapali', kontrol_durum='kapali'):
    k = K.Kokpit.__new__(K.Kokpit)
    k._ayar = dict(K.VARSAYILAN, simulator=sim_turu)
    k.senaryo = {'hava': 'gebze_sabah', 'hedef_hiz': 3.0}
    k.veri = MagicMock()
    k.veri.hiz = 0.0
    k.veri.gz_hiz = 0.0
    k.veri.taze.return_value = False
    k.ros = type('R', (), {'dugum': _SahteDugum()})()
    k.c = type('C', (), {'bagli': True})()
    k.tuslar = set()
    k.yon = 0.0
    k.geri_vites = False
    k.gz_mod = 'dur'
    k.secili_kaynak = 'rota'
    k._bekleyen_davranis = None
    k._onceki_durum = {}
    k._kontrol_onceki = False
    k._kopru_onceki = True
    k._son_baglanma = 0.0
    k._oto = None
    k.agac_yeniden_baslat_gerekli = False
    k.sayfalar = {'sistem': None}
    k.gunluk_kayit = []
    k.gunluk = lambda m: k.gunluk_kayit.append(m)
    k.durum_mesaji = lambda m: k.gunluk_kayit.append(m)
    k.statusBar = lambda: MagicMock()
    k.kopru_acik = lambda: True

    k.moduller = {
        'sim': _SahteModul('sim', durum='calisiyor'),
        'gz_sim': _SahteModul('gz_sim', durum='calisiyor' if sim_turu == 'gazebo' else 'kapali'),
        'gz_test': _SahteModul('gz_test', durum='kapali'),
        'kopru': _SahteModul('kopru', durum='calisiyor' if sim_turu == 'carla' else 'kapali'),
        'serit': _SahteModul('serit', durum='kapali', bagimlilar=('kopru',)),
        'lokalizasyon': _SahteModul('lokalizasyon', 'Lokalizasyon (EKF)', durum=lok_durum),
        'kontrol': _SahteModul('kontrol', 'Planlama + kontrol', durum=kontrol_durum),
        'davranis': _SahteModul('davranis', 'Davranış ağacı', durum=dav_durum, bagimlilar=('kopru', 'lokalizasyon')),
        'rviz': _SahteModul('rviz', durum='kapali'),
    }
    return k


def test_davranis_agaci_komut_rota_modu_ve_normal_mod():
    k = _sahte_kokpit()
    k._ayar['gorev_turleri'] = {'ucuncutur': {'gorev_1': 'yolcu'}}
    d = M.DavranisAgaci(k)

    d.rota_modu = False
    argv_normal, _, _ = d.komut()
    assert any(a.startswith('gorev_turleri:=') and 'gorev_1:yolcu' in a for a in argv_normal)
    assert 'tum_gorevler_gecis:=true' not in argv_normal

    d.rota_modu = True
    argv_rota, _, _ = d.komut()
    assert 'gorev_turleri:=' in argv_rota
    assert 'varsayilan_gorev_turu:=gecis' in argv_rota
    assert 'tum_gorevler_gecis:=true' in argv_rota


def test_mod_sec_rota_otomatik_davranis_ve_lokalizasyon_acar():
    k = _sahte_kokpit(lok_durum='kapali', dav_durum='kapali')
    k.mod_sec('waypoint')

    assert k.moduller['kontrol'].ac_say == 1
    assert k.moduller['lokalizasyon'].ac_say == 1
    # Lokalizasyon 'basliyor' iken davranis bekleniyor olmali
    assert k._bekleyen_davranis == {'rota_modu': True}
    assert any('Rota modu: davranış ağacı başlangıcı yönetir' in m for m in k.gunluk_kayit)

    # Lokalizasyon hazir olunca bekleyen davranis rota modu ile acilmali
    k.moduller['lokalizasyon']._durum = 'calisiyor'
    k.aktif_sayfa = lambda: MagicMock()
    k._ust_tazele = MagicMock()
    k.tazele()

    assert k._bekleyen_davranis is None
    assert k.moduller['davranis'].ac_say == 1
    assert k.moduller['davranis'].rota_modu is True


def test_kullanici_agaci_kendisi_actiysa_dokunma():
    k = _sahte_kokpit(lok_durum='calisiyor', dav_durum='calisiyor')
    k.moduller['davranis'].rota_modu = False
    k.mod_sec('hibrit')

    assert k.moduller['davranis'].ac_say == 0
    assert k.moduller['davranis'].rota_modu is False
    assert k._bekleyen_davranis is None


def test_agac_kapatilinca_kontrol_aciksa_dur_olur():
    k = _sahte_kokpit(lok_durum='calisiyor', dav_durum='calisiyor', kontrol_durum='calisiyor')
    k.kapat(k.moduller['davranis'])

    assert k.moduller['davranis'].kapat_say == 1
    assert k.moduller['kontrol'].kapat_say == 1
    assert 'dur' in k.ros.dugum.modlar
    assert any('Dur' in m for m in k.gunluk_kayit)


def test_agac_hata_ile_kapaninca_kontrol_durur_ve_dur_olur():
    k = _sahte_kokpit(lok_durum='calisiyor', dav_durum='calisiyor', kontrol_durum='calisiyor')
    k._onceki_durum['davranis'] = 'calisiyor'
    k.moduller['davranis']._durum = 'hata'
    k.moduller['davranis'].rota_modu = True
    k.aktif_sayfa = lambda: MagicMock()
    k._ust_tazele = MagicMock()

    k.tazele()

    assert k.moduller['davranis'].rota_modu is False
    assert k.moduller['kontrol'].kapat_say == 1
    assert 'dur' in k.ros.dugum.modlar
    assert any('hata ile kapandığı için' in m for m in k.gunluk_kayit)


def test_ac_basarisiz_olunca_gz_mod_degismez():
    k = _sahte_kokpit(sim_turu='gazebo', lok_durum='calisiyor', dav_durum='kapali', kontrol_durum='kapali')
    k.gz_mod = 'dur'

    def _patla():
        raise RuntimeError('baslatma hatasi')

    k.moduller['gz_test'].ac = _patla
    assert k.ac(k.moduller['gz_test']) is False
    assert k.gz_mod == 'dur'

    k.moduller['davranis'].ac = _patla
    assert k.ac(k.moduller['davranis']) is False
    assert k.gz_mod == 'dur'
    assert k.moduller['kontrol'].kapat_say == 1
