# -*- coding: utf-8 -*-
"""Panelin CARLA bağlantısı (harita geometrisi, engel oluşturma/silme, hava, canlı ego)."""
import math

from ortak import AYARLAR, ROL


class Carla:
    """Panelin CARLA bağlantısı. Tüm çağrılar kısa zaman aşımlıdır; hata olursa None döner."""

    def __init__(self):
        self.client = None
        self.world = None
        self.cmap = None

    def baglan(self, host, port, timeout=5.0):
        import carla
        self.carla = carla
        self.client = carla.Client(host, int(port))
        self.client.set_timeout(timeout)
        self.world = self.client.get_world()
        self.cmap = self.world.get_map()
        return self.cmap.name

    @property
    def bagli(self):
        return self.world is not None

    def harita_geometrisi(self, aralik=1.0):
        """[(x, y, yaw, genislik, x2, y2, tip)] şerit parçaları; önbelleğe yazılır."""
        carla = self.carla
        parcalar = []
        for w in self.cmap.generate_waypoints(aralik):
            if w.lane_type not in (carla.LaneType.Driving, carla.LaneType.Sidewalk, carla.LaneType.Parking,
                                   carla.LaneType.Shoulder, carla.LaneType.Biking):
                continue
            n = w.next(aralik)
            if not n:
                continue
            a, b = w.transform.location, n[0].transform.location
            if a.distance(b) > 3 * aralik:
                continue
            parcalar.append([round(a.x, 2), round(a.y, 2), round(b.x, 2), round(b.y, 2),
                             round(w.lane_width, 2), str(w.lane_type)])
        return parcalar

    def serit_noktasi(self, x, y):
        """Noktaya en yakın sürüş şeridinin merkezi ve yönü: (x, y, yaw) ya da None."""
        try:
            w = self.cmap.get_waypoint(self.carla.Location(x=x, y=y), project_to_road=True)
            l = w.transform.location
            if math.hypot(l.x - x, l.y - y) < 4.0:
                return l.x, l.y, w.transform.rotation.yaw
        except Exception:
            pass
        return None

    def serit_yaw(self, x, y):
        n = self.serit_noktasi(x, y)
        return n[2] if n else None

    def zemin_z(self, x, y):
        carla = self.carla
        try:
            if hasattr(self.world, 'ground_projection'):
                p = self.world.ground_projection(carla.Location(x=x, y=y, z=30.0), 60.0)
                if p is not None:
                    return p.location.z
        except Exception:
            pass
        w = self.cmap.get_waypoint(carla.Location(x=x, y=y), project_to_road=True)
        return w.transform.location.z

    def blueprintler(self):
        bl = self.world.get_blueprint_library()
        return sorted(b.id for b in bl if b.id.startswith(('static.prop.', 'vehicle.', 'walker.pedestrian.')))

    def panel_aktorleri(self):
        return [a for a in self.world.get_actors() if a.attributes.get('role_name') == ROL]

    def engelleri_temizle(self):
        aktorler = self.panel_aktorleri()
        if aktorler:
            self.client.apply_batch_sync([self.carla.command.DestroyActor(a.id) for a in aktorler])
        return len(aktorler)

    def engelleri_olustur(self, engeller, boyut_onbellegi):
        """Senaryodaki engelleri oluşturur. [(engel, hata|None)] döner."""
        carla = self.carla
        bl = self.world.get_blueprint_library()
        sonuc = []
        for e in engeller:
            try:
                bp = bl.find(e['tip'])
                if bp.has_attribute('role_name'):
                    bp.set_attribute('role_name', ROL)
                else:
                    raise RuntimeError('role_name özniteliği yok')
                if bp.has_attribute('is_invincible'):
                    bp.set_attribute('is_invincible', 'false')
                z = e.get('z')
                if z is None:
                    z = self.zemin_z(e['x'], e['y'])
                kat = e['tip'].split('.')[0]
                z += {'vehicle': 0.3, 'walker': 1.0}.get(kat, 0.02)
                tf = carla.Transform(carla.Location(x=e['x'], y=e['y'], z=z), carla.Rotation(yaw=e.get('yaw', 0.0)))
                a = self.world.try_spawn_actor(bp, tf)
                if a is None:
                    raise RuntimeError('yer dolu (çakışma)')
                if kat == 'vehicle':
                    a.apply_control(carla.VehicleControl(hand_brake=True, brake=1.0))
                ext = a.bounding_box.extent
                if ext.x > 0.01:
                    boyut_onbellegi[e['tip']] = [round(2 * ext.x, 2), round(2 * ext.y, 2)]
                sonuc.append((e, None))
            except Exception as ex:
                sonuc.append((e, str(ex)))
        return sonuc

    def hava_uygula(self, ad):
        carla = self.carla
        on = AYARLAR['hava_on_ayarlari'].get(ad, {})
        if 'carla' in on:
            wp = getattr(carla.WeatherParameters, on['carla'])
        else:
            wp = self.world.get_weather()
            for k, v in on.get('parametreler', {}).items():
                if hasattr(wp, k):
                    setattr(wp, k, float(v))
        self.world.set_weather(wp)

    def ego(self):
        """[(type_id, x, y, yaw)] role_name=hero araçlar."""
        out = []
        for a in self.world.get_actors().filter('vehicle.*'):
            if a.attributes.get('role_name') == 'hero':
                t = a.get_transform()
                out.append((a.type_id, t.location.x, t.location.y, t.rotation.yaw, a.id))
        return out
