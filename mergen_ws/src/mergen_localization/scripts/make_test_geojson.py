#!/usr/bin/env python3
"""SIM icin test GEOJSON'u uretir: Gazebo dunya noktalari -> yarismadaki formatta [boylam, enlem].

  ros2 run mergen_localization make_test_geojson.py <cikti.geojson>

Neden: yarismada hedefler GEOJSON olarak gelir. Sim'de her hedefin GERCEK yerini (Gazebo dunyasi)
bildigimiz icin, lokalizasyonun hedefi ne kadar dogru buldugunu olcebiliriz. Gercek yer
'sim_world_x/y' ozelliklerinde saklanir; yarisma dosyasinda bu alanlar olmaz.

Datum: worlds/flat.world <spherical_coordinates> (Gazebo dunyasi (0,0)).
Noktalar: standart drive_pattern rotasinda aracin ON UCUNUN gectigi yerler (yaw 0 baslangic).
"""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from geo_utils import enu_to_ll, gazebo_world_to_enu  # noqa: E402

LAT0, LON0 = 48.6261047339576, 1.77238747433387   # flat.world spherical_coordinates

# (ad, dunya x, dunya y, yaklasma yonu [deg, Gazebo dunyasinda], not)
GOALS = [
    ('hedef_1', 22.25, 0.14, 0.6, 'ilk duzluk, 20. m'),
    ('hedef_2', 42.42, 0.39, 0.7, 'ilk duzluk sonu, 40. m'),
    ('hedef_3', 42.83, 8.74, 165.3, 'sol donguenin icinde, 55. m'),
    ('hedef_4', 49.72, 25.91, 85.9, 'ikinci duzluk, 95. m'),
    ('hedef_5', 83.05, 35.11, 0.9, 'son duzluk, 160. m'),
]


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else 'test_goals_flat.geojson'
    feats = []
    for name, x, y, hdg, note in GOALS:
        e, n = gazebo_world_to_enu(x, y)
        lat, lon = enu_to_ll(e, n, LAT0, LON0)
        feats.append({
            'type': 'Feature',
            'geometry': {'type': 'Point', 'coordinates': [round(lon, 9), round(lat, 9)]},  # [boylam, enlem]!
            'properties': {'name': name, 'note': note,
                           'sim_world_x': x, 'sim_world_y': y, 'sim_approach_deg': hdg},
        })
    with open(out, 'w') as f:
        json.dump({'type': 'FeatureCollection', 'features': feats}, f, indent=2, ensure_ascii=False)
    print(f'{len(feats)} hedef -> {out}')


if __name__ == '__main__':
    main()
