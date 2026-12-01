from glob import glob
from setuptools import setup

package_name = 'demetal_lane'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/models', glob('models/*.pt')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
        ('share/' + package_name + '/rotalar', glob('rotalar/*.geojson')),
    ],
    # carla_bridge araç profillerini, lane_follow osm ayarlarını modül klasöründen okur
    package_data={package_name: ['arac_profilleri/*.yaml', '*.json']},
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': [
        'carla_bridge = demetal_lane.carla_bridge:main',
        'lane_follow = demetal_lane.lane_follow_node:main',
    ]},
)
