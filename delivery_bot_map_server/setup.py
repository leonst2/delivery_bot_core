from glob import glob

from setuptools import find_packages, setup

package_name = 'delivery_bot_map_server'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Static maps (map.pgm + map.yaml), exported from delivery_bot_sim (Tools > City > Export Occupancy Map).
        ('share/' + package_name + '/maps/city', sorted(glob('maps/city/*.*'))),
        ('share/' + package_name + '/maps/city/tiles', sorted(glob('maps/city/tiles/*.*'))),
        # Chunked map of the Augsburg section (delivery_bot_core#73): index, coarse map and 50 m chunks.
        ('share/' + package_name + '/maps/augsburg', sorted(glob('maps/augsburg/*.*'))),
        ('share/' + package_name + '/maps/augsburg/chunks', sorted(glob('maps/augsburg/chunks/*.*'))),
        ('share/' + package_name + '/maps/augsburg/zones', sorted(glob('maps/augsburg/zones/*.*'))),
        ('share/' + package_name + '/maps/augsburg/zones/chunks', sorted(glob('maps/augsburg/zones/chunks/*.*'))),
        # The same section from a newer snapshot (delivery_bot_sim: Tools > City > New Map from GeoJSON).
        ('share/' + package_name + '/maps/augsburg_koe', sorted(glob('maps/augsburg_koe/*.*'))),
        ('share/' + package_name + '/maps/augsburg_koe/chunks', sorted(glob('maps/augsburg_koe/chunks/*.*'))),
        ('share/' + package_name + '/maps/augsburg_koe/zones', sorted(glob('maps/augsburg_koe/zones/*.*'))),
        ('share/' + package_name + '/maps/augsburg_koe/zones/chunks', sorted(glob('maps/augsburg_koe/zones/chunks/*.*'))),
        # The larger Augsburg area, 1479 x 1102 m (delivery_bot_sim scene Augsburg_largeSim).
        ('share/' + package_name + '/maps/augsburg_large', sorted(glob('maps/augsburg_large/*.*'))),
        ('share/' + package_name + '/maps/augsburg_large/chunks', sorted(glob('maps/augsburg_large/chunks/*.*'))),
        ('share/' + package_name + '/maps/augsburg_large/zones', sorted(glob('maps/augsburg_large/zones/*.*'))),
        ('share/' + package_name + '/maps/augsburg_large/zones/chunks', sorted(glob('maps/augsburg_large/zones/chunks/*.*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Leon Stiffel',
    maintainer_email='leonstiffel@gmail.com',
    description='Map server and map tools.',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'map_server = delivery_bot_map_server.map_server:main',
            'dbot-map = delivery_bot_map_server.cli:main',
        ],
    },
)
