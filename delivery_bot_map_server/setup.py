from glob import glob

from setuptools import find_packages, setup

package_name = 'delivery_bot_map_server'


def chunked_map(name):
    """The data_files entries of one chunked map folder in maps/."""
    return [
        (f'share/{package_name}/maps/{name}/{sub}'.rstrip('/'), sorted(glob(f'maps/{name}/{sub}*.*')))
        for sub in ('', 'chunks/', 'zones/', 'zones/chunks/')
    ]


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
        # Chunked maps (delivery_bot_core#73): index, coarse map and 50 m chunks, each with its zone layer.
        # augsburg: the Augsburg section; augsburg_koe: the same section from a newer snapshot (delivery_bot_sim:
        # Tools > City > New Map from GeoJSON); augsburg_large: the larger area, 1482 x 1108 m (scene
        # Augsburg_largeSim); augsburg_oldtown: the old town as a polygon area, only the 50 m chunks that lie wholly
        # inside the polygon (821 of the 36 x 40 grid; scene Augsburg_oldtownSim).
        *chunked_map('augsburg'),
        *chunked_map('augsburg_koe'),
        *chunked_map('augsburg_large'),
        *chunked_map('augsburg_oldtown'),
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
