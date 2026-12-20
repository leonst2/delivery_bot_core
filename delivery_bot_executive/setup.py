from glob import glob

from setuptools import find_packages, setup

package_name = 'delivery_bot_executive'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/missions', sorted(glob('missions/*.yaml'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Leon Stiffel',
    maintainer_email='leonstiffel@gmail.com',
    description='Grid-step executive and mission manager.',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'executive = delivery_bot_executive.executive:main',
            'mission_manager = delivery_bot_executive.mission_manager:main',
        ],
    },
)
