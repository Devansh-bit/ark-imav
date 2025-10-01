# setup.py
from setuptools import setup

package_name = 'drone_localization'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/bringup.launch.py']),
        ('share/' + package_name + '/config', ['config/zed_params.yaml', 'config/ekf.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Maintainer',
    maintainer_email='user@example.com',
    description='Indoor localization with ZED SDK, fusion, and PX4 external vision.',
    license='BSD-3-Clause',
    entry_points={
        'console_scripts': [
            'px4_vio_pub = drone_localization.px4_vio_pub:main',
            'area_db_manager = drone_localization.area_db_manager:main',
        ],
    },
)
