from glob import glob

from setuptools import find_packages, setup

package_name = 'ares_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='int4',
    maintainer_email='todo@example.com',
    description='int4 전체 시나리오 launch',
    license='Apache-2.0',
)
