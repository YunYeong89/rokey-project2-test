from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'packing_motion'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'meshes'), glob('meshes/README.md')),
        (os.path.join('share', package_name, 'meshes', 'rg2'), glob('meshes/rg2/LICENSE') + glob('meshes/rg2/SHA256SUMS')),
        (os.path.join('share', package_name, 'meshes', 'rg2', 'visual'), glob('meshes/rg2/visual/*.stl')),
        (os.path.join('share', package_name, 'meshes', 'rg2', 'collision'), glob('meshes/rg2/collision/*.stl')),
        (os.path.join('share', package_name, 'meshes', 'items'), glob('meshes/items/*.stl')),
        (os.path.join('share', package_name, 'test', 'data'), glob('test/data/*.json')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rokey',
    maintainer_email='noreply@example.com',
    description='Execute LLM packing plans with MoveIt 2 or DRL.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'executor_node = packing_motion.executor_node:main',
            'send_plan = packing_motion.send_plan:main',
            'make_item_meshes = packing_motion.item_meshes:main',
        ],
    },
)
