from glob import glob
import os

from setuptools import setup

package_name = 'dm_armx_visual_grasp'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yln-shen',
    maintainer_email='3432607998@qq.com',
    description='视觉抓取胶水层：像素→base 位姿 + 流程编排',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'vision_bridge = dm_armx_visual_grasp.vision_bridge:main',
            'pick_place_orchestrator = dm_armx_visual_grasp.pick_place_orchestrator:main',
        ],
    },
)
