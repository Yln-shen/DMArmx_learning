from glob import glob
import os

from setuptools import setup

package_name = 'dm_armx_lifecycle'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yln-shen',
    maintainer_email='3432607998@qq.com',
    description='lifecycle_manager + 就绪探测',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'lifecycle_manager = dm_armx_lifecycle.lifecycle_manager:main',
        ],
    },
)
