from glob import glob
from setuptools import find_packages, setup

setup(
    name='depalletize_control',
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/depalletize_control']),
        ('share/depalletize_control', ['package.xml']),
        ('share/depalletize_control/config', glob('config/*.json')),
        ('share/depalletize_control', ['requirements.txt']),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': [
        'vacuum = depalletize_control.libs.vacuum:main',
        'load_scene = depalletize_control.main:load_scene',
        'transfer = depalletize_control.main:transfer',
        'inspect_camera = depalletize_control.main:main',
    ]},
)
