from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'arm_vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join('share', package_name, 'models'), glob('models/*')),
        (os.path.join('share', package_name, 'references'), glob('references/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jasmin',
    maintainer_email='jasminsami811@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            "hand_controller = arm_vision.hand_controller:main",
            "jog_bridge = arm_vision.jog_bridge:main", 
            "serial_bridge = arm_vision.serial_bridge:main",
            "face_recognition = arm_vision.face_recognition:main",
            "cam_display = arm_vision.cam_display:main",
        ],
    },
)
