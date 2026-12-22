from setuptools import find_packages, setup

package_name = 'arm_drawing'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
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
            "task_coordinator = arm_drawing.task_coordinator:main",
            "trajectory_drawer = arm_drawing.trajectory_drawer:main",
            "state_selector = arm_drawing.state_selector:main",
        ],
    },
)
