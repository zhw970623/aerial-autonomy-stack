from glob import glob

from setuptools import find_packages, setup

package_name = 'ekf_launch'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TianShu-UAV',
    maintainer_email='tianshu-uav@example.com',
    description='Dual-EKF launch + config for Phase-2 primary positioning.',
    license='MIT License',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [],
    },
)
