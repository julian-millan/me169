from setuptools import find_packages, setup

package_name = 'jointlevel'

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
    maintainer='daft',
    maintainer_email='DAFT@DAFTPUNK.org',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'driver2 = jointlevel.driver2:main',
            'gyro = jointlevel.gyro:main',
            'odometry = jointlevel.odometry:main',
            'autodrive = jointlevel.autodrive:main',
        ],
    },
)
