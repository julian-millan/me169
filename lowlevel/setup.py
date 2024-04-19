from setuptools import find_packages, setup

package_name = 'lowlevel'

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
    maintainer_email='DAFT@DAFTPUNK',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'driver = lowlevel.driver:main',
            'encoders = lowlevel.encoders:main',
            'wheelcontrol = lowlevel.wheelcontrol:main',
            'wheelcontrolplus = lowlevel.wheelcontrolplus:main',
        ],
    },
)
