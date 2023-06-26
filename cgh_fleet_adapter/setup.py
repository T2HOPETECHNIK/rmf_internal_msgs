from setuptools import setup

package_name = 'cgh_fleet_adapter'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Xi Yu Oh',
    maintainer_email='xiyu@openrobotics.org',
    description='CGH Fleet Adapter',
    license='Apache License Version 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fleet_adapter_mirfm=cgh_fleet_adapter.fleet_adapter_mirfm:main',
            'easy_fleet_adapter=cgh_fleet_adapter.easy_fleet_adapter:main',
        ],
    },
)
