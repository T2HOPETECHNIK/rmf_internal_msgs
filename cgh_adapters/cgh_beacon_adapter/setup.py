from setuptools import setup

package_name = 'cgh_beacon_adapter'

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
    maintainer_email='xiyuoh@intrinsic.ai',
    description='CGH Beacon Adapter',
    license='Apache License Version 2.0',
    entry_points={
        'console_scripts': [
            'cgh_beacon_adapter=cgh_beacon_adapter.cgh_beacon_adapter:main',
        ],
    },
)
