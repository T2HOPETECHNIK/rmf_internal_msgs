from setuptools import setup

package_name = 'cgh_mc_fleet_adapter_mir'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Grey, Aaron',
    maintainer_email='grey@openrobotics.org, aaron@openrobotics.org',
    description='RMF fleet adapter for MiR robots',
    license='Apache License 2.0',
    entry_points={
        'console_scripts': [
            'cgh_mc_fleet_adapter_mir=cgh_mc_fleet_adapter_mir.cgh_mc_fleet_adapter_mir:main',
            'rmf_cart_delivery=cgh_mc_fleet_adapter_mir.rmf_cart_delivery:CartDelivery',
            'rmf_milkrun_delivery=cgh_mc_fleet_adapter_mir.rmf_milkrun_delivery:MilkrunDelivery',
            'lane_closure=cgh_mc_fleet_adapter_mir.lane_closure:main',
            'read_only_fleet_driver=cgh_mc_fleet_adapter_mir.read_only_fleet_driver:main',
            'read_only_publisher=cgh_mc_fleet_adapter_mir.read_only_publisher:main',
            'ib_read_only_fleet_driver=cgh_mc_fleet_adapter_mir.ib_read_only_fleet_driver:main',
        ],
    },
)