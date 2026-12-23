from setuptools import setup

package_name = 'vehicle_sim_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    maintainer='robot',
    maintainer_email='robot@example.com',
    description='Gazebo state and command adapter.',
    license='TODO',
    entry_points={'console_scripts': [
        'sim_bridge = vehicle_sim_bridge.sim_bridge:main',
        'keyboard_sim = vehicle_sim_bridge.keyboard_sim:main',
    ]},
)
