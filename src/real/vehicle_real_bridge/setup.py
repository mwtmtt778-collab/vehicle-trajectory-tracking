from setuptools import setup

package_name = 'vehicle_real_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    maintainer='robot',
    maintainer_email='robot@example.com',
    description='Replay recorded rear axle states offline.',
    license='TODO',
    entry_points={'console_scripts': ['replay = vehicle_real_bridge.replay:main']},
)
