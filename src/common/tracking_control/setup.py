from setuptools import setup

package_name = 'tracking_control'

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
    description='Shared Python control node and steering algorithms.',
    license='TODO',
    entry_points={'console_scripts': [
        'control_node = tracking_control.control_node:main',
        'keyboard_controller = tracking_control.control_node:keyboard_main',
    ]},
)
