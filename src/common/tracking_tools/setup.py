from setuptools import setup

package_name = 'tracking_tools'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': [
        'trajectory_editor = tracking_tools.trajectory_editor:main',
        'gps_recorder = tracking_tools.site_monitor:record',
        'align_start = tracking_tools.site_monitor:align',
    ]},
    tests_require=['pytest'],
    maintainer='robot',
    maintainer_email='robot@example.com',
    description='Offline numerical reference and plots.',
    license='TODO',
)
