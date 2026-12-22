from setuptools import setup

package_name = 'vehicle_description'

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
    description='FR-07 Pro Gazebo model generator.',
    license='TODO',
)
