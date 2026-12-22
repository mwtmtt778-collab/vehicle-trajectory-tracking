from setuptools import setup

package_name = 'tracking_delay'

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
    description='Step-based communication delay and packet selection.',
    license='TODO',
)
