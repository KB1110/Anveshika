from setuptools import find_packages, setup

package_name = 'anveshika_drive'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/drive.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kb',
    maintainer_email='kartikbakshi10@gmail.com',
    description='Drive control in differential, ackermann and omni modes, and wheel odometry',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'drive_node = anveshika_drive.drive_node:main',
        ],
    },
)
