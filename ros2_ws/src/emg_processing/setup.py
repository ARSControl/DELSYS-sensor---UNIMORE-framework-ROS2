from setuptools import find_packages, setup

package_name = 'emg_processing'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'numpy', 'rclpy', 'std_msgs', 'delsys_interfaces'],
    zip_safe=True,
    maintainer='ale',
    maintainer_email='alessandra.fava@unimore.it',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'emg_processing_node = emg_processing.emg_processing_node:main',
        ],
    },
)
