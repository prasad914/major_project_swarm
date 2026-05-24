from setuptools import find_packages, setup

package_name = 'major_controller'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='madwesh',
    maintainer_email='mawesh.1155@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'camera_node = major_controller.camera:main',
            'control_node = major_controller.controller:main',
            'test = major_controller.server_test:main',
            'ui = major_controller.ui:main',
            'movement = major_controller.movement_test:main',

        ],
    },
)
