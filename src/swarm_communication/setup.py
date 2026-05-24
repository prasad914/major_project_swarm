from setuptools import find_packages, setup

package_name = 'swarm_communication'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/swap.launch.py',  # Add your launch file path here
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='spaget',
    maintainer_email='mohamedabidx02@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            "swarm_starter = swarm_communication.Pusher:main",
            "Twist_starter = swarm_communication.twist:main",
            "vid_publisher = swarm_communication.Video_publisher:main",
            "vid_subscriber = swarm_communication.Video_subscriber:main",
        ],
    },
)
