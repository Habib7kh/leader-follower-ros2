from setuptools import find_packages, setup

package_name = 'leader_follower'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/' + package_name + '/rviz', ['rviz/view.rviz']),
        ('share/' + package_name + '/launch', ['launch/two_robots.launch.py', 'launch/project.launch.py']),
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='habib_khirdin',
    maintainer_email='habib_khirdin@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'odom_to_tf = leader_follower.odom_to_tf:main',
            'path_follower = leader_follower.path_follower:main',
            'path_recorder = leader_follower.path_recorder:main',
            'leader_navigator = leader_follower.leader_navigator:main',
            'lidar_processor = leader_follower.lidar_processor:main',
        ],
    },
)
