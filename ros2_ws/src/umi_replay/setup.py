import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'umi_replay'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'data'),
         glob('data/*.csv') + glob('data/*.json') + glob('data/*.md')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ros',
    maintainer_email='ros@todo.todo',
    description='Replay a UMI AprilTag-frame trajectory on the TM arm via stream_control PVT.',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'umi_replay = umi_replay.replay_node:main',
            'tag_pose = umi_replay.tag_pose_node:main',
        ],
    },
)
