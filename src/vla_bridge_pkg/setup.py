from glob import glob

from setuptools import find_packages, setup

package_name = 'vla_bridge_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/launch/legacy', glob('launch/legacy/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Minkyu Kim',
    maintainer_email='mink0730@users.noreply.github.com',
    description='ROS 2 bridge between OpenVLA-OFT inference server and OpenMANIPULATOR-X',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            # 최종 시스템
            'joint_1st_step_pub_node = vla_bridge_pkg.joint_1st_step_pub_node:main',
            'joint_ctrl_node = vla_bridge_pkg.joint_ctrl_node:main',
            'proprio_client = vla_bridge_pkg.proprio_client:main',
            'saving_dataset = vla_bridge_pkg.saving_dataset:main',
            # 이전 실험 (EEF delta + IK 등)
            'joint_chunk_pub_node_pos = vla_bridge_pkg.legacy.joint_chunk_pub_node_pos:main',
            'action_pub_node = vla_bridge_pkg.legacy.action_pub_node:main',
            'chunk_pub_node = vla_bridge_pkg.legacy.chunk_pub_node:main',
            'test_node = vla_bridge_pkg.legacy.test_node:main',
            'multi_ikuse_node = vla_bridge_pkg.legacy.multi_IKuse:main',
            'fsik = vla_bridge_pkg.legacy.fsik:main',
            'path_trjectory = vla_bridge_pkg.legacy.path_trjectory:main',
            'vla_bridge_node = vla_bridge_pkg.legacy.vla_bridge_node:main',
        ],
    },
)
