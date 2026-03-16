from setuptools import setup

package_name = 'gs_slam_data'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Cong Thai',
    maintainer_email='congthai@example.com',
    description='Dataset publishers and pose replay for 3DGS-SLAM demo',
    license='MIT',
    entry_points={
        'console_scripts': [
            'data_publisher = gs_slam_data.data_publisher_node:main',
            'pose_replay = gs_slam_data.pose_replay_node:main',
        ],
    },
)
