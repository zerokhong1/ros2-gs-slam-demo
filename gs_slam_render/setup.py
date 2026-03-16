from setuptools import setup

package_name = 'gs_slam_render'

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
    description='3D Gaussian Splatting renderer node for ROS2',
    license='MIT',
    entry_points={
        'console_scripts': [
            'gs_renderer = gs_slam_render.gs_renderer_node:main',
        ],
    },
)
