import os
from glob import glob
from setuptools import setup

package_name = 'go2_follow'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/web', [f for f in glob('web/*') if os.path.isfile(f)]),
        ('share/' + package_name + '/web/icon', glob('web/icon/*.png')),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='unitree',
    maintainer_email='unitree@todo.todo',
    description='GO2 lidar follow with pointcloud to laserscan pipeline',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'cloud_accumulation = go2_follow.cloud_accumulation:main',
            'follow_node = go2_follow.follow_node:main',
            'set_follow_target = go2_follow.set_follow_target:main',
            'web_server = go2_follow.web_server:main',
            'sdk_bridge = go2_follow.sdk_bridge:main',
        ],
    },
)