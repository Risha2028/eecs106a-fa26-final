from glob import glob
from setuptools import find_packages, setup

package_name = 'makeup_robot'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.json')),
        ('share/' + package_name + '/web', glob('web/*.html')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='EECS 106A makeup team',
    maintainer_email='rishasuvarna@berkeley.edu',
    description='UR7e makeup-application robot',
    license='MIT',
    entry_points={
        'console_scripts': [
            'static_tf = makeup_robot.static_tf:main',
            'planning_scene_obstacles = makeup_robot.planning_scene_obstacles:main',
            'face_geometry = makeup_robot.face_geometry:main',
            'job_queue = makeup_robot.job_queue:main',
            'coverage_monitor = makeup_robot.coverage_monitor:main',
            'tray_frame = makeup_robot.tray_frame:main',
            'ik = makeup_robot.ik:main',
            'look_server = makeup_robot.look_server:main',
            'setup_check = makeup_robot.setup_check:main',
        ],
    },
)
