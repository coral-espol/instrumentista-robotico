from glob import glob

from setuptools import find_packages, setup

package_name = 'surgical_cell_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tesis',
    maintainer_email='iandre.cabrera@gmail.com',
    description='Celda de simulacion del asistente quirurgico.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'table_scene_node = surgical_cell_sim.table_scene_node:main',
            'zone_marker_node = surgical_cell_sim.zone_marker_node:main',
            'verify_motion = surgical_cell_sim.verify_motion:main',
            'verify_control = surgical_cell_sim.verify_control:main',
            'cell_tests = surgical_cell_sim.cell_tests:main',
            'verify_object = surgical_cell_sim.verify_object:main',
            'verify_friction = surgical_cell_sim.verify_friction:main',
            'verify_gripper = surgical_cell_sim.verify_gripper:main',
            'gripper_command = surgical_cell_sim.gripper_command:main',
            'verify_gripper_control = surgical_cell_sim.verify_gripper_control:main',
            'verify_gripper_moveit = surgical_cell_sim.verify_gripper_moveit:main',
            'gripper_tests = surgical_cell_sim.gripper_tests:main',
            'verify_cameras = surgical_cell_sim.verify_cameras:main',
        ],
    },
)
