from setuptools import setup
import os
from glob import glob

package_name = 'mpc_controller'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'mpc_controller_node = mpc_controller.mpc_controller_node:main',
            'trajectory_plot_node = mpc_controller.trajectory_plot_node:main',
            'error_recorder_node = mpc_controller.error_recorder_node:main',
        ],
    },
)
