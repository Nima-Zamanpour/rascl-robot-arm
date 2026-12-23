from glob import glob

from setuptools import setup

package_name = 'rascl_simulation'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
        ('share/' + package_name + '/data', glob('data/*.csv')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='RASCL group 2',
    maintainer_email='rascl@example.com',
    description='Kinematic RViz simulation of the RASCL arm stacking cubes.',
    license='MIT',
    entry_points={'console_scripts': ['sim_viewer = rascl_simulation.viewer:main']},
)
