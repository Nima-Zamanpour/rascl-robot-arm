from glob import glob

from setuptools import setup

package_name = 'rascl_simulation'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    package_data={package_name: ['*.csv']},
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
    description='Physics simulation of the RASCL arm stacking and sorting cubes.',
    license='MIT',
    entry_points={'console_scripts': [
        'physics_sim = rascl_simulation.physics_node:main',
        'sort_cubes = rascl_simulation.sort_node:main',
    ]},
)
