from setuptools import setup

package_name = 'rascl_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='RASCL group 2',
    maintainer_email='rascl@example.com',
    description='Finds coloured cubes on an indexed plate with a camera.',
    license='MIT',
    entry_points={'console_scripts': ['cube_detector = rascl_vision.detector_node:main']},
)
