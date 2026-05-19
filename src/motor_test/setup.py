from setuptools import find_packages, setup

package_name = 'motor_test'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='TODO: Package description',
    license='MIT',
    entry_points={
    'console_scripts': [
        'pysoem_scan = motor_test.pysoem_scan:main',
        'clock_controller = motor_test.clock_node:main',
    ],
},
    extras_require={
        'test': [
            'pytest',
        ],
    },
)
