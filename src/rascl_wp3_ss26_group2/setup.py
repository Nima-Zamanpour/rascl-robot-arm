from setuptools import find_packages, setup

package_name = 'rascl_wp3_ss26_group2'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'wp3_tsk1 = rascl_wp3_ss26_group2.task1_node:main',
            'wp3_tsk2 = rascl_wp3_ss26_group2.task2_node:main',
        ],
    },
)
