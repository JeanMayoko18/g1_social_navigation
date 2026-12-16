from setuptools import find_packages, setup

package_name = 'g1_navigation_coordination'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(include=[package_name, package_name + ".*"]),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jean',
    maintainer_email='icmayoko18@gmail.com',
    description=(
        'Shared coordination of high-level cognitive operational modes '
        'and low-level navigation configurations for the G1 robot.'
    ),
    license='Apache 2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'coordination_node = g1_navigation_coordination.coordination_node:main',
        ],
    },
)
