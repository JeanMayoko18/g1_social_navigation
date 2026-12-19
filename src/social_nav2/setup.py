from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'social_nav2'


def robot_configuration_data_files():
    """Install shared and robot-specific YAML directories."""

    entries = []

    for directory in (
        "params/common",
        "params/robots",
        "config/locomotion_calibration",
        "config/mapping",
    ):

        for current, subdirs, filenames in os.walk(directory):

            subdirs.sort()

            files = [
                os.path.join(current, filename)
                for filename in sorted(filenames)
                if filename.endswith((".yaml", ".yml"))
            ]

            if files:

                entries.append((
                    os.path.join(
                        "share",
                        package_name,
                        current,
                    ),
                    files,
                ))

    return entries


setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        # Shared and robot-specific configurations
        *robot_configuration_data_files(),
        # Ament index
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),

        # Package.xml
        (
            'share/' + package_name,
            ['package.xml']
        ),

        # Launch files
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')
        ),
        
        # RViz configuration
        (
            os.path.join(
                'share',
                package_name,
                'rviz'
            ),
            glob('rviz/*.rviz')
        ),

        # Params files
        (
            os.path.join(
                'share',
                package_name,
                'params'
            ),
            glob(
                'params/*.yaml'
            )
        ),

        # Behavior Trees
        (
            os.path.join(
                'share',
                package_name,
                'behavior_trees'
            ),
            glob(
                'behavior_trees/*.xml'
            )
        ),

        # ROS distribution overlays: Foxy / Humble
        (
            os.path.join(
                'share',
                package_name,
                'params',
                'distro_overlays'
            ),
            glob(
                'params/distro_overlays/*.yaml'
            )
        ),

        # Perception profiles A / B / C / D
        (
            os.path.join(
                'share',
                package_name,
                'params',
                'perception_profiles'
            ),
            glob(
                'params/perception_profiles/*.yaml'
            )
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jean',
    maintainer_email='icmayoko18@gmail.com',
    description='Multi-platform social navigation bringup',
    license='Apache License 2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            "map_republisher = social_nav2.map_republisher:main",
            "amcl_lifecycle_supervisor = social_nav2.amcl_lifecycle_supervisor:main",
            (
                "navigation_interaction_speech = "
                "social_nav2."
                "navigation_interaction_speech_node:main"
            ),
            (
                "navigation_goal_gate = "
                "social_nav2."
                "navigation_goal_gate_node:main"
            ),
        ],
    },
)