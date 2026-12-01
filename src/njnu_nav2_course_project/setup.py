from setuptools import find_packages, setup
from glob import glob
import os
package_name = 'njnu_nav2_course_project'
setup(
    name=package_name, version='1.0.0', packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'PyYAML'], zip_safe=True,
    maintainer='Course Maintainer', maintainer_email='course-maintainer@example.invalid',
    description='NJNU Nav2 course project', license='Apache-2.0',
    entry_points={'console_scripts': [
        'baseline_single_goal = njnu_nav2_course_project.baseline_single_goal:main',
        'patrol_manager = njnu_nav2_course_project.patrol_manager:main',
        'planner_probe = njnu_nav2_course_project.planner_probe:main',
        'controller_probe = njnu_nav2_course_project.controller_probe:main',
        'system_snapshot = njnu_nav2_course_project.system_snapshot:main',
        'synthetic_slam_publisher = njnu_nav2_course_project.synthetic_slam_publisher:main',
    ]},
)
