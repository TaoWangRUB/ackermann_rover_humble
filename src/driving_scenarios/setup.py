import glob
import os

from setuptools import setup

package_name = 'driving_scenarios'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        (os.path.join('share', package_name, 'scenarios'), sorted(glob.glob('scenarios/*.yaml'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Dev',
    maintainer_email='dev@example.com',
    description='Driving scenarios for the simulator: scenario files, runner and verdicts.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'run_scenario = driving_scenarios.cli:main',
        ],
    },
)
