import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'amr_ui'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # This version is more direct and avoids glob errors
        (os.path.join('share', package_name, 'launch'), ['launch/launch_ui.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='vishwa',
    maintainer_email='vishwa@todo.todo',
    description='AMR User Interface with Continuous Motion',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'nav_gui = amr_ui.nav_gui:main',
            'continuous_motion = amr_ui.continuous_motion:main',
        ],
    },
)