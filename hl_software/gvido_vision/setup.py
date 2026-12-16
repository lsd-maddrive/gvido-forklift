from setuptools import find_packages, setup
import os
from pathlib import Path
from glob import glob

package_name = 'gvido_vision'
share_directory = Path('share') / package_name
source_files = sorted(Path('launch').rglob('*.launch.*'))
source_files.extend(sorted(Path('config').rglob('*.yaml')))
source_files.extend(sorted(Path('gvido_vision/scripts').rglob('*.py')))
source_directories = sorted({file.parent for file in source_files})

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        *[
            (str(share_directory / directory),
             [str(file) for file in source_files if file.parent == directory])
            for directory in source_directories
        ],
        (os.path.join('share', package_name, 'rviz'), glob(os.path.join('rviz', '*.rviz'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='gvido-boss',
    maintainer_email='gvido-boss@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'pcd_to_map_2d = gvido_vision.scripts.mapping.pcd_to_map_2d:main',
        ],
    },
)
