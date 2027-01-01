# Copyright 2026 ahmedsleem109
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from glob import glob

from setuptools import setup

package_name = 'offmission_robot'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/behavior_trees', glob('behavior_trees/*')),
        (f'share/{package_name}/config', glob('config/*')),
        (f'share/{package_name}/launch', glob('launch/*')),
        (f'share/{package_name}/urdf', glob('urdf/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ahmedsleem109',
    maintainer_email='73216158+ahmedsleem109@users.noreply.github.com',
    description='The inspection robot of the offline mission example.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'commands = offmission_robot.commands:main',
        'drive_row = offmission_robot.drive_row:main',
        'inspection = offmission_robot.inspection:main',
        'mission_controller = offmission_robot.mission_controller:main',
        'wait_for_position = offmission_robot.wait_for_position:main',
    ]},
)
