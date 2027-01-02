#!/usr/bin/env python3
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

"""Write the Gazebo world: the field, the robot and the sun."""

import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'assets'))
from field import DEPOT, DOCK, FIELD, height, PANEL, ROWS, slope_angle  # noqa: E402, I100

DIRTY_PANELS = {16: [3], 17: [4, 8, 9, 13], 18: [2]}
# The LiDAR has the visibility mask 0x01, so it does not see visuals with only this flag.
HIDDEN_FROM_LIDAR = 0x02

WHEEL_BASE = 0.66
TRACK = 0.66
WHEEL_RADIUS = 0.18
# The camera on the mast, the tools and the spare parts on the tray.
CAMERA_HEAD_KG = 0.9
PAYLOAD_KG = 10.0


def plugin(library, name, body=''):
    return f'<plugin filename="{library}" name="{name}">{body}</plugin>'


def system(library, name, body=''):
    return plugin(f'gz-sim-{library}-system', f'gz::sim::systems::{name}', body)


def colour(rgb, glows=False):
    emissive = rgb if glows else '0 0 0'
    return f"""
      <material>
        <ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse>
        <specular>.2 .2 .2 1</specular><emissive>{emissive} 1</emissive>
      </material>"""


def box_collision(name, size, pose):
    return f"""
      <collision name="{name}"><pose>{pose}</pose>
        <geometry><box><size>{size}</size></box></geometry>
      </collision>"""


def static_model(name, body, pose='0 0 0 0 0 0'):
    return f"""
  <model name="{name}"><static>true</static><pose>{pose}</pose>
    <link name="link">{body}</link>
  </model>"""


def inertial(mass, x, y, z, pose='0 0 0 0 0 0'):
    """Return the inertia of a solid box."""
    return f"""
      <inertial><pose>{pose}</pose><mass>{mass}</mass><inertia>
        <ixx>{mass * (y * y + z * z) / 12:.5f}</ixx>
        <iyy>{mass * (x * x + z * z) / 12:.5f}</iyy>
        <izz>{mass * (x * x + y * y) / 12:.5f}</izz>
      </inertia></inertial>"""


def noise(deviation):
    return f'<noise type="gaussian"><mean>0</mean><stddev>{deviation:.3g}</stddev></noise>'


class World:
    """Build the parts of the world as SDF text."""

    def __init__(self, mesh_dir, detail):
        self.meshes = f'file://{os.path.abspath(mesh_dir)}'
        # Low detail is for computers that draw with the CPU. The robot, the LiDAR and the
        # physics are the same.
        self.high = detail == 'high'

    def visual(self, name, mesh, pose='0 0 0 0 0 0', look='', scale='1 1 1', shadows=True,
               flags=None):
        flags = f'<visibility_flags>{flags}</visibility_flags>' if flags else ''
        return f"""
      <visual name="{name}"><pose>{pose}</pose>{flags}
        <cast_shadows>{str(shadows).lower()}</cast_shadows>
        <geometry><mesh><uri>{self.meshes}/{mesh}</uri><scale>{scale}</scale></mesh></geometry>
        {look}
      </visual>"""

    def texture(self, picture, normals=None):
        normals = f'<normal_map>{self.meshes}/{normals}</normal_map>' if normals else ''
        return f"""
        <material>
          <diffuse>1 1 1 1</diffuse><specular>.1 .1 .1 1</specular>
          <pbr><metal>
            <albedo_map>{self.meshes}/{picture}</albedo_map>{normals}
            <roughness>.95</roughness><metalness>0</metalness>
          </metal></pbr>
        </material>"""

    def ground(self):
        near, far = colour('.14 .15 .04'), colour('.10 .13 .03')
        if self.high:
            near = self.texture('ground_diff.jpg', 'ground_nor.jpg')
            far = self.texture('far_diff.jpg')
        collision = f"""
      <collision name="collision">
        <geometry><mesh><uri>{self.meshes}/ground.obj</uri></mesh></geometry>
        <surface><friction><ode><mu>1</mu><mu2>1</mu2></ode></friction></surface>
      </collision>"""
        yield static_model(
            'ground', self.visual('ground', 'ground.obj', look=near, shadows=False) + collision)
        yield static_model('far', self.visual('far', 'far.obj', look=far, shadows=False))
        if self.high:
            yield static_model('grass', self.visual(
                'grass', 'grass.glb', shadows=False, flags=HIDDEN_FROM_LIDAR))

    def row(self, number):
        row = ROWS[number]
        width, depth = PANEL['width'], PANEL['depth']
        tilt = math.radians(PANEL['tilt_deg'])
        middle = PANEL['low_edge'] + depth * math.sin(tilt) / 2
        count = round((row['x1'] - row['x0']) / width)
        y = row['y']
        parts = []
        for i in range(count):
            x = row['x0'] + (i + 0.5) * width
            z = float(height(x, y))
            pitch = -slope_angle(x, y, width / 2)
            mesh = 'panel_dirty.glb' if i in DIRTY_PANELS.get(number, []) else 'panel_clean.glb'
            parts.append(self.visual(f'panel_{i}', mesh, f'{x} {y} {z:.3f} 0 {pitch:.4f} 0'))
            parts.append(box_collision(
                f'panel_{i}', f'{width} {depth} .05',
                f'{x} {y} {z + middle:.3f} {tilt:.4f} {pitch:.4f} 0'))
        for i in range(0, count + 1, 2):
            x = row['x0'] + i * width
            z = float(height(x, y))
            parts.append(self.visual(f'post_{i}', 'post.glb', f'{x} {y} {z:.3f} 0 0 0'))
        yield static_model(f'row_{number}', ''.join(parts))
        x, y = row['x0'] - 0.5, y - 1.3
        yield static_model(
            f'sign_{number}', self.visual('sign', f'sign_{number}.glb'),
            f'{x} {y} {float(height(x, y)):.3f} 0 0 0')

    def fence(self):
        # Position and direction of each piece, 3 m long. The ground ends behind the fence.
        pieces = []
        for y in (FIELD['y0'], FIELD['y1']):
            for x in np.arange(FIELD['x0'] + 1.5, FIELD['x1'], 3.0):
                pieces.append((x, y, f'0 {-slope_angle(x, y, 1.5):.4f} 0'))
        for x in (FIELD['x0'], FIELD['x1']):
            for y in np.arange(FIELD['y0'] + 1.5, FIELD['y1'], 3.0):
                pieces.append((x, y, '0 0 1.5708'))
        parts = []
        for i, (x, y, turn) in enumerate(pieces):
            z = float(height(x, y))
            parts.append(self.visual(
                f'fence_{i}', 'fence.glb', f'{x} {y} {z:.3f} {turn}', shadows=False))
            parts.append(box_collision(
                f'fence_{i}', '3 .06 1.6', f'{x} {y} {z + 0.8:.3f} {turn}'))
        yield static_model('fence', ''.join(parts))

    def depot(self):
        yield static_model(
            'depot',
            self.visual('depot', 'depot.glb')
            + box_collision('back', '.4 3.4 2.2', '-1.25 0 1.1 0 0 0'),
            f'{DEPOT[0]} {DEPOT[1]} 0 0 0 0')
        yield static_model(
            'inverter',
            self.visual('inverter', 'inverter.glb')
            + box_collision('box', '1.1 .9 1', '0 0 .5 0 0 0'),
            '-1.8 2.2 0 0 0 0')

    def surroundings(self):
        """Return more rows and trees outside of the fence.

        They are only there with high detail, so the robot must not touch them or see them
        with its LiDAR.
        """
        parts = []
        for i, y in enumerate((-46, -38.5, -31, -23.5, 21.5, 29, 36.5, 44, 51.5)):
            for j, x in enumerate((-22, 6, 34, 62)):
                if (i + j) % 7 == 5:
                    continue
                z = float(height(x, y)) - 0.15
                pose = f'{x} {y} {z:.3f} 0 {-slope_angle(x, y, 11):.4f} 0'
                parts.append(self.visual(
                    f'row_{i}_{j}', 'far_row.glb', pose, shadows=abs(y) < 32,
                    flags=HIDDEN_FROM_LIDAR))
        rng = np.random.default_rng(4)
        for i in range(46):
            angle = rng.uniform(0, 2 * math.pi)
            distance = rng.uniform(62, 115)
            x, y = 13 + distance * math.cos(angle), distance * math.sin(angle)
            size = rng.uniform(1.0, 1.9)
            pose = f'{x:.1f} {y:.1f} {float(height(x, y)) - 0.2:.2f} 0 0 {angle:.2f}'
            parts.append(self.visual(
                f'tree_{i}', f'tree{1 + i % 2}.glb', pose, shadows=False,
                flags=HIDDEN_FROM_LIDAR,
                scale=f'{size:.2f} {size:.2f} {size * 1.1:.2f}'))
        yield static_model('surroundings', ''.join(parts))

    @staticmethod
    def camera(name, topic, size, view, pose, rate=5):
        return f"""
      <sensor name="{name}" type="camera">
        <pose>{pose}</pose><topic>{topic}</topic>
        <gz_frame_id>{name}_optical</gz_frame_id><update_rate>{rate}</update_rate>
        <always_on>1</always_on>
        <camera>
          <horizontal_fov>{view}</horizontal_fov>
          <image><width>{size[0]}</width><height>{size[1]}</height><format>R8G8B8</format></image>
          <clip><near>.05</near><far>250</far></clip>
        </camera>
      </sensor>"""

    def camera_head(self):
        """Return the inspection camera. It turns on the mast to the angle on camera_pan."""
        size = (960, 540) if self.high else (480, 270)
        # Not on the topic of an image for ROS: the robot gets the images over the cable.
        sensor = self.camera(
            'inspection_camera', '/robot/inspection_camera_raw', size, 1.25, '.095 0 .055 0 .10 0')
        controller = system('joint-position-controller', 'JointPositionController', """
      <joint_name>camera_pan</joint_name><topic>/robot/camera_pan</topic>
      <p_gain>6</p_gain><d_gain>.8</d_gain><cmd_max>5</cmd_max><cmd_min>-5</cmd_min>""")
        return f"""
    <link name="camera_head"><pose>-.08 0 1.10 0 0 0</pose>
      {inertial(CAMERA_HEAD_KG, .15, .1, .1, '0 0 .05 0 0 0')}
      {self.visual('camera_head', 'camera_head.glb')}{sensor}
    </link>
    <joint name="camera_pan" type="revolute">
      <parent>base_link</parent><child>camera_head</child>
      <axis><xyz>0 0 1</xyz>
        <limit><lower>-3.2</lower><upper>3.2</upper><effort>8</effort><velocity>1.5</velocity></limit>
        <dynamics><damping>.3</damping></dynamics>
      </axis>
    </joint>
    {controller}"""

    def sensors(self):
        # No program needs the front camera, and drawing takes the most time on the CPU.
        size = (640, 360) if self.high else (320, 180)
        front_camera = self.camera(
            'front_camera', '/robot/front_camera', size, 1.5, '.51 0 .30 0 0 0',
            rate=5 if self.high else 1)
        rate_noise = ''.join(f'<{a}>{noise(0.002)}</{a}>' for a in 'xyz')
        acceleration_noise = ''.join(f'<{a}>{noise(0.03)}</{a}>' for a in 'xyz')
        # The horizontal noise is in degrees: 1.5 cm, like a receiver with RTK corrections.
        return f"""
      <sensor name="lidar" type="gpu_lidar">
        <pose>.27 0 .52 0 0 0</pose><topic>/robot/lidar</topic>
        <gz_frame_id>lidar</gz_frame_id><update_rate>10</update_rate>
        <always_on>1</always_on><visibility_mask>1</visibility_mask>
        <lidar>
          <scan>
            <horizontal>
              <samples>720</samples><min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle>
            </horizontal>
            <vertical><samples>1</samples><min_angle>0</min_angle><max_angle>0</max_angle></vertical>
          </scan>
          <range><min>.35</min><max>25</max><resolution>.01</resolution></range>
          {noise(0.01)}
        </lidar>
      </sensor>{front_camera}
      <sensor name="imu" type="imu">
        <topic>/robot/imu</topic><gz_frame_id>base_link</gz_frame_id>
        <always_on>1</always_on><update_rate>100</update_rate>
        <imu>
          <angular_velocity>{rate_noise}</angular_velocity>
          <linear_acceleration>{acceleration_noise}</linear_acceleration>
        </imu>
      </sensor>
      <sensor name="gnss" type="navsat">
        <pose>-.38 .14 .62 0 0 0</pose><topic>/robot/gnss</topic>
        <gz_frame_id>gnss</gz_frame_id><always_on>1</always_on><update_rate>5</update_rate>
        <navsat><position_sensing>
          <horizontal>{noise(0.015 / 111000)}</horizontal><vertical>{noise(0.03)}</vertical>
        </position_sensing></navsat>
      </sensor>"""

    def wheel(self, name, x, y):
        # The inertia around the axle is the wheel plus the rotor of the motor, seen through
        # the 40:1 gearbox.
        return f"""
    <link name="{name}_wheel"><pose>{x} {y} {WHEEL_RADIUS} 0 0 0</pose>
      <inertial><mass>4.5</mass>
        <inertia><ixx>.155</ixx><iyy>.30</iyy><izz>.155</izz></inertia>
      </inertial>{self.visual('wheel', 'wheel.glb')}
      <collision name="tyre">
        <geometry><sphere><radius>{WHEEL_RADIUS}</radius></sphere></geometry>
        <surface><friction><ode>
          <mu>.95</mu><mu2>.75</mu2><slip1>.00005</slip1><slip2>.0010</slip2>
          <fdir1 gz:expressed_in="base_link">1 0 0</fdir1>
        </ode></friction></surface>
      </collision>
    </link>
    <joint name="{name}" type="revolute">
      <parent>base_link</parent><child>{name}_wheel</child>
      <axis><xyz>0 1 0</xyz>
        <limit><lower>-1e16</lower><upper>1e16</upper></limit>
        <dynamics><damping>.15</damping><friction>1.2</friction></dynamics>
      </axis>
    </joint>
    {system('apply-joint-force', 'ApplyJointForce', f'<joint_name>{name}</joint_name>')}"""

    def robot(self):
        def fixed(link):
            return f"""
    <joint name="{link}_fixed" type="fixed">
      <parent>base_link</parent><child>{link}</child>
    </joint>"""

        wheels = ''.join(
            self.wheel(f'{side}_{end}', x * WHEEL_BASE / 2, y * TRACK / 2)
            for side, y in (('left', 1), ('right', -1))
            for end, x in (('front', 1), ('rear', -1)))
        odometry = """
        <odom_topic>/robot/truth</odom_topic><odom_frame>world</odom_frame>
        <robot_base_frame>base_link</robot_base_frame><dimensions>3</dimensions>
        <odom_publish_frequency>25</odom_publish_frequency>"""
        # Gazebo finds a visual by its name and the name of its link, so the lamp has its own.
        yield f"""
  <model name="robot"><pose>{DOCK[0]} {DOCK[1]} .07 0 0 0</pose>
    <link name="base_link">{inertial(58, .9, .5, .25, '.035 0 .24 0 0 0')}
      {box_collision('body', '1.02 .5 .22', '0 0 .33 0 0 0')}
      {self.visual('body', 'body.glb')}{self.sensors()}
    </link>
    <link name="lamp"><pose>-.08 0 1.02 0 0 0</pose>{inertial(.1, .07, .07, .07)}
      <visual name="status_light"><cast_shadows>false</cast_shadows>
        <geometry><cylinder><radius>.036</radius><length>.07</length></cylinder></geometry>
        {colour('.9 .6 0', glows=True)}
      </visual>
    </link>{fixed('lamp')}{self.camera_head()}
    <link name="payload"><pose>-.30 0 .30 0 0 0</pose>{inertial(PAYLOAD_KG, .1, .2, .1)}
    </link>{fixed('payload')}{wheels}
    {plugin('tyre_grip', 'TyreGrip', '<slip1>.00005</slip1><slip2>.0010</slip2>')}
    {plugin('drive_watchdog', 'DriveWatchdog')}
    {system('joint-state-publisher', 'JointStatePublisher', '<topic>/robot/joint_state</topic>')}
    {system('odometry-publisher', 'OdometryPublisher', odometry)}
  </model>"""

    def models(self):
        yield from self.ground()
        for number in ROWS:
            yield from self.row(number)
        yield from self.fence()
        yield from self.depot()
        if self.high:
            yield from self.surroundings()
        yield from self.robot()

    def sdf(self):
        shadows = str(self.high).lower()
        return f"""<?xml version="1.0"?>
<!-- Written by sim/make_world.py. Do not edit. -->
<sdf version="1.10" xmlns:gz="http://gazebosim.org/schema"><world name="farm">
  <physics name="physics" type="dart">
    <max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor>
    <dart><collision_detector>ode</collision_detector></dart>
  </physics>
  {system('physics', 'Physics')}
  {system('user-commands', 'UserCommands')}
  {system('scene-broadcaster', 'SceneBroadcaster')}
  {system('sensors', 'Sensors', '<render_engine>ogre2</render_engine>')}
  {system('imu', 'Imu')}
  {system('navsat', 'NavSat')}
  <spherical_coordinates>
    <surface_model>EARTH_WGS84</surface_model>
    <world_frame_orientation>ENU</world_frame_orientation>
    <latitude_deg>37.4</latitude_deg><longitude_deg>-5.9</longitude_deg>
    <elevation>30</elevation><heading_deg>0</heading_deg>
  </spherical_coordinates>
  <scene>
    <ambient>.62 .66 .74 1</ambient><background>.62 .74 .88 1</background>
    <shadows>{shadows}</shadows><grid>false</grid>{'<sky></sky>' if self.high else ''}
  </scene>
  <light type="directional" name="sun">
    <cast_shadows>{shadows}</cast_shadows><pose>0 0 30 0 0 0</pose>
    <diffuse>1 .94 .82 1</diffuse><specular>.5 .48 .42 1</specular>
    <intensity>1.6</intensity><direction>.45 .55 -.70</direction>
  </light>{''.join(self.models())}
</world></sdf>
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out')
    parser.add_argument('--detail', choices=('high', 'low'), default='high')
    parser.add_argument('--mesh-dir', default='/assets/meshes')
    args = parser.parse_args()
    with open(args.out, 'w', encoding='ascii') as out:
        out.write(World(args.mesh_dir, args.detail).sdf())


if __name__ == '__main__':
    main()
