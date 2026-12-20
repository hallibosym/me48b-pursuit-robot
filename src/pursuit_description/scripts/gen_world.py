#!/usr/bin/env python3
"""Generate the Gazebo (Harmonic) office world(s) from config/building.yaml.

Usage: gen_world.py [building.yaml] [out_dir]
Writes office.sdf (normal lighting) and office_dark.sdf (low-light scenario).
"""
import math
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)


def wall_segments(w):
    (x1, y1), (x2, y2) = w['from'], w['to']
    horizontal = abs(y1 - y2) < 1e-6
    a0, a1 = (min(x1, x2), max(x1, x2)) if horizontal else (min(y1, y2), max(y1, y2))
    pieces, cur = [], a0
    for g0, g1 in sorted(w.get('gaps', [])):
        if g0 > cur:
            pieces.append((cur, g0))
        cur = max(cur, g1)
    if cur < a1:
        pieces.append((cur, a1))
    for p0, p1 in pieces:
        if horizontal:
            yield (p0 + p1) / 2, y1, p1 - p0, None
        else:
            yield x1, (p0 + p1) / 2, None, p1 - p0


def box_model(name, x, y, sx, sy, sz, color, static=True):
    r, g, b = color
    return f"""
    <model name="{name}">
      <static>{'true' if static else 'false'}</static>
      <pose>{x:.3f} {y:.3f} {sz / 2:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
          <material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material></visual>
      </link>
    </model>"""


def person_model(p):
    r, h, t = p['radius'], p['height'], p['temperature']
    body_h = h - 0.25
    thermal = (f'<plugin filename="gz-sim-thermal-system" name="gz::sim::systems::Thermal">'
               f'<temperature>{t}</temperature></plugin>')
    x, y = p['start']
    return f"""
    <model name="person">
      <static>false</static>
      <pose>{x} {y} 0 0 0 0</pose>
      <link name="link">
        <gravity>false</gravity>
        <inertial><mass>70</mass><inertia><ixx>5</ixx><iyy>5</iyy><izz>1</izz></inertia></inertial>
        <visual name="body">
          <pose>0 0 {body_h / 2:.3f} 0 0 0</pose>
          <geometry><cylinder><radius>{r}</radius><length>{body_h:.3f}</length></cylinder></geometry>
          <material><ambient>1 0 1 1</ambient><diffuse>1 0 1 1</diffuse><specular>0.1 0.1 0.1 1</specular></material>
          {thermal}
        </visual>
        <visual name="head">
          <pose>0 0 {body_h + 0.13:.3f} 0 0 0</pose>
          <geometry><sphere><radius>0.12</radius></sphere></geometry>
          <material><ambient>0.9 0.75 0.6 1</ambient><diffuse>0.9 0.75 0.6 1</diffuse></material>
          {thermal}
        </visual>
      </link>
    </model>"""


def security_camera(c, res, rate):
    x, y, z, R, P, Y = c['pose']
    w, h = res
    return f"""
    <model name="{c['name']}">
      <static>true</static>
      <pose>{x} {y} {z} {R} {P} {Y}</pose>
      <link name="link">
        <visual name="housing"><geometry><box><size>0.18 0.1 0.1</size></box></geometry>
          <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material></visual>
        <sensor name="cam" type="camera">
          <always_on>true</always_on>
          <update_rate>{rate}</update_rate>
          <topic>security/{c['name']}/image</topic>
          <gz_frame_id>{c['name']}</gz_frame_id>
          <camera>
            <horizontal_fov>{c['hfov']}</horizontal_fov>
            <image><width>{w}</width><height>{h}</height><format>R8G8B8</format></image>
            <clip><near>0.1</near><far>30</far></clip>
          </camera>
        </sensor>
      </link>
    </model>"""


def world(b, dark=False):
    th, wh = b['wall_thickness'], b['wall_height']
    parts = []
    k = 0
    for w in b['walls']:
        for cx, cy, lx, ly in wall_segments(w):
            sx = lx + th if lx is not None else th
            sy = ly + th if ly is not None else th
            parts.append(box_model(f'wall_{k}', cx, cy, sx, sy, wh, (0.85, 0.82, 0.74)))
            k += 1
    for f in b['furniture']:
        sx, sy, sz = f['size']
        parts.append(box_model(f['name'], *f['center'], sx, sy, sz, f.get('color', (0.5, 0.5, 0.5))))
    parts.append(person_model(b['person']))
    for c in b['security_cameras']:
        parts.append(security_camera(c, b['security_camera_resolution'], b['security_camera_rate']))

    if dark:
        ambient, sun, bg = '0.02 0.02 0.02 1', '0.03 0.03 0.03 1', '0.0 0.0 0.0 1'
        lamps = ''
    else:
        ambient, sun, bg = '0.55 0.55 0.55 1', '0.75 0.75 0.75 1', '0.7 0.7 0.75 1'
        lamps = ''.join(f"""
    <light name="lamp_{i}" type="point">
      <pose>{x} {y} 2.3 0 0 0</pose>
      <diffuse>0.35 0.35 0.33 1</diffuse><specular>0.05 0.05 0.05 1</specular>
      <attenuation><range>8</range><constant>0.6</constant><linear>0.08</linear><quadratic>0.01</quadratic></attenuation>
      <cast_shadows>false</cast_shadows>
    </light>""" for i, (x, y) in enumerate([(-4, 3), (4, 3), (-4, -3), (4, -3), (-4, 0), (4, 0)]))

    return f"""<?xml version="1.0"?>
<!-- AUTO-GENERATED by pursuit_description/scripts/gen_world.py from config/building.yaml. Do not edit. -->
<sdf version="1.9">
  <world name="office">
    <physics name="2ms" type="ode"><max_step_size>0.002</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <scene><ambient>{ambient}</ambient><background>{bg}</background><shadows>false</shadows><grid>false</grid></scene>
    <atmosphere type="adiabatic"><temperature>293.15</temperature><temperature_gradient>0.0</temperature_gradient></atmosphere>
    <light name="sun" type="directional">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>{sun}</diffuse><specular>0.1 0.1 0.1 1</specular>
      <direction>-0.3 0.2 -0.9</direction>
    </light>{lamps}
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <material><ambient>0.55 0.55 0.58 1</ambient><diffuse>0.55 0.55 0.58 1</diffuse></material></visual>
      </link>
    </model>{''.join(parts)}
  </world>
</sdf>
"""


def main():
    cfg = sys.argv[1] if len(sys.argv) > 1 else os.path.join(PKG, 'config', 'building.yaml')
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(PKG, 'worlds')
    with open(cfg) as f:
        b = yaml.safe_load(f)
    os.makedirs(out, exist_ok=True)
    for name, dark in (('office.sdf', False), ('office_dark.sdf', True)):
        with open(os.path.join(out, name), 'w') as f:
            f.write(world(b, dark))
        print('wrote', os.path.join(out, name))


if __name__ == '__main__':
    main()
