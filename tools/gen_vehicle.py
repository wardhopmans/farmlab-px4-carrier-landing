#!/usr/bin/env python3
"""Compose the vehicle model: stock x500, stock mono_cam, at the camera pose in config.yaml.

Written to sim/x500_mono_cam_down/ under the SAME name as PX4's stock model, so the
unchanged `make px4_sitl gz_x500_mono_cam_down` target spawns it once PX4_GZ_MODELS
points at sim/. Nothing in the PX4 tree is touched. Run by run.sh before every flight.

Config gives the camera in body FRD (x forward, y right, z down); Gazebo's model
frame is FLU (x forward, y left, z up), so y and z change sign.
"""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from landing import config
C = config.load(); x, y, z = config.get(C, 'vehicle.cam_xyz')
out = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'sim', 'x500_mono_cam_down')
os.makedirs(out, exist_ok=True)
pose = f"{x:.3f} {-y:.3f} {-z:.3f} 0 1.5707 0"
open(os.path.join(out, 'model.sdf'), 'w').write(f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="x500_mono_cam_down">
    <self_collide>false</self_collide>
    <include merge="true"><uri>model://x500</uri></include>
    <include merge="true">
      <uri>model://mono_cam</uri>
      <pose>{pose}</pose>
      <name>mono_cam</name>
    </include>
    <joint name="CameraJoint" type="fixed">
      <parent>base_link</parent>
      <child>camera_link</child>
      <pose relative_to="base_link">{pose}</pose>
    </joint>
  </model>
</sdf>
""")
open(os.path.join(out, 'model.config'), 'w').write("""<?xml version="1.0"?>
<model><name>x500_mono_cam_down</name><version>1.0</version><sdf version="1.9">model.sdf</sdf>
<description>Stock x500 with the stock mono_cam at the lab vehicle's camera position (config.yaml).</description></model>
""")
print(f"[vehicle] camera at body FRD ({x:+.3f}, {y:+.3f}, {z:+.3f}) -> {os.path.normpath(out)}/model.sdf")
