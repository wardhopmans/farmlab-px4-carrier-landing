#!/usr/bin/env python3
"""Compose the vehicle model: stock x500, stock mono_cam, at the camera pose in config.yaml.

Written to sim/x500_mono_cam_down/ under the SAME name as PX4's stock model, so the
unchanged `make px4_sitl gz_x500_mono_cam_down` target spawns it once PX4_GZ_MODELS
points at sim/. Nothing in the PX4 tree is touched. Run by run.sh before every flight.

Config gives the camera in body FRD (x forward, y right, z down); Gazebo's model
frame is FLU (x forward, y left, z up), so y and z change sign.
"""
import math, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from landing import config
C = config.load(); x, y, z = config.get(C, 'vehicle.cam_xyz')
W, H, fx = config.get(C, 'camera.width'), config.get(C, 'camera.height'), config.get(C, 'camera.fx')
hfov = 2 * math.atan(W / 2 / fx)                   # the lab lens, from its measured fx
out = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'sim', 'x500_mono_cam_down')
os.makedirs(out, exist_ok=True)
pose = f"{x:.3f} {-y:.3f} {-z:.3f} 0 1.5707 0"
open(os.path.join(out, 'model.sdf'), 'w').write(f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="x500_mono_cam_down">
    <self_collide>false</self_collide>
    <include merge="true"><uri>model://x500</uri></include>
    <!-- The camera is an explicit link, not a merged sub-model: merged the sensor
         resolved to the right pose but its visual drew 0.3 m low. One link, one pose,
         same optics as PX4's stock mono_cam (1280x960, hfov 1.74, 30 Hz). -->
    <link name="camera_link">
      <pose relative_to="base_link">{pose}</pose>
      <inertial><mass>0.05</mass>
        <inertia><ixx>0.00004</ixx><iyy>0.00004</iyy><izz>0.00004</izz></inertia></inertial>
      <visual name="housing"><geometry><box><size>0.02 0.04 0.04</size></box></geometry>
        <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material></visual>
      <visual name="lens"><pose>0.015 0 0 0 1.5707 0</pose>
        <geometry><cylinder><radius>0.008</radius><length>0.01</length></cylinder></geometry>
        <material><ambient>0.2 0.2 0.25 1</ambient><diffuse>0.2 0.2 0.25 1</diffuse></material></visual>
      <sensor name="imager" type="camera">
        <gz_frame_id>camera_link</gz_frame_id>
        <always_on>1</always_on><update_rate>30</update_rate><visualize>false</visualize>
        <camera><horizontal_fov>{hfov:.4f}</horizontal_fov>
          <image><width>{W}</width><height>{H}</height></image>
          <clip><near>0.1</near><far>3000</far></clip></camera>
      </sensor>
    </link>
    <joint name="CameraJoint" type="fixed">
      <parent>base_link</parent><child>camera_link</child>
    </joint>
  </model>
</sdf>
""")
open(os.path.join(out, 'model.config'), 'w').write("""<?xml version="1.0"?>
<model><name>x500_mono_cam_down</name><version>1.0</version><sdf version="1.9">model.sdf</sdf>
<description>Stock x500 with the stock mono_cam at the lab vehicle's camera position (config.yaml).</description></model>
""")
print(f"[vehicle] camera at body FRD ({x:+.3f}, {y:+.3f}, {z:+.3f}), {W}x{H}, hfov {math.degrees(hfov):.1f} deg -> {os.path.normpath(out)}/model.sdf")
