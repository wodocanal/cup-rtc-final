"""Generate the FROB Gazebo model; coordinates are relative to the floor at axle midpoint."""

from pathlib import Path
from xml.sax.saxutils import escape


def robot_sdf(mesh_path):
    """Return a self-contained SDF model fragment using FROB's millimetre CAD mesh."""
    mesh_uri = escape(Path(mesh_path).resolve(strict=True).as_uri())
    wheels = []
    plugin_joints = []
    for name, x, y, diagonal in (
        ("front_left", 0.080, 0.102, -1),
        ("front_right", 0.080, -0.102, 1),
        ("back_left", -0.080, 0.102, 1),
        ("back_right", -0.080, -0.102, -1),
    ):
        # Spherical contacts rotate about +Y. The grippy diagonal stays in the chassis
        # frame as each wheel spins; CAD already includes the four wheel visuals.
        wheels.append(f'''
        <link name="{name}">
          <pose>{x} {y} 0.050 0 0 0</pose>
          <inertial><mass>0.14</mass><inertia><ixx>0.000112</ixx><iyy>0.000175</iyy><izz>0.000112</izz></inertia></inertial>
          <collision name="contact">
            <geometry><sphere><radius>0.050</radius></sphere></geometry>
            <surface><friction><ode><mu>1</mu><mu2>0</mu2>
              <fdir1 gz:expressed_in="base_link">1 {diagonal} 0</fdir1>
            </ode></friction></surface>
          </collision>
        </link>
        <joint name="{name}_axle" type="revolute"><parent>base_link</parent><child>{name}</child>
          <axis><xyz>0 1 0</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis>
        </joint>''')
        plugin_joints.append(f"<{name}_joint>{name}_axle</{name}_joint>")
    return f"""<model name="frob" xmlns:gz="http://gazebosim.org/schema" canonical_link="base_link">
      <link name="base_link">
        <inertial><pose>0 0 .085 0 0 0</pose><mass>3.2</mass>
          <inertia><ixx>.024</ixx><iyy>.036</iyy><izz>.042</izz></inertia></inertial>
        <visual name="cad"><visibility_flags>2</visibility_flags>
          <geometry><mesh><uri>{mesh_uri}</uri><scale>.001 .001 .001</scale></mesh></geometry>
          <material><ambient>.40 .46 .52 1</ambient><diffuse>.55 .62 .70 1</diffuse></material>
        </visual>
        <collision name="body"><pose>0 0 .11 0 0 0</pose>
          <geometry><box><size>.283 .172 .13</size></box></geometry></collision>
        <collision name="front_tool"><pose>.215 0 .083 0 0 0</pose>
          <geometry><box><size>.185 .09 .035</size></box></geometry></collision>
        <sensor name="front_camera" type="camera">
          <pose>.17 0 .20 0 0 0</pose><topic>/copper/camera/image</topic><gz_frame_id>camera_optical</gz_frame_id>
          <always_on>true</always_on><update_rate>12</update_rate>
          <camera><horizontal_fov>1.25</horizontal_fov><image><width>640</width><height>480</height><format>R8G8B8</format></image>
            <clip><near>.025</near><far>8</far></clip><visibility_mask>1</visibility_mask></camera>
        </sensor>
        <sensor name="c1" type="gpu_lidar">
          <pose>.162 0 .039 3.14159265359 0 3.14159265359</pose>
          <topic>/copper/scan_raw</topic><gz_frame_id>laser</gz_frame_id><always_on>true</always_on><update_rate>10</update_rate>
          <lidar><scan><horizontal><samples>720</samples><resolution>1</resolution>
            <min_angle>-3.14159265359</min_angle><max_angle>3.13286600733</max_angle></horizontal></scan>
            <range><min>.05</min><max>8</max><resolution>.001</resolution></range>
            <noise><type>gaussian</type><mean>0</mean><stddev>.002</stddev></noise><visibility_mask>1</visibility_mask></lidar>
        </sensor>
      </link>
      {"".join(wheels)}
      <plugin filename="gz-sim-mecanum-drive-system" name="gz::sim::systems::MecanumDrive">
        {"".join(plugin_joints)}
        <wheel_separation>.204</wheel_separation><wheelbase>.160</wheelbase><wheel_radius>.050</wheel_radius>
        <topic>/copper/cmd_vel</topic><odom_topic>/copper/odom</odom_topic><tf_topic>/copper/odom_tf</tf_topic>
        <frame_id>odom</frame_id><child_frame_id>base_link</child_frame_id><odom_publish_frequency>40</odom_publish_frequency>
      </plugin>
    </model>"""
