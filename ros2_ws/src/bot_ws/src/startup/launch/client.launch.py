from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_prefix, get_package_share_directory

def generate_launch_description():
  nodes = []

  pkg_path = get_package_share_directory('startup')

  # Increase CycloneDDS MaxBlockedTime so service responses from the
  # controller_manager aren't dropped when the 50 Hz control loop is busy.
  cyclone_cfg = os.path.join(pkg_path, 'config', 'cyclonedds.xml')
  nodes.append(SetEnvironmentVariable('CYCLONEDDS_URI', cyclone_cfg))
  # qos_override_file = os.path.join(pkg_path, 'config', 'qos_overrides.yaml')
  # qos_override = SetEnvironmentVariable(
  #   'RMW_QOS_OVERRIDES_FILE',
  #   qos_override_file
  # )

  # Get URDF via xacro
  xacro_file = os.path.join(pkg_path, 'urdf', 'gptpet.xacro')
  robot_description_content = Command(['xacro ', xacro_file])
  
  ## ROS CONTROL ##
  robot_description = {'robot_description': robot_description_content}
  robot_controllers = os.path.join(pkg_path, 'config', 'controllers.yaml')
  # Motor PID / firmware tuning for the /gptpet_motors parameter node that the
  # gptpet_hardware plugin creates inside ros2_control_node (see motor_tuning.yaml).
  motor_tuning = os.path.join(pkg_path, 'config', 'motor_tuning.yaml')
  # The controller's reference comes through the tilt guard (below): /cmd_vel -> tilt_guard ->
  # /cmd_vel_safe. tilt_guard:=false puts it back on /cmd_vel directly (debugging only).
  nodes.insert(0, DeclareLaunchArgument(
    'tilt_guard', default_value='true',
    description='Gate /cmd_vel on the IMU tilt (scripts/tilt_guard.py); false drives the controller from /cmd_vel directly'))
  reference_topic = PythonExpression(
    ["'/cmd_vel_safe' if '", LaunchConfiguration('tilt_guard'), "'.lower() in ('true', '1') else '/cmd_vel'"])
  control_node = Node(
    package='controller_manager',
    executable='ros2_control_node',
    parameters=[robot_description, robot_controllers, motor_tuning, {
      'use_sim_time': False,
    }],
    output='both',
    remappings=[
      ('/mecanum_drive_controller/reference_unstamped', reference_topic),
    ],
  )
  spawner_script = os.path.join(
    get_package_prefix('startup'), 'lib', 'startup', 'spawn_controllers.py',
  )

  # Custom spawner with 120s per-call timeout — the standard ros2_control
  # spawner hardcodes 10s which is too short for DDS on the non-RT Jetson Nano.
  # joint_state_broadcaster must be active before mecanum_drive_controller.
  # JSB spawned at 15s; mecanum at 30s (gives JSB ~15s to complete its 3 calls).
  # Server Nav2 is delayed 45s so mecanum is active before Nav2 starts.
  spawn_joint_state = TimerAction(
    period=15.0,
    actions=[ExecuteProcess(
      cmd=['python3', spawner_script, 'joint_state_broadcaster'],
      output='screen',
    )],
  )
  spawn_mecanum = TimerAction(
    period=30.0,
    actions=[ExecuteProcess(
      cmd=['python3', spawner_script, 'mecanum_drive_controller'],
      output='screen',
    )],
  )
  nodes.extend([
    control_node,
    spawn_joint_state,
    spawn_mecanum,
  ])
  
  ## KINECT ##
  # kinect:=false skips it. The kinect_ros2 fork (submodule) waits for the device instead of dying
  # (the old node died at startup: FREENECT - NO DEVICES, then a segfault), opens only the camera and
  # motor subdevices (no audio firmware upload on the shared USB hub, which once coincided with the
  # ESP32's serial link stalling), publishes registered depth at publish_rate_hz (5 Hz: the frames
  # cross the WiFi to gpt-pet-mcp on the server; `ros-humble-image-transport-plugins` on the Jetson
  # adds the compressed topics it reads) and drives the tilt motor from the `tilt_deg` parameter
  # (gpt-pet-mcp's do_look). respawn restarts it when the Kinect drops off the USB bus.
  nodes.insert(0, DeclareLaunchArgument(
    'kinect', default_value='true', description='Run the Kinect camera node'))
  nodes.append(
    Node(
      package="kinect_ros2",
      executable="kinect_ros2_node",
      name="kinect_ros2",
      namespace="kinect",
      parameters=[
        {"use_sim_time": False, "depth_registered": True, "publish_rate_hz": 5.0, "tilt_deg": 0.0}
      ],
      respawn=True,
      respawn_delay=5.0,
      condition=IfCondition(LaunchConfiguration('kinect')),
    )
  )
  
  # IMU ##
  nodes.append(
    Node(
      package="ros2_icm20948",
      executable="icm20948_node",
      name="icm20948_node",
      parameters=[
        {"i2c_address": 0x69},
        {"frame_id": "imu_icm20948"},
        {"pub_rate": 50},
        {"use_sim_time": False},
      ],
    )
  )
  
  # LIDAR (RPLIDAR A1) ##
  nodes.append(
    Node(
      package="rplidar_ros",
      executable="rplidar_node",
      name="rplidar_node",
      parameters=[
        {"channel_type": "serial"},
        {"serial_port": "/dev/ttyUSB0"},
        {"serial_baudrate": 115200},
        {"frame_id": "laser"},
        {"inverted": False},
        {"angle_compensate": True},
        {"scan_mode": "Sensitivity"},
      ],
      output="screen",
    )
  )
  
  ## TILT GUARD ##
  # Stops the robot when its body is no longer level (a wheel on a shoe, a cable, a book; or lifted):
  # relays /cmd_vel to /cmd_vel_safe, the controller's reference, and zeros it while the IMU reads a
  # tilt beyond config/tilt_guard.yaml's stop_deg or is silent. While stopped, only the command that
  # reverses the climb passes (the escape). Every source publishes /cmd_vel (Nav2 through the
  # server's cmd_vel_shaper, gpt-pet-mcp, teleop, the bin scripts), so every source is covered; if
  # the guard is down the controller gets no reference and stops within reference_timeout. Status:
  # /tilt_guard/status (JSON). Parameters change live: ros2 param set /tilt_guard stop_deg 9.0
  nodes.append(
    Node(
      package="startup",
      executable="tilt_guard",
      name="tilt_guard",
      parameters=[os.path.join(pkg_path, 'config', 'tilt_guard.yaml'), {"use_sim_time": False}],
      output="screen",
      respawn=True,
      respawn_delay=2.0,
      condition=IfCondition(LaunchConfiguration('tilt_guard')),
    )
  )

  ## FOXGLOVE BRIDGE ##
  # Lets the Foxglove desktop app connect straight to the robot (Open connection ->
  # Foxglove WebSocket -> ws://gptpetclient.local:8765) with no ROS install on the laptop.
  # Idle cost on the Nano is small; it only forwards what the client subscribes to.
  # Disable with: ros2 launch startup client.launch.py foxglove:=false
  nodes.insert(0, DeclareLaunchArgument(
    'foxglove', default_value='true',
    description='Run foxglove_bridge on the robot (ws port 8765)'))
  nodes.append(
    Node(
      package="foxglove_bridge",
      executable="foxglove_bridge",
      name="foxglove_bridge",
      parameters=[{
        "port": 8765,
        "address": "0.0.0.0",
        "send_buffer_limit": 10000000,
        "use_sim_time": False,
      }],
      condition=IfCondition(LaunchConfiguration('foxglove')),
      output="screen",
    )
  )

  # NOTE: mecanum_drive_controller publishes wheel odometry on
  # /mecanum_drive_controller/odometry only; odom TF is provided by EKF on server.
  
  # ## TOPIC REMAPPING ##
  # # Remap /cmd_vel to /mecanum_drive_controller/reference
  # nodes.append(
  #   Node(
  #     package="topic_tools",
  #     executable="relay",
  #     name="cmd_vel_relay",
  #     arguments=["/cmd_vel", "/mecanum_drive_controller/reference"],
  #     parameters=[{"lazy": False}]
  #   )
  # )
  
  # # Remap /mecanum_drive_controller/odometry to /odom  
  # nodes.append(
  #   Node(
  #     package="topic_tools",
  #     executable="relay",
  #     name="odom_relay", 
  #     arguments=["/mecanum_drive_controller/odometry", "/odom"],
  #     parameters=[{"lazy": False}]
  #   )
  # )

  return LaunchDescription(nodes)
