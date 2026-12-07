from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import os


def generate_launch_description():
    ws_path = os.path.expanduser("~/roaf3d_ws_loop")

    default_devices_config = os.path.join(
        ws_path,
        "src",
        "siyi_camera",
        "camera_driver",
        "config",
        "devices.yaml",
    )

    devices_config_file = LaunchConfiguration("devices_config_file")
    selected_devices = LaunchConfiguration("selected_devices")

    launch_mission_adapter = LaunchConfiguration("launch_mission_adapter")
    launch_camera_executor = LaunchConfiguration("launch_camera_executor")
    launch_save_image_compat = LaunchConfiguration("launch_save_image_compat")

    service_wait_timeout_sec = LaunchConfiguration("service_wait_timeout_sec")

    target_device_id = LaunchConfiguration("target_device_id")
    save_image_compat_mode = LaunchConfiguration("save_image_compat_mode")
    save_image_service_name = LaunchConfiguration("save_image_service_name")
    save_image_service_wait_timeout_ms = LaunchConfiguration(
        "save_image_service_wait_timeout_ms"
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "devices_config_file",
            default_value=default_devices_config,
            description="Path to devices.yaml",
        ),

        DeclareLaunchArgument(
            "selected_devices",
            default_value="all",
            description=(
                "Devices to load/use. Supported examples: "
                "all, 0, 1, 0,1, model:a8mini, model:zt6, "
                "a8mini_front, zt6_front"
            ),
        ),

        # 给 mission_adapter 和 save_image_compat_adapter 使用。
        # selected_devices 是字符串选择器，不适合直接推导 service name；
        # target_device_id 明确指定兼容旧接口时实际拍照设备。
        DeclareLaunchArgument(
            "target_device_id",
            default_value="1",
            description="Target device id for mission_adapter and save_image compatibility service",
        ),

        DeclareLaunchArgument(
            "launch_mission_adapter",
            default_value="true",
            description="Whether to launch mission_adapter node",
        ),

        DeclareLaunchArgument(
            "launch_camera_executor",
            default_value="true",
            description="Whether to launch camera_executor node",
        ),

        DeclareLaunchArgument(
            "launch_save_image_compat",
            default_value="true",
            description="Whether to launch legacy /save_image compatibility adapter",
        ),

        DeclareLaunchArgument(
            "save_image_compat_mode",
            default_value="service",
            description=(
                "Compatibility mode for /save_image. "
                "service: call /gimbal_control/device_x and return real result. "
                "topic: publish /mission/command and return submitted."
            ),
        ),

        DeclareLaunchArgument(
            "save_image_service_name",
            default_value="save_image",
            description="Legacy SaveImage service name",
        ),

        DeclareLaunchArgument(
            "save_image_service_wait_timeout_ms",
            default_value="8000",
            description="Timeout for save_image compatibility adapter waiting/calling services",
        ),

        DeclareLaunchArgument(
            "service_wait_timeout_sec",
            default_value="3",
            description="CameraExecutor service wait timeout in seconds",
        ),

        Node(
            package="camera_driver",
            executable="gimbal_service_node",
            name="gimbal_service",
            output="screen",
            emulate_tty=True,
            parameters=[{
                "devices_config_file": devices_config_file,
                "selected_devices": selected_devices,
            }],
        ),

        Node(
            package="mission_adapter",
            executable="mission_adapter",
            name="mission_adapter",
            output="screen",
            emulate_tty=True,
            condition=IfCondition(launch_mission_adapter),
            parameters=[{
                "topics.rc_in": "/mavros/rc/in",
                "topics.digital": "/custom/digital",
                "topics.analog": "/custom/analog",
                "topics.mission_out": "/mission/command",

                "target_device_id": target_device_id,

                "rc.yaw_channel": 11,
                "rc.pitch_channel": 10,
                "rc.pwm_min": 1050,
                "rc.pwm_mid": 1500,
                "rc.pwm_max": 1950,
                "rc.deadzone": 5,
                "rc.max_speed": 100,

                "analog.input_is_speed": True,
                "analog.deadzone": 3.0,
                "analog.max_speed": 100.0,

                "digital.photo_cmd": 1,
                "digital.record_start_cmd": 2,
                "digital.record_stop_cmd": 3,
            }],
        ),

        Node(
            package="camera_executor",
            executable="camera_executor",
            name="camera_executor",
            output="screen",
            emulate_tty=True,
            condition=IfCondition(launch_camera_executor),
            parameters=[{
                "devices_config_file": devices_config_file,
                "selected_devices": selected_devices,
                "service_wait_timeout_sec": service_wait_timeout_sec,

                "remap_to_single_selected_device": True,
                "default_device_id": -1,

                "steering_publish_rate_hz": 20.0,
                "steering_timeout_ms": 300,
            }],
        ),

        Node(
            package="mission_adapter",
            executable="save_image_compat_adapter",
            name="save_image_compat_adapter",
            output="screen",
            emulate_tty=True,
            condition=IfCondition(launch_save_image_compat),
            parameters=[{
                "mode": save_image_compat_mode,
                "target_device_id": target_device_id,
                "save_image_service_name": save_image_service_name,
                "mission_topic": "/mission/command",

                # 建议 save_image_compat_adapter 里支持：
                # 如果 gimbal_control_service 为空，则自动生成：
                # /gimbal_control/device_<target_device_id>
                "gimbal_control_service": "",

                "service_wait_timeout_ms": save_image_service_wait_timeout_ms,
            }],
        ),
    ])