"""The lidar's mount on the robot: base_link -> livox_frame, for the Orin's own nodes.

The flat scans this once made (/scan, /scan_walls) were for perception's Nav2 and AMCL; both
are gone, and the scans with them (2026-12-03).

This file runs on the Orin as ~/bin/lidar_nav.launch.py (lidar-scan.service);
the copy in the robot repo's env/ is for the record.

    ros2 launch ~/bin/lidar_nav.launch.py
    ros2 launch ~/bin/lidar_nav.launch.py lidar_z:=0.12 lidar_pitch:=0.356

Runs next to the Livox driver.

Mount: measured 20.4 deg nose-down from the MID360's own accelerometer
(2026-09-24). Nose-down is POSITIVE pitch about y under REP-103: the sensor x
axis maps to (cos p, 0, -sin p). The x/y/z offset from base_link (body centre)
is not measured yet - the defaults are guesses; measure and pass them in.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration as L
from launch_ros.actions import Node

ARGS = {  # name: (default, meaning)
    "lidar_x": ("0.20", "m forward of base_link"),
    "lidar_y": ("0.0", "m left of base_link"),
    "lidar_z": ("0.10", "m above base_link"),
    "lidar_pitch": ("0.356", "rad nose-down (20.4 deg)"),
}


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v, description=d)
         for k, (v, d) in ARGS.items()] + [
        Node(package="tf2_ros", executable="static_transform_publisher",
             name="tf_base_link_livox",
             arguments=["--x", L("lidar_x"), "--y", L("lidar_y"),
                        "--z", L("lidar_z"), "--pitch", L("lidar_pitch"),
                        "--frame-id", "base_link", "--child-frame-id", "livox_frame"]),
    ])
