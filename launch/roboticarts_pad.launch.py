# Copyright (C) 2026, Robotic Arts
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.
#
# Author: Robert Vasquez Zavaleta

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():

    declared_arguments = []

    declared_arguments.append(
        DeclareLaunchArgument(
            "cmd_vel",
            default_value="/robot/robot_base_controller/cmd_vel",
            description="Command velocity topic"
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "joy_dev",
            default_value="/dev/input/js_robot",
            description="Joystick device path"
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "driver",
            default_value="generic",
            description="Joystick driver configuration name"
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "pad",
            default_value="terios",
            description="Pad configuration name"
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "pad_twist",
            default_value=PathJoinSubstitution([
                FindPackageShare("roboticarts_pad"),
                "config",
                "pad_twist.yaml"
            ]),
            description="Pad twist configuration file"
        )
    )

    cmd_vel = LaunchConfiguration("cmd_vel")
    joy_dev = LaunchConfiguration("joy_dev")
    driver = LaunchConfiguration("driver")
    pad = LaunchConfiguration("pad")
    pad_twist = LaunchConfiguration("pad_twist")

    pad_map_path = PathJoinSubstitution([
        FindPackageShare("roboticarts_pad"),
        "config",
        PythonExpression(["'", driver, "_", pad, ".yaml'"])
    ])

    joy_node = Node(
        package="joy",
        executable="joy_node",
        name="joy",
        output="screen",
        respawn=True,
        parameters=[
            {"dev": joy_dev}
        ]
    )

    roboticarts_pad_node = Node(
        package="roboticarts_pad",
        executable="roboticarts_pad_node",
        name="roboticarts_pad",
        output="screen",
        parameters=[
            pad_map_path,
            pad_twist,
            {
                "cmd_vel_topic": cmd_vel,
                "pad_settings.driver": driver,
                "pad_settings.use_stamped_vel": True
            }
        ]
    )

    return LaunchDescription(
        declared_arguments + [
            joy_node,
            roboticarts_pad_node
        ]
    )