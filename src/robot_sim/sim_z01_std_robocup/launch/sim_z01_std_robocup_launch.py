from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import os

# ── RoboCup multi-robot simulation usage notes ────────────────────────────────────────
# This launch only starts the **simulation process**: one MuJoCo window + 6 robots (robot_01..robot_06),
# each with its own set of /robot_0X/* topics, plus the /sim/* global topics and /reset_* services.
#
# The 6 control stacks (robot_control / robot_rl_manager) are not started in this launch;
# each must be started with topic remaps (ROS 2 remaps match whole names, so every topic must be written out);
# see the package README for the full remap list.
#
#   ros2 launch sim_z01_std_robocup sim_z01_std_robocup_launch.py
#
# When using just one of them for single-robot integration, you can start only this simulation + one control stack with remaps.

ROS_NODE_LOG_ARGS = ["--ros-args", "--disable-external-lib-logs"]

def generate_launch_description():
    # Simulation record files go to logs/mj_sim under the current working directory (consistent with the other sim packages).
    current_dir = os.getcwd()
    logs_dir = os.path.join(current_dir, 'logs', 'mj_sim')
    os.makedirs(logs_dir, exist_ok=True)

    sim_node = Node(
        package='sim_z01_std_robocup',
        executable='sim_z01_std_robocup',
        name='sim_z01_std_robocup',
        # Explicit namespace: this node's topic names are already absolute "/robot/..." (built with topic_prefix),
        # so namespace only affects the node's own FQN. Why it must be given explicitly is explained at the top of the config YAML.
        namespace='robot',
        output='screen',
        arguments=ROS_NODE_LOG_ARGS,
        parameters=[
            # Param 0: this sim package's config YAML (publish rates, spawn rules, cameras, etc.)
            PathJoinSubstitution([
                FindPackageShare('sim_z01_std_robocup'),
                'config/sim_z01_std_robocup.yaml'
            ]),
            # Param 1: model path (installed with mj_sim; assets come from robot_assets/Z01_std_robocup)
            {
                'xml_path': PathJoinSubstitution([
                    FindPackageShare('mj_sim'),
                    'description/Z01_std_robocup/xml/Z01_std_robocup.xml'
                ]),
                'record_folder': logs_dir
            }
        ]
    )

    return LaunchDescription([sim_node])
