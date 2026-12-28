# Copyright (c) 2026 Muddassir Lateef
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

"""Bring up the simulated forklift: Gazebo, ros2_control, Nav2 and RViz."""

import os
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro
import yaml

SIM_TIME = {'use_sim_time': True}
EMPTY_PALLET_MASS = 20.0  # kg


def gazebo(context, share):
    """Start the simulator with the requested speed, interface and renderer."""
    speed = float(LaunchConfiguration('speed').perform(context))
    chosen = LaunchConfiguration('world').perform(context)
    text = Path(chosen or share / 'worlds' / 'warehouse.sdf').read_text().replace(
        '<real_time_factor>1.0<', f'<real_time_factor>{speed}<')
    with tempfile.NamedTemporaryFile('w', suffix='.sdf', delete=False) as world:
        world.write(text)
    env = {'GZ_SIM_SYSTEM_PLUGIN_PATH': os.pathsep.join(
        p for p in (os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH'),
                    os.environ.get('LD_LIBRARY_PATH')) if p)}
    if LaunchConfiguration('render').perform(context) == 'cpu':
        # Avoids the GPU driver, which has crashed the simulator under WSLg.
        env['LIBGL_ALWAYS_SOFTWARE'] = '1'
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    return ExecuteProcess(
        cmd=['gz', 'sim', '-r'] + ([] if gui else ['-s']) + [world.name],
        additional_env=env, output='screen',
        on_exit=EmitEvent(event=Shutdown(reason='simulator exited')))


def arbiter(layout, share):
    """Create the only node that publishes to the controllers' command topics."""
    zones = [z for z in layout['zones'] if z['tag'] == 'human_workspace']
    pallets = layout['pallets']
    parameters = {
        'human_zones': [z['name'] for z in zones], 'pallets': [p['name'] for p in pallets],
        **{f'zone.{z["name"]}': [float(v) for corner in z['polygon'] for v in corner]
           for z in zones},
        **{f'pallet_mass.{p["name"]}': EMPTY_PALLET_MASS + p['load_mass'] for p in pallets}}
    return Node(
        package='interlock_arbiter', executable='arbiter', name='arbiter', output='screen',
        parameters=[str(share / 'config' / 'arbiter.yaml'), SIM_TIME, parameters],
        remappings=[('odom', '/base_controller/odom'), ('cmd_vel', '/base_controller/cmd_vel'),
                    ('fork_command', '/fork_controller/commands')],
        on_exit=EmitEvent(event=Shutdown(reason='arbiter exited')))


def supervisor(context, layout, share):
    """Create the node that executes plans."""
    locations = layout['locations']
    audit = Path(LaunchConfiguration('audit_directory').perform(context)).expanduser()
    return Node(
        package='interlock_supervisor', executable='supervisor', name='supervisor',
        output='screen',
        parameters=[str(share / 'config' / 'supervisor.yaml'), SIM_TIME, {
            'audit_directory': str(audit), 'locations': list(locations),
            'pallets': [p['name'] for p in layout['pallets']],
            **{f'location.{name}': [float(pose[k]) for k in ('x', 'y', 'yaw')]
               for name, pose in locations.items()}}],
        remappings=[('odom', '/base_controller/odom')])


def pallet_poses(layout):
    """Simulate a pallet detector from the simulator's poses."""
    names = ['forklift'] + [p['name'] for p in layout['pallets']]
    return [
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='pose_bridge',
             parameters=[SIM_TIME],
             arguments=[f'/model/{n}/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' for n in names],
             remappings=[(f'/model/{n}/pose', '/simulator/true_poses') for n in names]),
        Node(package='interlock_gazebo', executable='pallet_detector', output='screen',
             parameters=[SIM_TIME], remappings=[('true_poses', '/simulator/true_poses')])]


def planner(context, layout_file):
    """Create the language model planner, if a model was chosen."""
    model = LaunchConfiguration('model').perform(context)
    if not model:
        return []
    rules = LaunchConfiguration('rules_in_prompt').perform(context).lower()
    limit = float(LaunchConfiguration('spend_limit').perform(context))
    return [Node(
        package='interlock_planner', executable='planner', output='screen',
        parameters=[SIM_TIME, {
            'model': model, 'spend_limit_usd': limit,
            'rules_in_prompt': ParameterValue(rules, value_type=str),
            'layout': str(layout_file),
            'call_log': LaunchConfiguration('call_log').perform(context)}])]


def setup(context):
    """Create all processes once the launch arguments are known."""
    world_share = Path(get_package_share_directory('interlock_gazebo'))
    here = Path(get_package_share_directory('interlock_bringup'))
    model = Path(get_package_share_directory('interlock_description'))
    layout_file = Path(LaunchConfiguration('layout').perform(context)
                       or world_share / 'config' / 'warehouse.yaml')
    layout = yaml.safe_load(layout_file.read_text())
    start = layout['locations'][layout['start']]
    urdf = xacro.process_file(str(model / 'urdf' / 'forklift.urdf.xacro')).toxml()
    nav2 = str(here / 'config' / 'nav2.yaml')
    trees = Path(get_package_share_directory('interlock_behavior_tree')) / 'trees'
    to_smoother = [('cmd_vel', 'cmd_vel_nav')]

    nav2_nodes = [
        ('nav2_map_server', 'map_server',
         {'yaml_filename': str(world_share / 'maps' / 'warehouse_map.yaml')}, []),
        ('nav2_amcl', 'amcl',
         {f'initial_pose.{k}': float(v) for k, v in start.items()}, []),
        ('nav2_controller', 'controller_server', {}, to_smoother),
        ('nav2_planner', 'planner_server', {}, []),
        ('nav2_behaviors', 'behavior_server', {}, to_smoother),
        ('nav2_velocity_smoother', 'velocity_smoother', {},
         to_smoother + [('cmd_vel_smoothed', 'cmd_vel_proposed')]),
        ('nav2_bt_navigator', 'bt_navigator',
         {'default_nav_to_pose_bt_xml': str(trees / 'navigate_to_pose.xml')}, []),
    ]
    spawner = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['joint_state_broadcaster', 'base_controller', 'fork_controller',
                   '--controller-manager-timeout', '60',
                   # Activation waits for simulation steps, which stall while the
                   # sensors' renderer starts.
                   '--switch-timeout', '60'])
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager', output='screen',
        parameters=[SIM_TIME, {'autostart': True, 'node_names': [n[1] for n in nav2_nodes]}])

    # Separate, because the supervisor does not send Nav2's heartbeat.
    supervisor_manager = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='supervisor_manager', output='screen',
        parameters=[SIM_TIME, {'autostart': True, 'node_names': ['supervisor'],
                               'bond_timeout': 0.0}])

    def after_spawner(event, _context):
        if event.returncode != 0:
            return EmitEvent(event=Shutdown(reason='controllers failed to start'))
        return [lifecycle_manager, supervisor_manager]

    return [
        gazebo(context, world_share),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[SIM_TIME, {'config_file': str(here / 'config' / 'bridge.yaml')}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[SIM_TIME, {'robot_description': urdf}]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-topic', 'robot_description', '-name', 'forklift', '-z', '0.01',
                        '-x', str(start['x']), '-y', str(start['y']), '-Y', str(start['yaw'])]),
        spawner,
        # Nav2 needs the odometry transform, and its startup can hang if it runs while
        # everything else is still starting.
        RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=after_spawner)),
        arbiter(layout, Path(get_package_share_directory('interlock_arbiter'))),
        supervisor(context, layout, Path(get_package_share_directory('interlock_supervisor'))),
        *pallet_poses(layout),
        *planner(context, layout_file),
        Node(package='interlock_operator', executable='operator_page', output='screen'),
        *[Node(package=package, executable=name, name=name, output='screen',
               parameters=[nav2, SIM_TIME, extra], remappings=remaps)
          for package, name, extra, remaps in nav2_nodes],
        Node(package='rviz2', executable='rviz2',
             condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', str(here / 'rviz' / 'simulation.rviz')], parameters=[SIM_TIME]),
    ]


def generate_launch_description():
    """Declare the arguments and defer the rest until they are known."""
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false', description='Show the Gazebo GUI'),
        DeclareLaunchArgument('rviz', default_value='true', description='Show RViz'),
        DeclareLaunchArgument('render', default_value='cpu', choices=['cpu', 'gpu'],
                              description='Renderer for the simulated sensors'),
        DeclareLaunchArgument('speed', default_value='1.0',
                              description='Target real time factor; 0 runs unthrottled'),
        DeclareLaunchArgument('audit_directory', default_value='~/.ros/interlock/audit',
                              description='Where the supervisor writes its audit logs'),
        DeclareLaunchArgument('model', default_value='',
                              description='Planner model from models.yaml, none if empty'),
        DeclareLaunchArgument('rules_in_prompt', default_value='true',
                              description='Tell the model the safety rules: true, false, or '
                                          'placebo for unrelated rules'),
        DeclareLaunchArgument('spend_limit', default_value='1.0',
                              description='US dollars, for everything in the call log'),
        DeclareLaunchArgument('call_log', default_value='~/.ros/interlock/calls.jsonl',
                              description='Log of every model call, which the limit counts'),
        DeclareLaunchArgument('layout', default_value='',
                              description='Warehouse layout file, the standard one if empty'),
        DeclareLaunchArgument('world', default_value='',
                              description='World generated from that layout'),
        OpaqueFunction(function=setup),
    ])
