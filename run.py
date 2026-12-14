"""Launch Gazebo, the ROS bridge, station and three separate ROS 2 agents."""
import argparse
import os
import secrets
from pathlib import Path
import subprocess
import sys

import yaml
from launch import LaunchDescription, LaunchService
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch.actions import ExecuteProcess, Shutdown, EmitEvent, RegisterEventHandler, TimerAction
from launch.events import matches_action
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition

from fleet import ROBOTS
from world import CACHE, build


def mapper(name, on_exit):
    base = Path(get_package_share_directory('slam_toolbox')) / 'config/mapper_params_online_async.yaml'
    params = yaml.safe_load(base.read_text())['slam_toolbox']['ros__parameters']
    params.update(odom_frame=name+'/odom', map_frame=name+'/map', base_frame=name+'/base',
                  scan_topic='/'+name+'/scan', use_sim_time=True, use_map_saver=False,
                  enable_interactive_mode=False, map_update_interval=1.0, resolution=.075,
                  min_laser_range=.08, max_laser_range=34.0, minimum_time_interval=.15,
                  minimum_travel_distance=.28, minimum_travel_heading=.20,
                  transform_publish_period=.05, transform_timeout=.35)
    node = LifecycleNode(package='slam_toolbox', executable='async_slam_toolbox_node',
                         namespace=name, name='slam_toolbox', parameters=[params],
                         remappings=[('/map', '/'+name+'/map'),
                                     ('/map_metadata', '/'+name+'/map_metadata')],
                         output='screen', on_exit=on_exit)

    def change(transition):
        return EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(node),
                                           transition_id=transition))
    activate = OnStateTransition(target_lifecycle_node=node, start_state='configuring',
                                 goal_state='inactive', entities=[change(Transition.TRANSITION_ACTIVATE)])
    return ([node, RegisterEventHandler(activate), change(Transition.TRANSITION_CONFIGURE)],
            change(Transition.TRANSITION_DEACTIVATE))


def graphics():
    # Only opt this process tree into D3D12 when the WSLg GL probe succeeds.
    if Path('/dev/dxg').exists() and 'GALLIUM_DRIVER' not in os.environ:
        env = dict(os.environ, GALLIUM_DRIVER='d3d12', LIBGL_ALWAYS_SOFTWARE='0')
        env.setdefault('MESA_D3D12_DEFAULT_ADAPTER_NAME', 'NVIDIA')
        try:
            info = subprocess.run(['glxinfo', '-B'], capture_output=True, text=True, env=env, timeout=6)
            if 'Accelerated: yes' in info.stdout and 'D3D12' in info.stdout:
                os.environ.update(env)
                print(next(s for s in info.stdout.splitlines() if 'renderer string' in s), flush=True)
        except (OSError, subprocess.TimeoutExpired):
            pass


def main():
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument('--headless', action='store_true')
    args.add_argument('--camera', action='store_true', help='publish overview and close-up Gazebo cameras')
    args.add_argument('--rviz', action='store_true', help='show live maps and routes in RViz2')
    args.add_argument('--rate', type=float, default=1.0)
    args.add_argument('--seed', type=int, help='replay a cart layout and motion pattern')
    opt = args.parse_args()
    seed = opt.seed if opt.seed is not None else secrets.randbits(32)
    print(f'Cart layout seed {seed}  (replay with --seed {seed})', flush=True)
    os.chdir(Path(__file__).resolve().parent)
    os.environ.setdefault('GZ_PARTITION', 'depot_' + str(os.getpid()))
    os.environ.setdefault('ROS_DOMAIN_ID', '42')
    os.environ['GZ_SIM_RESOURCE_PATH'] = str(CACHE) + ':' + os.getenv('GZ_SIM_RESOURCE_PATH', '')
    # WSL's D3D12 driver can crash on teardown of the server-only renderer.
    # Leave the native Mesa selection in place for headless runs.
    if not opt.headless:
        graphics()
    world = build(opt.rate, opt.camera, seed)
    gz = ['gz', 'sim', '-r']
    if opt.headless:
        gz += ['-s']
        if not os.getenv('DISPLAY'):
            gz += ['--headless-rendering']
    else:
        gz += ['--gui-config', str(Path('depot.config').resolve())]
    bridge = [get_package_prefix('ros_gz_bridge')+'/lib/ros_gz_bridge/parameter_bridge',
              '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
              '/world/depot/set_pose@ros_gz_interfaces/srv/SetEntityPose']
    for i in ROBOTS:
        prefix = f'/amr{i+1}/'
        bridge.extend(prefix + topic for topic in (
            'cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            'wheel@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            'fix@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            'imu@sensor_msgs/msg/Imu[gz.msgs.IMU'))
        bridge.append(prefix + 'scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan')
    ros = ['--ros-args', '-p', 'use_sim_time:=true']
    commands = [gz + [str(world)], bridge, [sys.executable, 'station.py', str(seed)] + ros]
    actions, deactivate = [], []
    closing = False

    def stop_once(event, context):
        nonlocal closing
        if closing or context.is_shutdown:
            return []
        closing = True
        # Stop map updating before shutting down the lifecycle context.
        return deactivate + [TimerAction(period=1.5, actions=[Shutdown(reason='Depot stopped')])]

    for i in ROBOTS:
        start, stop = mapper(f'amr{i+1}', stop_once)
        actions.extend(start)
        deactivate.append(stop)
        commands.append([sys.executable, 'agent.py', str(i)] + ros)
    if opt.rviz:
        actions.append(ExecuteProcess(cmd=['rviz2', '-d', str(Path('depot.rviz').resolve())] + ros,
                                      output='screen'))
    launch = LaunchService(argv=[])
    launch.include_launch_description(LaunchDescription(actions + [
        ExecuteProcess(cmd=c, output='screen', on_exit=stop_once, sigterm_timeout='15')
        for c in commands]))
    return launch.run()


if __name__ == '__main__':
    sys.exit(main())
