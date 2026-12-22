"""One simulated robot, one state publisher, no ros2_control or CAN."""
from pathlib import Path
from copy import deepcopy
import sys
import tempfile
import yaml

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def dual_view(config, folder, dls=False, distance=False):
    """Keep the single-arm mock RViz config intact."""
    view = yaml.safe_load((config / 'openarm.rviz').read_text())
    displays = view['Visualization Manager']['Displays']
    for display in list(displays):
        if display['Name'] not in ('Palm XYZ', 'IK status'):
            continue
        if dls:
            displays.remove(display)
            continue
        left = deepcopy(display)
        if 'Interactive Markers Namespace' in left:
            left['Interactive Markers Namespace'] = '/openarm_demo/left/palm'
        else:
            left['Topic']['Value'] = '/openarm_demo/left/status'
        left['Name'] = 'Left ' + display['Name']
        display['Name'] = 'Right ' + display['Name']
        displays.append(left)
    if distance:
        for display in displays:
            if display['Class'].endswith('/RobotModel'):
                display['Alpha'] = .44
        displays.append({'Class': 'rviz_default_plugins/MarkerArray', 'Enabled': True,
                         'Name': 'Minimum distance', 'Value': True,
                         'Topic': {'Value': '/openarm_demo/distance/markers',
                                   'Reliability Policy': 'Reliable', 'Durability Policy': 'Volatile',
                                   'Depth': 1}})
        view['Visualization Manager']['Views']['Current'].update(
            {'Yaw': .24, 'Pitch': .23, 'Distance': 1.51,
             'Focal Point': {'X': .10, 'Y': .0, 'Z': .46}})
    path = folder / 'bimanual.rviz'
    path.write_text(yaml.safe_dump(view, sort_keys=False))
    return str(path)


def start(context):
    pkg = 'openarm_custom_ik'
    lib = Path(get_package_prefix(pkg)) / 'lib' / pkg
    sys.path.insert(0, str(lib))
    from model import isaac_model, exclusive_demo
    context.extend_globals({'openarm_lock': exclusive_demo()})
    config = Path(get_package_share_directory(pkg)) / 'config'
    tmp = tempfile.TemporaryDirectory(prefix='openarm-live-')
    # Retain the directory, including the USD and meshes, until the launch exits.
    context.extend_globals({'openarm_tmp': tmp})
    folder = Path(tmp.name)
    fixed = context.launch_configurations['fixed_orientation'] == 'true'
    lab = context.launch_configurations['model'] == 'lab'
    xml, _ = isaac_model(folder, fixed_orientation=fixed, lab=lab)
    mode = context.launch_configurations['mode']
    dls = mode != 'manual'
    if dls:
        import json
        from dls_math import ready
        if fixed:
            raise ValueError('DLS uses a bent-elbow initial pose')
        path = folder / 'arms.json'
        cfg = json.loads(path.read_text())
        for side, arm in cfg.items():
            arm['initial'] = ready(side, arm['limits']).tolist()
        path.write_text(json.dumps(cfg))
    ns = 'openarm_demo'
    sim = {'use_sim_time': True}
    headless = context.launch_configurations['headless'] == 'true'
    cmd = ['bash', str(lib / 'isaac_env.sh'), str(folder)]
    if dls:
        cmd.append('--dls')
    if mode == 'benchmark':
        if not headless:
            raise ValueError('Benchmark requires headless simulation')
        cmd.append('--benchmark')
    if headless:
        cmd.append('--headless')
    actions = [
        ExecuteProcess(cmd=cmd, name='isaac_sim', output='screen',
                       sigterm_timeout='12', on_exit=Shutdown(reason='Isaac stopped')),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace=ns, parameters=[sim, {'robot_description': ParameterValue(xml, value_type=str),
                                             'publish_frequency': 60.0}],
             on_exit=Shutdown(reason='State publisher stopped')),
    ]
    # Serialize checks and publication across both ROS nodes in one executor.
    if dls:
        args = [str(folder)] + (['--benchmark'] if mode == 'benchmark' else [])
        actions.append(Node(package=pkg, executable='dls_node.py', output='screen',
                            arguments=args, on_exit=Shutdown(reason='DLS stopped')))
    else:
        actions.append(Node(
            package=pkg, executable='ik_node.py', namespace=ns, output='screen',
            arguments=['--scene', str(folder)],
            parameters=[sim, {'isaac': True, 'fixed_orientation': fixed}],
            on_exit=Shutdown(reason='Dual IK stopped')))
    distance = context.launch_configurations['distance'] == 'true'
    if distance:
        if not lab or mode == 'benchmark':
            raise ValueError('Distance observer requires the lab simulation')
        actions.append(Node(package=pkg, executable='distance_node.py', namespace=ns,
                            output='screen', arguments=[str(folder)], parameters=[sim]))
    if not headless:
        actions.append(Node(package=pkg, executable='hold_panel.py', namespace=ns,
                            output='screen', on_exit=Shutdown(reason='Hold panel closed')))
        actions.append(Node(package='rviz2', executable='rviz2', name='openarm_ik_view',
                            arguments=['-d', dual_view(config, folder, dls, distance)], parameters=[sim],
                            on_exit=Shutdown(reason='RViz closed')))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('distance', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('model', default_value='stock', choices=['stock', 'lab']),
        DeclareLaunchArgument('mode', default_value='manual', choices=['manual', 'dls', 'benchmark']),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('fixed_orientation', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=start),
    ])
