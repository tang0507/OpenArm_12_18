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


def dual_view(config, folder):
    """Keep the single-arm mock RViz config intact."""
    view = yaml.safe_load((config / 'openarm.rviz').read_text())
    displays = view['Visualization Manager']['Displays']
    for display in list(displays):
        if display['Name'] not in ('Palm XYZ', 'IK status'):
            continue
        left = deepcopy(display)
        if 'Interactive Markers Namespace' in left:
            left['Interactive Markers Namespace'] = '/openarm_demo/left/palm'
        else:
            left['Topic']['Value'] = '/openarm_demo/left/status'
        left['Name'] = 'Left ' + display['Name']
        display['Name'] = 'Right ' + display['Name']
        displays.append(left)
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
    xml, _ = isaac_model(folder, fixed_orientation=fixed)
    ns = 'openarm_demo'
    sim = {'use_sim_time': True}
    headless = context.launch_configurations['headless'] == 'true'
    cmd = ['bash', str(lib / 'isaac_env.sh'), str(folder)]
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
    actions.append(Node(
        package=pkg, executable='ik_node.py', namespace=ns, output='screen',
        arguments=['--scene', str(folder)],
        parameters=[sim, {'isaac': True, 'fixed_orientation': fixed}],
        on_exit=Shutdown(reason='Dual IK stopped')))
    if not headless:
        actions.append(Node(package='rviz2', executable='rviz2', name='openarm_ik_view',
                            arguments=['-d', dual_view(config, folder)], parameters=[sim],
                            on_exit=Shutdown(reason='RViz closed')))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('fixed_orientation', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=start),
    ])
