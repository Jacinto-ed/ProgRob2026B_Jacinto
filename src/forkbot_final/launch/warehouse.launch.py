from pathlib import Path
from datetime import datetime
import os
import xacro
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction, ExecuteProcess, SetEnvironmentVariable, RegisterEventHandler, EmitEvent
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


# Integrar la simulacion y el transporte autonomo.
def generate_launch_description():
    share=Path(get_package_share_directory('forkbot_final'))
    description=xacro.process_file(str(share/'urdf/forkbot_warehouse.urdf.xacro')).toxml()
    sim={'use_sim_time':True}
    bridge=['/forkbot/lift_cmd@std_msgs/msg/Float64]gz.msgs.Double','/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/wheel_odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/forkbot_tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V']
    out=os.environ.get('FORKBOT_RESULTS_DIR',str(Path.home()/'forkbot_results'/datetime.now().strftime('almacen_%Y%m%d_%H%M%S')))
    mission=Node(package='forkbot_final',executable='warehouse',parameters=[sim],condition=IfCondition(LaunchConfiguration('auto')),output='screen')
    finish=[]
    if os.environ.get("FORKBOT_VALIDAR")=="1":
        finish=[RegisterEventHandler(OnProcessExit(target_action=mission,on_exit=[EmitEvent(event=Shutdown(reason="Fin de validacion fisica"))]))]
    return LaunchDescription([
        SetEnvironmentVariable('FORKBOT_RESULTS_DIR',out),
        DeclareLaunchArgument('auto',default_value='true'),
        DeclareLaunchArgument('rviz',default_value='true'),
        DeclareLaunchArgument('record',default_value='true'),
        DeclareLaunchArgument('graph',default_value='false'),
        DeclareLaunchArgument('bag_dir',default_value=str(Path(out)/'rosbag')),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(get_package_share_directory('ros_gz_sim'))/'launch/gz_sim.launch.py')),launch_arguments={'gz_args':f'-r {share}/worlds/warehouse.sdf'}.items()),
        Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[sim,{'robot_description':description}],output='screen'),
        Node(package='tf2_ros',executable='static_transform_publisher',arguments=['--x','0','--y','0','--z','7.5','--qx','0.70710678118','--qy','-0.70710678118','--qz','0','--qw','0','--frame-id','world','--child-frame-id','camera_optical_link'],parameters=[sim]),
        Node(package='ros_gz_bridge',executable='parameter_bridge',arguments=bridge,remappings=[('/forkbot_tf','/tf')],output='screen'),
        Node(package='ros_gz_bridge',executable='parameter_bridge',name='forkbot_contact_bridge',parameters=[{'config_file':str(share/'launch/warehouse_contacts.yaml')}],output='screen'),
        TimerAction(period=5.0,actions=[Node(package='ros_gz_sim',executable='create',arguments=['-world','forkbot_cell','-topic','/robot_description','-name','forkbot','-x','-3.45','-y','-0.85','-z','0.22'],output='screen')]),
        Node(package='forkbot_final',executable='vision',additional_env={'FORKBOT_MODE':'v2'},parameters=[sim],output='screen'),
        *finish, mission,
        Node(package='rviz2',executable='rviz2',arguments=['-d',str(share/'rviz/warehouse.rviz')],parameters=[sim],condition=IfCondition(LaunchConfiguration('rviz')),output='log'),
        Node(package='rqt_graph',executable='rqt_graph',condition=IfCondition(LaunchConfiguration('graph')),output='log'),
        ExecuteProcess(cmd=['ros2','bag','record','-o',LaunchConfiguration('bag_dir'),'--topics','/forkbot/lift_cmd','/clock','/tf','/tf_static','/odom','/wheel_odom','/cmd_vel','/joint_states','/camera/image_raw','/camera/camera_info','/forkbot/detections','/forkbot/state','/forkbot/path','/forkbot/markers','/forkbot/metrics','/contacts/obstacle','/contacts/obstacle_2','/contacts/red','/contacts/green','/contacts/blue','/contacts/blue/deck','/contacts/blue/runner_0','/contacts/blue/runner_1','/contacts/blue/runner_2','/contacts/red/deck','/contacts/red/runner_0','/contacts/red/runner_1','/contacts/red/runner_2','/contacts/green/deck','/contacts/green/runner_0','/contacts/green/runner_1','/contacts/green/runner_2'],condition=IfCondition(LaunchConfiguration('record')),output='screen')])
