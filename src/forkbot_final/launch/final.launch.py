from pathlib import Path
import xacro
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


# Integrar Gazebo, TF, vision y navegacion.
def generate_launch_description():
    share=Path(get_package_share_directory('forkbot_final'))
    description=xacro.process_file(str(share/'urdf/forkbot.urdf.xacro')).toxml()
    sim={'use_sim_time':True}
    bridge=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/wheel_odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/forkbot_tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V']
    return LaunchDescription([
        DeclareLaunchArgument('auto',default_value='true'),
        DeclareLaunchArgument('rviz',default_value='true'),
        DeclareLaunchArgument('record',default_value='false'),
        DeclareLaunchArgument('graph',default_value='false'),
        DeclareLaunchArgument('bag_dir',default_value='forkbot_bag'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(get_package_share_directory('ros_gz_sim'))/'launch/gz_sim.launch.py')),launch_arguments={'gz_args':f'-r {share}/worlds/cell.sdf'}.items()),
        Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[sim,{'robot_description':description}],output='screen'),
        Node(package='tf2_ros',executable='static_transform_publisher',arguments=['--x','0','--y','0','--z','7.5','--qx','0.70710678118','--qy','-0.70710678118','--qz','0','--qw','0','--frame-id','world','--child-frame-id','camera_optical_link'],parameters=[sim]),
        Node(package='ros_gz_bridge',executable='parameter_bridge',arguments=bridge,remappings=[('/forkbot_tf','/tf')],output='screen'),
        Node(package='ros_gz_bridge',executable='parameter_bridge',name='forkbot_contact_bridge',parameters=[{'config_file':str(share/'launch/contacts.yaml')}],output='screen'),
        TimerAction(period=5.0,actions=[Node(package='ros_gz_sim',executable='create',arguments=['-world','forkbot_cell','-topic','/robot_description','-name','forkbot','-z','0.22'],output='screen')]),
        Node(package='forkbot_final',executable='vision',parameters=[sim],output='screen'),
        Node(package='forkbot_final',executable='task',parameters=[sim],condition=IfCondition(LaunchConfiguration('auto')),output='screen'),
        Node(package='rviz2',executable='rviz2',arguments=['-d',str(share/'rviz/final.rviz')],parameters=[sim],condition=IfCondition(LaunchConfiguration('rviz')),output='log'),
        Node(package='rqt_graph',executable='rqt_graph',condition=IfCondition(LaunchConfiguration('graph')),output='log'),
        ExecuteProcess(cmd=['ros2','bag','record','-o',LaunchConfiguration('bag_dir'),'--topics','/clock','/tf','/tf_static','/odom','/wheel_odom','/cmd_vel','/joint_states','/camera/image_raw','/camera/camera_info','/forkbot/detections','/forkbot/state','/forkbot/path','/forkbot/markers','/forkbot/metrics','/contacts/obstacle','/contacts/red','/contacts/green','/contacts/blue'],condition=IfCondition(LaunchConfiguration('record')),output='screen')])
