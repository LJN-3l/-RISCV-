"""PGM 已知地图定位：激光/IMU 只提供局部里程计，AMCL 对齐旧地图。无电机。"""
import json,os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction,IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def build(context):
    here=Path(__file__).resolve().parent
    folder=Path(LaunchConfiguration('map_dir').perform(context))
    start=json.loads((folder/'start_pose.json').read_text())
    actions=[]
    for package,filename in [('lslidar_driver','lsn10_launch.py'),('imu_get','imu_get.launch.py')]:
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(package),'launch',filename))))
    for child,x in [('laser_link',.07),('IMU_link',.1653)]:
        actions.append(Node(package='tf2_ros',executable='static_transform_publisher',
            arguments=[str(x),'0','0','0','0','0','base_footprint',child]))
    actions.append(Node(package='cartographer_ros',executable='cartographer_node',name='cartographer_node',
        arguments=['-configuration_directory',str(here),'-configuration_basename','odometry_2d.lua'],
        remappings=[('imu','/IMU_data')],output='log'))
    actions.append(Node(package='nav2_map_server',executable='map_server',name='map_server',
        parameters=[{'yaml_filename':str(folder/'map.yaml'),'use_sim_time':False}],output='log'))
    actions.append(Node(package='nav2_amcl',executable='amcl',name='amcl',parameters=[{
        'use_sim_time':False,'base_frame_id':'base_footprint','odom_frame_id':'odom','global_frame_id':'map',
        'scan_topic':'scan','robot_model_type':'nav2_amcl::DifferentialMotionModel',
        'min_particles':100,'max_particles':300,'max_beams':60,
        'update_min_d':.03,'update_min_a':.03,'resample_interval':1,
        'alpha1':.1,'alpha2':.1,'alpha3':.1,'alpha4':.1,'alpha5':.1,
        'laser_model_type':'likelihood_field','laser_max_range':10.,'laser_min_range':.15,
        'laser_likelihood_max_dist':1.,'sigma_hit':.12,'z_hit':.9,'z_rand':.1,
        'transform_tolerance':.25,'set_initial_pose':True,
        'initial_pose.x':float(start['x']),'initial_pose.y':float(start['y']),
        'initial_pose.z':0.,'initial_pose.yaw':float(start['yaw_rad'])}],output='log'))
    actions.append(Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='known_map_lifecycle',
        parameters=[{'autostart':True,'node_names':['map_server','amcl']}],output='log'))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('map_dir'),OpaqueFunction(function=build)])
