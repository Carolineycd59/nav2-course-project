import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup=get_package_share_directory('nav2_bringup')
    map_file=LaunchConfiguration('map'); params=LaunchConfiguration('params_file'); mask=LaunchConfiguration('keepout_mask')
    use_rviz=LaunchConfiguration('use_rviz'); use_composition=LaunchConfiguration('use_composition')
    # Jazzy's tb3_loopback launch provides robot_state_publisher, map server, loopback simulator and Nav2.
    nav=IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup,'launch','tb3_loopback_simulation.launch.py')),
        launch_arguments={'map':map_file,'params_file':params,'use_rviz':use_rviz,'use_composition':use_composition}.items())
    mask_server=Node(package='nav2_map_server',executable='map_server',name='keepout_filter_mask_server',output='screen',
        parameters=[{'yaml_filename':mask,'topic_name':'/keepout_filter_mask','frame_id':'map','use_sim_time':True}])
    info=Node(package='nav2_map_server',executable='costmap_filter_info_server',name='keepout_costmap_filter_info_server',output='screen',
        parameters=[{'type':0,'filter_info_topic':'/keepout_costmap_filter_info','mask_topic':'/keepout_filter_mask','base':0.0,'multiplier':1.0,'use_sim_time':True}])
    lifecycle=Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='lifecycle_manager_keepout',output='screen',
        parameters=[{'use_sim_time':True,'autostart':True,'node_names':['keepout_filter_mask_server','keepout_costmap_filter_info_server']}])
    return LaunchDescription([
        DeclareLaunchArgument('map'),DeclareLaunchArgument('params_file'),DeclareLaunchArgument('keepout_mask'),
        DeclareLaunchArgument('use_rviz',default_value='True'),DeclareLaunchArgument('use_composition',default_value='True'),
        mask_server,info,lifecycle,nav])
