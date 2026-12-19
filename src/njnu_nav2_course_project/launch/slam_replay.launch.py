import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    slam_dir=get_package_share_directory('slam_toolbox')
    bag=LaunchConfiguration('bag'); params=LaunchConfiguration('slam_params_file'); rate=LaunchConfiguration('rate')
    slam=IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(slam_dir,'launch','online_async_launch.py')),launch_arguments={'slam_params_file':params,'use_sim_time':'true','autostart':'true'}.items())
    play=TimerAction(period=2.0,actions=[ExecuteProcess(cmd=['ros2','bag','play',bag,'--clock','--rate',rate],output='screen')])
    return LaunchDescription([DeclareLaunchArgument('bag'),DeclareLaunchArgument('slam_params_file'),DeclareLaunchArgument('rate',default_value='1.0'),slam,play])
