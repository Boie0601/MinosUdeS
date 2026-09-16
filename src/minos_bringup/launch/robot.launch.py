import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def inc(pkg, file, args=None, condition=None):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(pkg),'launch',file)), launch_arguments=(args or {}).items(), condition=condition)

def generate_launch_description():
    nav=LaunchConfiguration('navigation'); teleop=LaunchConfiguration('teleop'); rtab=LaunchConfiguration('rtabmap')
    return LaunchDescription([
      DeclareLaunchArgument('navigation',default_value='false',description='Start Nav2 only after sensor/TF validation'),
      DeclareLaunchArgument('teleop',default_value='true'),
      DeclareLaunchArgument('rtabmap',default_value='false'),
      inc('minos_description','description.launch.py',{'use_sim_time':'false'}),
      inc('minos_localization','localization.launch.py',{'use_sim_time':'false'}),
      inc('minos_teleop','teleop.launch.py',{'use_sim_time':'false'},IfCondition(teleop)),
      inc('minos_rtabmap','rtabmap.launch.py',{'use_sim_time':'false'},IfCondition(rtab)),
      inc('minos_navigation','navigation.launch.py',{'use_sim_time':'false'},IfCondition(nav)),
    ])
