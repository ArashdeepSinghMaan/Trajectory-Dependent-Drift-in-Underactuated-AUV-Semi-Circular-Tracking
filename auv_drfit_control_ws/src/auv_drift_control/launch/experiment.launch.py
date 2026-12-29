from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    defaults={'mode':'calibration','radius':'10.0','speed':'0.5','direction':'1','output':'~/auv_drift_runs/calibration.csv','calibration_file':'','twist_frame':'body'}
    args=[DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]
    types={'radius':float,'speed':float,'direction':int}
    params={k:ParameterValue(LaunchConfiguration(k),value_type=types.get(k,str)) for k in defaults}
    config=PathJoinSubstitution([FindPackageShare('auv_drift_control'),'config','controller.yaml'])
    return LaunchDescription(args+[Node(package='auv_drift_control',executable='experiment',output='screen',parameters=[config,params])])
