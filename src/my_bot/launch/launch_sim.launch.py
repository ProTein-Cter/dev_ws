import os # goi
from ament_index_python.packages import get_package_share_directory #thu vien


from launch import LaunchDescription  #thu vien
from launch.actions import IncludeLaunchDescription # thu vien
from launch.launch_description_sources import PythonLaunchDescriptionSource # thu vien

from launch_ros.actions import Node # thu vien


#ham`
def generate_launch_description():


    package_name='my_bot' 

    rsp = IncludeLaunchDescription(
                PythonLaunchDescriptionSource([os.path.join(
                    get_package_share_directory(package_name),'launch','rsp.launch.py'
                )]), launch_arguments={'use_sim_time': 'true','use_ros2_control': 'true'}.items()
    )

    twist_mux_parmas =os.path.join(get_package_share_directory(package_name),'config','twist_mux.yaml')
    twist_mux =Node(
            package="twist_mux",
            executable="twist_mux",
            parameters=[twist_mux_parmas,{'use_sim_time':True}],
            remappings=[('/cmd_vel_out','/diff_cont/cmd_vel_unstamped')],



    )
    gazebo_params_file = os.path.join( get_package_share_directory(package_name), 'config', 'gazebo_params.yaml' )



    # Include the Gazebo launch file, provided by the gazebo_ros package
    gazebo = IncludeLaunchDescription(
                PythonLaunchDescriptionSource([os.path.join(
                    get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')]),
             )

    # Run the spawner node from the gazebo_ros package. The entity name doesn't really matter if you only have a single robot.
    spawn_entity = Node(package='gazebo_ros', executable='spawn_entity.py',
                        arguments=['-topic', 'robot_description',
                                   '-entity', 'my_bot'],
                        output='screen')
 
    diff_drive_spawner = Node(
        package="controller_manager",
        executable="spawner.py", 
        arguments=["diff_cont"],
    )

   
    joint_broad_spawner = Node(
        package="controller_manager",
        executable="spawner.py", 
        arguments=["joint_broad"],
    )



    # Launch them all!
    return LaunchDescription([
        rsp,
        gazebo,
        twist_mux,
        spawn_entity,
    ])