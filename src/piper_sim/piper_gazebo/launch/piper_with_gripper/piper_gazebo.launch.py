import os
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    RegisterEventHandler,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from launch.event_handlers import OnProcessExit

import xacro

import re




def remove_comments(text):
    pattern = r'<!--(.*?)-->'
    return re.sub(pattern, '', text, flags=re.DOTALL)

def generate_launch_description():
    robot_name_in_model = 'piper'
    package_name = 'piper_description'
    urdf_name = "piper_description_gazebo.xacro"
    robot_x = LaunchConfiguration("robot_x")
    robot_y = LaunchConfiguration("robot_y")
    robot_z = LaunchConfiguration("robot_z")
    robot_yaw = LaunchConfiguration("robot_yaw")
    use_gui = LaunchConfiguration("use_gui")
    world = LaunchConfiguration("world")

    pkg_share = FindPackageShare(package=package_name).find(package_name) 
    urdf_model_path = os.path.join(pkg_share, f'urdf/{urdf_name}')

    # Start Gazebo Classic with or without the graphical client.  The
    # headless path is used by repeatable perception/planning experiments.
    start_gazebo_cmd = ExecuteProcess(
        cmd=['gazebo', world, '--verbose', '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so'],
        output='screen',
        condition=IfCondition(use_gui),
    )
    start_gazebo_headless_cmd = ExecuteProcess(
        cmd=['gzserver', world, '--verbose', '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so'],
        output='screen',
        condition=UnlessCondition(use_gui),
    )
    
    gripper_effort_spawner = Node(
    package="controller_manager",
    executable="spawner",
    arguments=[
        "gripper_effort_controller",
        "--inactive",
        "--controller-manager",
        "/controller_manager",
        "--controller-manager-timeout",
        "30",
    ],
    output="screen",
)

    # 因为 urdf文件中有一句 $(find mybot) 需要用xacro进行编译一下才行
    xacro_file = urdf_model_path
    doc = xacro.parse(open(xacro_file))
    xacro.process_doc(doc)
    params = {'robot_description': remove_comments(doc.toxml())}

    # 启动了robot_state_publisher节点后，该节点会发布 robot_description 话题，话题内容是模型文件urdf的内容？
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'use_sim_time': True}, params, {"publish_frequency":15.0}],
        output='screen'
    )
    
    

    # Launch the robot, 通过robot_description话题进行模型内容获取从而在gazebo中生成模型
    spawn_entity_cmd = Node(
        package='gazebo_ros', 
        executable='spawn_entity.py',
        arguments=[
            '-entity', robot_name_in_model,
            '-topic', 'robot_description',
            '-x', robot_x,
            '-y', robot_y,
            '-z', robot_z,
            '-Y', robot_yaw,
        ],
        output='screen')

    # 关节状态发布器
    load_joint_state_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '30',
        ],
        output='screen'
    )

    load_joint_trajectory_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'arm_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '30',
        ],
        output='screen'
        )

    load_gripper_trajectory_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'gripper_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '30',
        ],
        output='screen'
        )

    load_gripper8_trajectory_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'gripper8_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '30',
        ],
        output='screen'
        )

    

    close_evt1 =  RegisterEventHandler( 
            event_handler=OnProcessExit(
                target_action=spawn_entity_cmd,
                on_exit=[load_joint_state_controller],
            )
    )

    close_evt2 = RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=load_joint_state_controller,
                on_exit=[load_joint_trajectory_controller, 
                         load_gripper_trajectory_controller,
                         load_gripper8_trajectory_controller],
            )
    )

    node_gripper_mirror_controller = Node(
        package='piper_gazebo',
        executable='joint8_ctrl.py',
        output='screen'
    )

    ld = LaunchDescription()

    ld.add_action(DeclareLaunchArgument("robot_x", default_value="0.0"))
    ld.add_action(DeclareLaunchArgument("robot_y", default_value="0.0"))
    ld.add_action(DeclareLaunchArgument("robot_z", default_value="0.0"))
    ld.add_action(DeclareLaunchArgument("robot_yaw", default_value="0.0"))
    ld.add_action(DeclareLaunchArgument("use_gui", default_value="true"))
    ld.add_action(DeclareLaunchArgument(
        "world",
        default_value="/opt/ros/humble/share/gazebo_ros/worlds/empty.world",
    ))
    ld.add_action(close_evt1)
    ld.add_action(close_evt2)
    ld.add_action(node_gripper_mirror_controller)
    ld.add_action(start_gazebo_cmd)
    ld.add_action(start_gazebo_headless_cmd)
    ld.add_action(node_robot_state_publisher)
    ld.add_action(spawn_entity_cmd)
    ld.add_action(gripper_effort_spawner)

    return ld
