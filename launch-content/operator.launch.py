import os
import yaml

from launch import LaunchDescription
from launch_ros.actions import Node

from launch.actions import IncludeLaunchDescription

from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch.actions import GroupAction, SetEnvironmentVariable
from launch_ros.actions import PushRosNamespace

from launch.substitutions import PathJoinSubstitution, PythonExpression
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    robot_namespace = LaunchConfiguration('robot_namespace')


    bento_teleop = Node(
        package='bento_teleop',
        executable='teleop_node',
        name='teleop_node',
        parameters=[ # schaeufele has 2 flipper motorcontrollers, most other robots only have wheels, so 0 as default
                     {'rpm_override_count': PythonExpression(["2 if ('", robot_namespace, "' == 'schaeufele') else 0"  ]) },
                     {PathJoinSubstitution([ os.getcwd(), 'parameters', 'bento_teleop.yaml' ])} ],
        output='screen',
        emulate_tty=True,
        namespace=robot_namespace,
        remappings=[('cmd_vel', 'opr/cmd_vel/teleop_raw')],
    )

    joystick = Node(
        package='joy_linux',
        executable='joy_linux_node',
        emulate_tty=True,
    )


    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz',
        arguments=['-d', PathJoinSubstitution([ os.getcwd(), 'bento_teleop_view.rviz' ])],
        emulate_tty=True,
#        remappings=[('/tf', [LaunchConfiguration("robot_namespace"), '/tf']),
 #                   ('/tf_static',[LaunchConfiguration("robot_namespace"), '/tf_static'])],
#        remappings=[('/tf', '/bento_box/tf'),('/tf_static', '/bento_box/tf_static')],
    )


    image_republish = Node(
        package='image_transport',
        executable='republish',
        name='image_republisher',
        remappings=[
            ('in/compressed', PathJoinSubstitution([ '/', robot_namespace, "cam2/camera_node_2/image_raw/compressed"]) ),
            ('out', "image_repub")
        ],
        parameters=[
            {'in_transport': 'compressed'},
            {'out_transport': 'raw'},
        ],
        emulate_tty=True,
    )

    zbar = Node(
        package='zbar_ros',
        executable='barcode_reader',
        name='barcode',
        parameters=[{'image_transport': 'compressed'}],
	remappings=[('image', 'image_repub'), ('barcode', 'cam1/barcode')],
    )

    image_republish_arm = Node(
        package='image_transport',
        executable='republish',
        name='image_republisher',
        remappings=[
            ('in/compressed', PathJoinSubstitution([ '/', robot_namespace, "cam3/camera_node_3/image_raw/compressed"]) ),
            ('out', "image_repub_arm")
        ],
        parameters=[
            {'in_transport': 'compressed'},
            {'out_transport': 'raw'},
        ],
        emulate_tty=True,
    )

    image_rotate_arm = Node(
        package='image_rotate',
        executable='image_flip_node',
        name='image_rotate',
        remappings=[
            ('image', "image_repub_arm" ),
            ('out', "rodaydo_podayto" )
        ],
        parameters=[
            {'image_transport': 'raw'},
#            {'out_transport': 'raw'},
        ],
        emulate_tty=True,
    )


    zbar_arm = Node(
        package='zbar_ros',
        executable='barcode_reader',
        name='barcode',
        parameters=[{'image_transport': 'compressed'}],
	remappings=[('image', 'image_repub_arm'), ('barcode', 'cam2/barcode')],
    )

    tunnelvision = Node(
        package='TunnelVision',
        executable='dual_process_QR',
        name='qr_antiduplicate',
        output='both',
        emulate_tty=True,
    )

    rqt = Node(
        package='rqt_gui',
        executable='rqt_gui',
        name='rqt',
        arguments=['--perspective-file', PathJoinSubstitution([ os.getcwd(), 'rviz.perspective'])],
        output='log',
        emulate_tty=True,
    )

    twist_zero_unautorepeat_joy = Node(
        package='twist_zero_unautorepeater',
        executable='twist_zero_unautorepeater_node',
        remappings=[('twist_zero_unautorepeater/in', 'cmd_vel/teleop_raw'),
                    ('twist_zero_unautorepeater/out', 'cmd_vel/teleop')],
        emulate_tty=True,
    )

    twist_mux = IncludeLaunchDescription(
        PathJoinSubstitution([os.getcwd(), 'twist_mux.launch.py']),
        launch_arguments={
            'config_locks': PathJoinSubstitution([ os.getcwd(), 'parameters/twist_mux_locks.yaml' ]),
            'config_topics': PathJoinSubstitution([ os.getcwd(), 'parameters/twist_mux_topics.yaml' ]),
#            'config_joy': PathJoinSubstitution([ os.getcwd(), 'parameters/joystick.yaml' ]),
            'cmd_vel_out': PathJoinSubstitution([ '/', robot_namespace, "cmd_vel"]),
        }.items()
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_namespace',
            default_value='',
            description='set namespace for robot nodes'
        ),
        GroupAction(
        actions=[
            PushRosNamespace( [LaunchConfiguration("robot_namespace"), '/opr'] ),
            joystick,
#            image_republish,
#            zbar,
            image_republish_arm,
#            image_rotate_arm,
            zbar_arm,
            tunnelvision,
            rviz,
            rqt,
            twist_zero_unautorepeat_joy,
            twist_mux,
        ]),
        bento_teleop,
    ])
