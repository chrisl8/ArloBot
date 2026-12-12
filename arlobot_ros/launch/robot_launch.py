import os
from launch import LaunchDescription
from launch.actions import EmitEvent, IncludeLaunchDescription, RegisterEventHandler
from launch.events import matches_action
from launch.launch_description_sources import PythonLaunchDescriptionSource, AnyLaunchDescriptionSource
from launch.substitutions import TextSubstitution, EnvironmentVariable
from launch_ros.actions import LifecycleNode, Node, SetRemap, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from ament_index_python.packages import get_package_share_directory
from lifecycle_msgs.msg import Transition


# This launch file, and its child propeller_node_launch.py require many environment variables to be set.
# The script ros_start.sh does this for you.

# To test alone without running a shell script you must set these environment variables like so:
# source ~/ros2_ws/install/setup.bash
# RPLIDAR_USB_PORT=$(find_RPLIDAR.sh)
# RPLIDAR_BAUDRATE=256000
# ACTIVITY_BOARD_PORT=$("find_ActivityBoard.sh")
# maxPingRangeAccepted=$(jq '.maxPingRangeAccepted' "${HOME}/.arlobot/personalDataForBehavior.json")
# trackWidth=$(jq '.driveGeometry.trackWidth' "${HOME}/.arlobot/personalDataForBehavior.json")
# distancePerCount=$(jq '.driveGeometry.distancePerCount' "${HOME}/.arlobot/personalDataForBehavior.json")
# wheelSymmetryError=$(jq '.driveGeometry.wheelSymmetryError' "${HOME}/.arlobot/personalDataForBehavior.json")
# ignoreProximity=$(jq '.ignoreProximity' "${HOME}/.arlobot/personalDataForBehavior.json")
# ignoreCliffSensors=$(jq '.ignoreCliffSensors' "${HOME}/.arlobot/personalDataForBehavior.json")
# ignoreIRSensors=$(jq '.ignoreIRSensors' "${HOME}/.arlobot/personalDataForBehavior.json")
# ignoreFloorSensors=$(jq '.ignoreFloorSensors' "${HOME}/.arlobot/personalDataForBehavior.json")
# pluggedIn=$(jq '.pluggedIn' "${HOME}/.arlobot/personalDataForBehavior.json")
# activityBoardbaudRate=$(jq '.activityBoardbaudRate' "${HOME}/.arlobot/personalDataForBehavior.json")
# lastX=0.0
# lastY=0.0
# lastHeading=0.0
# ros2 launch arlobot_ros robot_launch.py

# TODO: Update these old notes for ROS2
# <!-- If you want to also view this in RViz, you must have a transform. -->
# <!-- rosrun tf static_transform_publisher 0.0 0.0 0.0 0.0 0.0 0.0 map rplidar 1000 -->
# <!-- Then you can start up rviz and see the scan data -->

# <!-- If you want to play with the offset/rotation/etc. modify the parameters to match your URDF file like so:-->
# <!-- rosrun tf static_transform_publisher 0.125 0.0 0.269107 3.1 0.0 0.0 map rplidar 1000 -->
# <!-- Note that the 3.1 (approximately PI) lines it up "backwards" with the cord toward the back of the robot)-->

def generate_launch_description():
    # For robot_state_publisher
    urdf = os.path.join(get_package_share_directory('arlobot_ros'), 'arlobot.urdf')
    with open(urdf, 'r') as infp:
        robot_description = infp.read()

    # Nav2: only the servers we use, composed into one process.
    # Each Nav2 server as its own process (navigation_launch.py's default) cost
    # 20-25% of a Pi 4 core apiece even while idle, mostly per-process DDS and
    # executor overhead. Left out: smoother_server (the default behavior trees
    # don't use it), route_server, waypoint_follower and docking_server.
    nav2_params = os.path.join(get_package_share_directory('arlobot_ros'), 'param', 'nav2_params.yaml')
    nav2_servers = [
        # (package, plugin, node name, extra remappings)
        ('nav2_controller', 'nav2_controller::ControllerServer', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
        ('nav2_planner', 'nav2_planner::PlannerServer', 'planner_server', []),
        ('nav2_behaviors', 'behavior_server::BehaviorServer', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
        ('nav2_bt_navigator', 'nav2_bt_navigator::BtNavigator', 'bt_navigator', []),
        # cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed -> collision_monitor -> nav_vel -> twist_mux
        ('nav2_velocity_smoother', 'nav2_velocity_smoother::VelocitySmoother', 'velocity_smoother', [('cmd_vel', 'cmd_vel_nav')]),
        ('nav2_collision_monitor', 'nav2_collision_monitor::CollisionMonitor', 'collision_monitor', []),
    ]
    nav2_nodes = [
        ComposableNode(package=package, plugin=plugin, name=name, parameters=[nav2_params], remappings=remappings)
        for package, plugin, name, remappings in nav2_servers
    ]
    nav2_nodes.append(ComposableNode(
        package='nav2_lifecycle_manager',
        plugin='nav2_lifecycle_manager::LifecycleManager',
        name='lifecycle_manager_navigation',
        parameters=[{'autostart': True, 'node_names': [name for _, _, name, _ in nav2_servers]}],
    ))

    # For teleop_twist_joy
    joy_node_config_filepath = [
        TextSubstitution(text=os.path.join(
            get_package_share_directory('teleop_twist_joy'), 'config', '')),
        'xbox', TextSubstitution(text='.config.yaml')
    ]

    # This slam_toolbox program starts by making a map, and can be switched to only using one with
    # the service /slam_toolbox/set_localization_mode. async_slam_toolbox_node can't do that.
    # slam_toolbox has no launch file for it, so this does what its online_async_launch.py does.
    slam_toolbox = LifecycleNode(
        package='slam_toolbox',
        executable='map_and_localization_slam_toolbox_node',
        name='slam_toolbox',
        namespace='',
        output='screen',
        parameters=[
            os.path.join(get_package_share_directory('arlobot_ros'), 'param', 'mapper_params_online_async.yaml'),
            {'use_lifecycle_manager': False, 'use_sim_time': False},
        ],
    )

    return LaunchDescription([
        # Websocket bridge for web interface with Robot.
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(
                os.path.join(get_package_share_directory(
                    'rosbridge_server'), 'launch/rosbridge_websocket_launch.xml')
            )
        ),
        # Robot model publisher for RVIZ, etc.
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[
                {
                    'publish_frequency': 5.0
                },
                {
                    'robot_description': robot_description,
                }
            ],
        ),
        # Propeller Activity Board interface code
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory(
                    'arlobot_ros'), 'launch/propeller_node_launch.py')
            )
        ),
        # TODO: Put this back.
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource(
        #         os.path.join(get_package_share_directory(
        #             'arlobot_ros'), 'launch/arlobot_goto.launch.py')
        #     )
        # )
        # Joystick input
        Node(
            package='joy', executable='joy_node', name='joy_node',
            parameters=[{
                'device_id': 0,
                'deadzone': 0.3,
                'autorepeat_rate': 20.0,
                'joy_config': 'xbox',
            }]),
        Node(
            package='teleop_twist_joy', executable='teleop_node',
            name='teleop_twist_joy_node',
            parameters=[joy_node_config_filepath, {'publish_stamped_twist': False, 'enable_button': 4}],
            remappings={('/cmd_vel', '/joy_vel')},
        ),
        SetRemap(src='/cmd_vel_out', dst='/cmd_vel'),
        # Our files as twist_mux's launch arguments. Given any other way, twist_mux's own
        # default files are loaded as well, and their joy_priority lock blocks Nav2.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory(
                    'twist_mux'), 'launch/twist_mux_launch.py')
            ),
            launch_arguments={
                'config_topics': get_package_share_directory('arlobot_ros') + '/param/twist_mux_topics.yaml',
                'config_locks': get_package_share_directory('arlobot_ros') + '/param/twist_mux_locks.yaml',
            }.items(),
        ),
        # Lidar Node
        Node(
            package='rplidar_ros',
            executable='rplidar_node',
            name='rplidar_node',
            output='screen',
            parameters=[
                {
                    'serial_port': EnvironmentVariable('RPLIDAR_USB_PORT'),
                },
                {
                    # A3 Works at 256000, others at half this speed.
                    'serial_baudrate': EnvironmentVariable('RPLIDAR_BAUDRATE'),
                },
                {
                    'frame_id': 'rplidar'
                },
                {
                    'inverted': False,
                },
                {
                    # Angle compensation should make this work well with mapping tools https://github.com/allenh1/rplidar_ros/pull/12
                    # "With angle compensation enabled you should be able to get consistent laser scan sizes that are evenly distributed which will make slam packages happy."
                    'angle_compensate': True
                },
                {
                    'scan_mode': 'Sensitivity'
                },
                {
                    # In theory this can be anywhere from 5.0 to 20.0, with 10.0 being the default.
                    # a "10Hz" san frequency is a 16 kHz sample rate according to the Slamtec A3 Datasheet here:
                    # https://www.slamtec.ai/wp-content/uploads/2023/11/LD310_SLAMTEC_rplidar_datasheet_A3M1_v1.9_en.pdf
                    # I have not tested yet to see how adjusting this affects results and/or CPU usage.
                    'scan_frequency': 10.0
                },
            ]
        ),
        # Navigation via NAV2 (see nav2_nodes above)
        ComposableNodeContainer(
            package='rclcpp_components',
            # "isolated" gives each server its own executor thread, as Nav2's own bringup does.
            executable='component_container_isolated',
            name='nav2_container',
            namespace='',
            output='screen',
            respawn=True,
            respawn_delay=2.0,
            # The costmaps are nodes created inside the planner and controller servers. They only see
            # parameters given to the whole process, and silently use Nav2's defaults without this.
            parameters=[nav2_params],
            composable_node_descriptions=nav2_nodes,
        ),

        # SLAM via slam_toolbox
        slam_toolbox,
        # It is a lifecycle node, so it does nothing until it is configured and then activated.
        RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=slam_toolbox,
            start_state='configuring',
            goal_state='inactive',
            entities=[EmitEvent(event=ChangeState(
                lifecycle_node_matcher=matches_action(slam_toolbox),
                transition_id=Transition.TRANSITION_ACTIVATE,
            ))],
        )),
        EmitEvent(event=ChangeState(
            lifecycle_node_matcher=matches_action(slam_toolbox),
            transition_id=Transition.TRANSITION_CONFIGURE,
        )),
    ])


if __name__ == '__main__':
    generate_launch_description()
