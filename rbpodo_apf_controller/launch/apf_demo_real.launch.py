"""APF Demo Launch File with Real Robot Support.

Supports both simulation-only (rviz_sim) and real robot (real) modes.
In real mode, both simulation and real robot move in sync with APF.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch import conditions
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def generate_launch_description():
    apf_pkg = get_package_share_directory("rbpodo_apf_controller")
    bringup_pkg = get_package_share_directory("rbpodo_bringup")

    model_path = os.path.join(apf_pkg, "urdf", "rb10_1300e_apf.urdf.xacro")
    rviz_config = os.path.join(apf_pkg, "config", "apf_rviz.rviz")
    apf_params = os.path.join(apf_pkg, "config", "apf_params.yaml")
    controllers_yaml = os.path.join(bringup_pkg, "config", "controllers.yaml")

    # Launch arguments
    robot_mode = LaunchConfiguration("robot_mode")  # "rviz_sim", "real"
    simulation_mode = LaunchConfiguration("simulation_mode")  # true for rviz_sim, false for real
    robot_ip = LaunchConfiguration("robot_ip")
    model_id = LaunchConfiguration("model_id")
    use_real_sensor = LaunchConfiguration("use_real_sensor")
    use_fake_proximity_publisher = LaunchConfiguration("use_fake_proximity_publisher")
    obstacle_sim_enabled = LaunchConfiguration("obstacle_sim_enabled")
    use_individual_proximity_sensors = LaunchConfiguration("use_individual_proximity_sensors")
    proximity_sensor_mapping = LaunchConfiguration("proximity_sensor_mapping")

    # Robot description for simulation
    robot_description_sim = Command([
        FindExecutable(name="xacro"), " ", model_path,
        " use_fake_hardware:=true",
    ])

    # Simulation robot setup (for RViz visualization)
    sim_nodes = [
        # Robot State Publisher (RViz visualization)
        # Subscribes to /joint_states_mapped (base~wrist3) from joint_state_mapper
        # joint_state_mapper converts joint_1~6 (from servo_vr_node) to base~wrist3 (URDF convention)
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="both",
            parameters=[{
                "robot_description": ParameterValue(
                    robot_description_sim, value_type=str
                ),
                "use_sim_time": False,
            }],
            remappings=[
                ("joint_states", "joint_states_mapped"),  # Use mapped joint states (base~wrist3)
            ],
        ),

        # ros2_control_node (simulation)
        # Only for rviz_sim mode
        # For real mode: use rbpodo_bringup's ros2_control_node
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            name="controller_manager",
            parameters=[
                {
                    "robot_description": ParameterValue(
                        robot_description_sim, value_type=str
                    ),
                },
                controllers_yaml,
            ],
            remappings=[
                ("joint_states", "rbpodo/joint_states"),
            ],
            output="both",
            on_exit=Shutdown(),
            condition=IfCondition(PythonExpression([
                "'", robot_mode, "' == 'rviz_sim'"
            ])),
        ),

        # Joint State Broadcaster (simulation)
        # Only for rviz_sim mode
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["joint_state_broadcaster"],
            output="screen",
            condition=IfCondition(PythonExpression([
                "'", robot_mode, "' == 'rviz_sim'"
            ])),
        ),

        # Position Controllers (simulation)
        # Only for rviz_sim mode
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["position_controllers"],
            output="screen",
            condition=IfCondition(PythonExpression([
                "'", robot_mode, "' == 'rviz_sim'"
            ])),
        ),

        # Joint State Mapper (real mode only)
        # Maps joint_1~6 -> base~wrist3 and publishes to /joint_states_mapped
        # Note: robot_state_publisher now directly uses /joint_states from servo_vr_node
        # This mapper is kept for other nodes that might need mapped joint states
        Node(
            package="rbpodo_apf_controller",
            executable="joint_state_mapper",
            name="joint_state_mapper",
            output="screen",
            condition=IfCondition(PythonExpression([
                "'", robot_mode, "' == 'real'"
            ])),
        ),

        # Joint State Publisher (relay) - REMOVED
        # We no longer relay /rbpodo/joint_states to /joint_states
        # robot_state_publisher now directly follows servo_vr_node's /joint_states
        # If servo_vr_node is not available in rviz_sim mode, ros2_control's joint_states will be used directly
    ]

    # Real robot setup (only for real mode)
    bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_pkg, "launch", "rbpodo.launch.py")
        ),
        launch_arguments={
            "robot_ip": robot_ip,
            "model_id": model_id,
            "use_fake_hardware": "false",
            "cb_simulation": "false",
            "use_rviz": "false",  # We'll use our own rviz
            "use_joint_state_publisher": "false",  # Disable: servo_vr_node publishes /joint_states directly
            "use_robot_state_publisher": "false",  # Disable: We use our own robot_state_publisher in sim_nodes
        }.items(),
        condition=IfCondition(PythonExpression([
            "'", robot_mode, "' == 'real'"
        ])),
    )

    # Fake ToF Publisher (only if not using real sensor)
    fake_tof_publisher = Node(
        package="rbpodo_apf_controller",
        executable="fake_tof_publisher",
        name="fake_tof_publisher",
        output="screen",
        parameters=[
            apf_params,
            {"obstacle_sim_enabled": obstacle_sim_enabled},
        ],
        condition=IfCondition(PythonExpression([
            "'", use_real_sensor, "' == 'false'"
        ])),
    )

    # Fake Proximity Publisher (for testing real sensor mode without hardware)
    fake_proximity_publisher = Node(
        package="rbpodo_proximity_controller",
        executable="fake_proximity_publisher",
        name="fake_proximity_publisher",
        output="screen",
        parameters=[
            {"obstacle_sim_enabled": obstacle_sim_enabled},
            {"obstacle_position": [0.3, 0.0, 0.8]},
            {"publish_rate": 100.0},
            {"max_range": 200.0},
            {"default_range": 200.0},
        ],
        condition=IfCondition(PythonExpression([
            "'", use_real_sensor, "' == 'true' and '", use_fake_proximity_publisher, "' == 'true'"
        ])),
    )

    # APF Controller node (always runs)
    apf_controller = Node(
        package="rbpodo_apf_controller",
        executable="apf_controller",
        name="apf_controller",
        output="screen",
        parameters=[
            apf_params,
            {"simulation_mode": simulation_mode},
            {"real_robot_ip": robot_ip},
            {"robot_mode": robot_mode},
            {"use_real_sensor": use_real_sensor},
            {"use_individual_proximity_sensors": use_individual_proximity_sensors},
            {"proximity_sensor_mapping": proximity_sensor_mapping},
        ],
    )

    # RB10 Command Bridge (for real robot mode only)
    # Converts /position_controllers/commands to RB10 API MoveJ calls
    # IMPORTANT: simulation_mode must be False for real robot control
    rb10_command_bridge = Node(
        package="rbpodo_apf_controller",
        executable="rb10_command_bridge",
        name="rb10_command_bridge",
        output="screen",
        parameters=[
            {"robot_ip": robot_ip},
            {"simulation_mode": "false"},  # Always False for real robot control (PG_MODE.REAL)
        ],
        condition=IfCondition(PythonExpression([
            "'", robot_mode, "' == 'real'"
        ])),
    )

    # RViz (always launch for visualization)
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["--display-config", rviz_config] if os.path.exists(rviz_config) else [],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "robot_mode",
            default_value="rviz_sim",
            description="Robot mode: 'rviz_sim' (RViz simulation only), 'real' (real robot + RViz)",
        ),
        DeclareLaunchArgument(
            "simulation_mode",
            default_value="true",
            description="Legacy parameter: If true, only simulation robot moves. If false, both real and sim move. (Use robot_mode instead)",
        ),
        DeclareLaunchArgument(
            "robot_ip",
            default_value="192.168.111.50",
            description="Real robot IP address",
        ),
        DeclareLaunchArgument(
            "model_id",
            default_value="rb10_1300e",
            description="Robot model ID",
        ),
        DeclareLaunchArgument(
            "use_real_sensor",
            default_value="true",
            description=(
                "센서 모드 선택: "
                "true = 실제 센서 데이터(/proximity_distance 토픽) 사용, "
                "false = 가짜 ToF 센서 데이터(/link3_tof_*/range 토픽) 사용"
            ),
        ),
        DeclareLaunchArgument(
            "use_fake_proximity_publisher",
            default_value="false",
            description=(
                "실제 센서 모드에서도 테스트용 fake_proximity_publisher 사용: "
                "true = fake_proximity_publisher 실행 (실제 센서가 없을 때 테스트용), "
                "false = 실제 센서 하드웨어 사용"
            ),
        ),
        DeclareLaunchArgument(
            "obstacle_sim_enabled",
            default_value="false",
            description="Enable virtual obstacle simulation in fake ToF publisher",
        ),
        DeclareLaunchArgument(
            "use_individual_proximity_sensors",
            default_value="true",
            description=(
                "개별 센서 토픽 사용: "
                "true = /proximity_distance1-4 토픽 구독 (Range 타입), "
                "false = /proximity_distance 토픽 구독 (Float32MultiArray 타입)"
            ),
        ),
        DeclareLaunchArgument(
            "proximity_sensor_mapping",
            default_value="[1, 2, 3, 4]",
            description=(
                "센서 ID 매핑 [N, S, E, W]: "
                "예: [1, 2, 3, 4] = proximity_distance1→N, proximity_distance2→S, ..."
            ),
        ),

        # Simulation nodes (for rviz_sim and real modes)
        *sim_nodes,

        # Real robot nodes (only for real mode)
        bringup_launch,

        # Sensor publishers
        fake_tof_publisher,
        fake_proximity_publisher,

        # APF Controller
        apf_controller,

        # RB10 Command Bridge (for real robot control)
        rb10_command_bridge,

        # RViz
        rviz_node,
    ])

