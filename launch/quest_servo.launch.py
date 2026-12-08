"""Start FR3 + MoveIt Servo. Defaults to fake hardware; never auto-starts XR."""
from pathlib import Path
import json
import sys
import yaml
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, ExecuteProcess, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from franka_quest import realtime  # noqa: E402


def setup(context):
    value = lambda key: LaunchConfiguration(key).perform(context)
    fake = value("use_fake_hardware")
    if fake not in ("true", "false"):
        raise RuntimeError("use_fake_hardware must be true or false")
    stage = value("motion_stage")
    if stage not in ("1", "2", "3"):
        raise RuntimeError("motion_stage must be 1, 2 or 3")
    mapping = value("mapping_config")
    if not mapping:
        mapping = str(ROOT / "config" / ("vr_fake.json" if fake == "true" else f"vr_real_stage{stage}.json"))
    settings = json.loads(Path(mapping).read_text())
    if fake == "false" and json.loads(Path(mapping).read_text()).get("simulation_only", False):
        raise RuntimeError("This mapping profile is for simulation only.")
    robot_env = {}
    if fake == "false":
        if value("robot_ip") == "192.0.2.11" or not value("robot_ip"):
            raise RuntimeError("Set robot_ip to your robot C2 address for real control")
        rt_plan = realtime.plan(value("realtime"), realtime.kernel_is_rt(), realtime.rtprio_limit(),
                                realtime.cpu_governors())
        if rt_plan.errors:
            raise RuntimeError("; ".join(rt_plan.errors))
        for warning in rt_plan.warnings:
            print(f"[quest_servo] WARNING: {warning}", flush=True)
        print(f"[quest_servo] libfranka realtime config: {rt_plan.libfranka_config}", flush=True)
        robot_env = rt_plan.env
        robot_env["FRANKA_TRAJECTORY_STAGE"] = stage
        failure_log = ROOT / "log" / "real_runtime" / "control_failure.csv"
        failure_log.parent.mkdir(parents=True, exist_ok=True)
        robot_env["FRANKA_CONTROL_LOG"] = str(failure_log)
        if value("enable_robot") != "true":
            raise RuntimeError("Set enable_robot:=true only after C2/FCI and workspace calibration checks.")
        if value("mock_input") == "true":
            raise RuntimeError("Synthetic input is forbidden with real hardware.")
    bringup = Path(get_package_share_directory("franka_bringup"))
    description = Path(get_package_share_directory("franka_description"))
    moveit = Path(get_package_share_directory("franka_fr3_moveit_config"))
    mappings = {"robot_type": "fr3", "robot_ip": value("robot_ip"),
                "use_fake_hardware": fake, "hand": "true", "ee_id": "franka_hand"}
    urdf = xacro.process_file(str(bringup / "urdf/franka_arm.urdf.xacro"), mappings=mappings).toxml()
    srdf = xacro.process_file(str(description / "robots/fr3/fr3.srdf.xacro"), mappings=mappings).toxml()
    kinematics = yaml.safe_load((moveit / "config/kinematics.yaml").read_text())
    params = yaml.safe_load((ROOT / "config/servo.yaml").read_text())
    if value("servo_output_topic"):
        params["command_out_topic"] = value("servo_output_topic")
    controllers = str(ROOT / "config" / ("controllers_fake.yaml" if fake == "true" else "controllers_real.yaml"))
    robot = Node(package="controller_manager", executable="ros2_control_node",
                 parameters=[{"robot_description": urdf}, controllers],
                 remappings=[("joint_states", "arm_joint_states")], output="screen",
                 additional_env=robot_env,
                 on_exit=Shutdown(reason="Robot control process exited"))
    state = Node(package="robot_state_publisher", executable="robot_state_publisher",
                 parameters=[{"robot_description": urdf}], output="screen")
    spawners = [Node(package="controller_manager", executable="spawner",
                     arguments=[name, "--controller-manager-timeout", "60"], output="screen")
                for name in ("joint_state_broadcaster", "fr3_arm_controller")]
    gripper = Node(package="franka_gripper", executable="franka_gripper_node", name="franka_gripper",
                   parameters=[{"robot_ip": value("robot_ip"),
                                "joint_names": ["fr3_finger_joint1", "fr3_finger_joint2"],
                                "default_speed": 0.1,
                                "default_grasp_epsilon.inner": 0.005,
                                "default_grasp_epsilon.outer": 0.08,
                                "state_publish_rate": 30, "feedback_publish_rate": 30}],
                   output="screen", on_exit=Shutdown(reason="Gripper driver exited"))
    joint_merge = Node(package="joint_state_publisher", executable="joint_state_publisher",
        # Publishes URDF default poses until sources arrive; servo_bridge therefore starts
        # Servo only after /joint_states matches /arm_joint_states (prevents start-up jump reflex).
        parameters=[{"source_list": ["/arm_joint_states", "/franka_gripper/joint_states"], "rate": 100}],
        output="screen")
    servo = Node(package="moveit_servo", executable="servo_node_main", name="servo_node",
                 parameters=[{"moveit_servo": params}, {"robot_description": urdf},
                             {"robot_description_semantic": srdf},
                             {"robot_description_kinematics": kinematics}], output="screen",
                 on_exit=Shutdown(reason="Servo process exited"))
    command = [sys.executable, "-m", "franka_quest.legacy.servo", "--config", mapping,
               "--port", value("input_port")]
    if fake == "true":
        command.append("--fake-gripper")
    else:
        command.append("--real-gripper")
    if value("mock_input") == "true":
        command.append("--mock")
    bridge = ExecuteProcess(cmd=command, cwd=str(ROOT), output="screen",
                            on_exit=Shutdown(reason="VR input bridge exited"))
    nodes = [robot, state, servo, bridge, joint_merge, *spawners]
    if fake == "false":
        nodes.append(gripper)
        nodes.append(ExecuteProcess(cmd=[sys.executable, "-m", "franka_quest.gripper",
                     "--ros-args", "-p", "max_width:=" + str(settings["gripper_max_width"]),
                     "-p", "force:=20.0"], cwd=str(ROOT), output="screen",
                     on_exit=Shutdown(reason="VR gripper watchdog exited")))
    if value("use_rviz") == "true":
        nodes.append(Node(package="rviz2", executable="rviz2", arguments=["-d", str(ROOT / "config/quest.rviz")],
                          parameters=[{"robot_description": urdf}], output="screen"))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_fake_hardware", default_value="true"),
        DeclareLaunchArgument("enable_robot", default_value="false"),
        DeclareLaunchArgument("mock_input", default_value="false"),
        DeclareLaunchArgument("input_port", default_value="5555"),
        DeclareLaunchArgument("servo_output_topic", default_value="",
                              description="Optional diagnostic trajectory topic; empty sends to arm controller"),
        DeclareLaunchArgument("robot_ip", default_value="192.0.2.11"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument("realtime", default_value="auto",
                              description="auto: enforce RT when a PREEMPT_RT kernel is booted, "
                                          "otherwise run without it. off: never enforce RT (libfranka kIgnore)"),
        DeclareLaunchArgument("motion_stage", default_value="1",
                              description="Validated step-up only: 1, 2, 3; restart between stages"),
        DeclareLaunchArgument("mapping_config", default_value="",
                              description="Empty selects vr_fake.json for fake hardware, stage profile for real"),
        OpaqueFunction(function=setup),
    ])
