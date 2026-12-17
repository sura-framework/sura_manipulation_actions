"""Resolve robot descriptions and manipulation defaults for the package launches."""

import os

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch.substitutions import Command, FindExecutable
from launch_ros.parameter_descriptions import ParameterValue


DESCRIPTION_ARGUMENTS = {
    "description_profile": "",
    "robot_description_package": "",
    "robot_description_file": "",
    "robot_description_semantic_package": "",
    "robot_description_semantic_file": "",
    "xacro_arguments": "",
    "srdf_xacro_arguments": "",
    "moveit_config_package": "",
    "planning_pipelines_file": "",
    "ompl_planning_file": "",
    "joint_limits_file": "",
    "kinematics_file": "",
}


def _load_profile(namespace, profile_name):
    try:
        # Bringup also launches this package, so importing its profile loader is optional.
        from sura_bringup.profiles import load_bringup_description, normalize_description_arms
    except ModuleNotFoundError as error:
        if profile_name or error.name not in ("sura_bringup", "sura_bringup.profiles"):
            raise
        return {}, {}
    if not namespace:
        return {}, {}
    try:
        profile = load_bringup_description(namespace, profile_name)
    except (PackageNotFoundError, FileNotFoundError):
        if profile_name:
            raise
        return {}, {}
    description = profile.get("description", {})
    arms = normalize_description_arms(description.get("arms"), description.get("xacro", ""))
    return profile, arms


class RobotSettings:
    """Profile values with CIRTESUB defaults and explicit launch overrides."""

    def __init__(self, argument):
        self.namespace = argument("robot_namespace").strip("/")
        profile_name = argument("description_profile").strip()
        if profile_name == "g1":
            self._configure_g1(argument)
            return
        self.profile, arms = _load_profile(self.namespace, profile_name)
        self.layout = arms.get("layout", "dual")
        family = arms.get("family", "alpha")
        prefixes = arms.get("prefixes", ["alpha_left", "alpha_right"])
        self.arm_names = [prefix.strip("/") for prefix in prefixes]
        self.arms = dict(zip(("left", "right"), self.arm_names))
        self.manager_namespace = arms.get("manager_namespace", "alpha/controller")
        self.manager_topic = self.topic(self.manager_namespace)
        topic_prefix = arms.get("topic_prefix", "alpha")
        self.arm_topic_prefix = topic_prefix
        self.joint_states_topic = self.topic(f"{topic_prefix}/joint_states")
        self.bimanual_group = f"dual_{family}"

        description = self.profile.get("description", {})
        self.gcs = self.profile.get("gcs") or {}
        self.share = get_package_share_directory("sura_manipulation_actions")
        self.description_package = description.get("package", "cirtesub_description")
        moveit_package = self.gcs.get(
            "moveit_package",
            f"{self.namespace}_description" if self.gcs.get("srdf") else "cirtesub_description")
        moveit_dir = self.gcs.get("moveit_dir", "moveit2")
        environment = self.profile.get("robot", {}).get("environment", "sim")
        simulated = environment == "sim"
        use_sim = str(simulated).lower()
        limits_key = "joint_limits" if simulated else "joint_limits_real"
        desired = self.topic(f"{topic_prefix}/desired_joint_states")
        stonefish_states = self.topic(f"stonefish/{topic_prefix}/joint_states")
        defaults = {
            "robot_description_package": self.description_package,
            "robot_description_file": description.get(
                "xacro", "urdf/cirtesub_dual_alpha.urdf.xacro"),
            "robot_description_semantic_package": moveit_package,
            "robot_description_semantic_file": self.gcs.get(
                "srdf", "moveit2/cirtesub_dual_alpha.srdf.xacro"),
            "xacro_arguments": (
                f"robot_name:={self.namespace} environment:={environment} "
                f"arms:={self.layout} use_sim:={use_sim} "
                f"{family}_desired_joint_states_topic:={desired} "
                f"{family}_joint_states_topic:={stonefish_states} "
                f"{family}_normalized_joint_states_topic:={self.joint_states_topic}"
            ),
            "srdf_xacro_arguments": (
                f"robot_name:={self.namespace} floating_base:=true world_frame:=world_ned"),
            "moveit_config_package": moveit_package,
            "planning_pipelines_file": os.path.join(moveit_dir, "planning_pipelines.yaml"),
            "ompl_planning_file": os.path.join(moveit_dir, "ompl_planning.yaml"),
            "joint_limits_file": os.path.join(
                moveit_dir, self.gcs.get(limits_key, "joint_limits.yaml")),
            "kinematics_file": os.path.join(moveit_dir, "kinematics.yaml"),
        }
        self.description_arguments = {
            name: argument(name) or value for name, value in defaults.items()
        }

    def _configure_g1(self, argument):
        self.namespace = ""
        self.profile = {}
        self.family = "g1"
        self.world_frame = "world"
        self.gcs = {}
        self.layout = "dual"
        self.arm_names = ["left_arm", "right_arm"]
        self.arms = dict(zip(("left", "right"), self.arm_names))
        self.manager_namespace = ""
        self.manager_topic = ""
        self.arm_topic_prefix = ""
        self.joint_states_topic = "/joint_states"
        self.bimanual_group = "both_arms"
        self.share = get_package_share_directory("sura_manipulation_actions")
        self.description_package = "g1_bringup"
        defaults = {
            **DESCRIPTION_ARGUMENTS,
            "robot_description_package": "g1_bringup",
            "robot_description_file": "urdf/g1_ros2_control.urdf.xacro",
            "robot_description_semantic_package": "g1_bringup",
            "robot_description_semantic_file": "config/moveit/g1.srdf",
            "moveit_config_package": "g1_bringup",
            "joint_limits_file": "config/moveit/joint_limits.yaml",
            "kinematics_file": "config/moveit/kinematics.yaml",
        }
        self.description_arguments = {
            name: argument(name) or value for name, value in defaults.items()
        }

    def topic(self, name):
        return "/" + "/".join(part for part in (self.namespace, name) if part)

    def render(self, value):
        if isinstance(value, str):
            if not self.namespace:
                value = value.replace("${robot_namespace}/", "")
            value = value.replace("${robot_namespace}", self.namespace)
            value = value.replace("${arm_manager_namespace}", self.manager_namespace)
            value = value.replace("${arm_topic_prefix}", self.arm_topic_prefix)
            return value.replace("//", "/")
        if isinstance(value, dict):
            return {key: self.render(item) for key, item in value.items()}
        if isinstance(value, list):
            return [self.render(item) for item in value]
        return value

    def description_parameter(self, semantic=False):
        description = self.description_arguments
        package_key = "robot_description_semantic" if semantic else "robot_description"
        package = get_package_share_directory(description[f"{package_key}_package"])
        path = os.path.join(package, description[f"{package_key}_file"])
        argument_key = "srdf_xacro_arguments" if semantic else "xacro_arguments"
        arguments = self.render(description[argument_key])
        command = Command([FindExecutable(name="xacro"), " ", path, " ", arguments])
        return ParameterValue(command, value_type=str)

    def moveit_file(self, name):
        description = self.description_arguments
        share = get_package_share_directory(description["moveit_config_package"])
        return os.path.join(share, description[name])

    def config_path(self, name):
        if self.description_package == "g1_bringup":
            return os.path.join(self.share, "config", f"{name}_g1.yaml")
        suffix = "_girona500" if self.description_package == "girona500_description" else ""
        if suffix and self.layout == "single":
            suffix += "_single"
        return os.path.join(self.share, "config", f"{name}{suffix}.yaml")

    def rviz_config(self, fallback):
        rviz = self.gcs.get("rviz")
        if rviz:
            return os.path.join(get_package_share_directory(rviz["package"]), rviz["config"])
        return os.path.join(self.share, "rviz", fallback)

    def planner_config(self, filename):
        with open(filename, encoding="utf-8") as stream:
            document = yaml.safe_load(stream)
        if (not isinstance(document, dict) or not isinstance(document.get("/**"), dict)
                or not isinstance(document["/**"].get("ros__parameters"), dict)):
            raise ValueError(f"{filename} must contain /**: ros__parameters:")
        return self.render(document["/**"]["ros__parameters"])

    def configure_facing(self, config):
        pair = config.get("active_pair", config["pair_names"][0])
        prefix = f"pairs.{pair}"
        arms = config[f"{prefix}.arms"]
        manager = config.get(f"{prefix}.task_manager_service", "")
        suffix = "/controller_manager/list_controllers"
        controller_ns = manager[:-len(suffix)] if manager.endswith(suffix) else self.manager_topic
        task_prefix = f"{controller_ns}/task_priority/tasks"
        tasks_key = f"{prefix}.facing_tasks"
        guards_key = f"{prefix}.facing_guard_tasks"
        guards = config.get(guards_key, ["Facing_max_distance"])
        followers = [task for task in config.get(
            tasks_key, ["Facing_pointing", "Facing_roll", "Facing_distance"]) if task not in guards]
        if not followers:
            followers = [config.get(f"{prefix}.facing_task", "Facing_pointing")]
        config[tasks_key] = followers
        # Humble cannot load [] from a ROS parameter file.
        config[guards_key] = guards or [""]
        reference_topic = f"{task_prefix}/{followers[0]}"
        marker = {"facing.offset_max_age": config.get("facing.offset_max_age", 0.5)}
        for arm, side in zip(arms, ("left", "right")):
            offset = f"arms.{arm}.facing_offset_topic"
            marker[offset] = config.get(offset, f"{reference_topic}/{side}_offset")
            marker[f"arms.{arm}.facing_use_offset_topic"] = f"{reference_topic}/{side}_use_offset"
        return arms, task_prefix, marker

    def controller(self, arm):
        return f"{self.manager_topic}/{arm}_joint_trajectory_controller"

    def task(self, task_name):
        return f"{self.manager_topic}/task_priority/tasks/{task_name}"

    def joint_parameters(self):
        # Use the joint order from the controller configuration for numeric goals and presets.
        control = self.profile.get("ros2_control", {})
        controllers = {}
        if control.get("params"):
            package = control.get("params_package", self.description_package)
            path = os.path.join(get_package_share_directory(package), control["params"])
            with open(path, encoding="utf-8") as stream:
                controllers = yaml.safe_load(stream) or {}
        task_controller = controllers.get(f"{self.manager_topic}/task_priority_controller", {})
        task_parameters = task_controller.get("ros__parameters", {})
        parameters = {}
        for side, arm in self.arms.items():
            controller = self.controller(arm)
            task_name = f"{side}_joint_trajectory"
            parameters.update({
                f"{side}_arm_name": arm,
                f"{side}_group_name": arm,
                f"{side}_controller_action": f"{controller}/follow_joint_trajectory",
                f"{side}_task_action": f"{self.task(task_name)}/follow_joint_trajectory",
            })
            joints = controllers.get(controller, {}).get("ros__parameters", {}).get("joints")
            if joints:
                parameters[f"{side}_joint_names"] = joints
            task_joints = task_parameters.get(f"tasks.{task_name}.joint_names")
            if task_joints:
                parameters[f"{side}_task_joint_names"] = task_joints
        if self.layout == "single":
            parameters["right_arm_name"] = ""
        return parameters
