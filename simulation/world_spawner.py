import itertools
import math
import os

import launch
import numpy as np
import rclpy
import rclpy.node
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from rclpy.task import Future
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose

from simulation.groundtruth.road import renderer, road
from simulation.groundtruth.road.dynamic_obstacles import (
    DynamicObstacleController,
    RoutePoint,
    generate_obstacle_placements,
    select_authored_obstacles,
)

POSE_UPDATE_EPSILON = 0.001


class WorldSpawner(rclpy.node.Node):
    """World spawner node."""

    def __init__(self):
        """Initialize the WorldSpawner node."""
        super().__init__("world_spawner")

        # Get the package path
        self.package_share_path = get_package_share_directory("simulation")

        # Load the parameters from the ROS parameter server and initialize
        # the publishers and subscribers
        self.load_ros_params()
        self.get_logger().info("WorldSpawner node initialized")

        # TODO: read from a parameter; also hard-coded in world.sdf, the launch file
        # and ros_gz_bridge.yaml
        self.world_name = "smartrollerz"

        self.road = road.load(self.road_path)
        self.dynamic_pose_client = None
        self.dynamic_pose_requests = set()
        self.dynamic_heights = {}
        self.dynamic_pose_sent = {}
        self.spawn_road()
        self.spawn_road_signs()
        self.spawn_obstacles()

    def load_ros_params(self) -> None:
        """Gets the parameters from the ROS parameter server."""
        self.declare_parameter("road", "models/roads/default_road")
        self.declare_parameter("static_obstacle_count", 0)
        self.declare_parameter("dynamic_obstacle_count", 0)
        self.declare_parameter("randomize_dynamic_start", value=True)
        static_obstacle_count = self.get_parameter("static_obstacle_count").value
        dynamic_obstacle_count = self.get_parameter("dynamic_obstacle_count").value
        randomize_dynamic_start = self.get_parameter("randomize_dynamic_start").value
        if (
            isinstance(static_obstacle_count, bool)
            or not isinstance(static_obstacle_count, int)
            or static_obstacle_count < 0
            or isinstance(dynamic_obstacle_count, bool)
            or not isinstance(dynamic_obstacle_count, int)
            or dynamic_obstacle_count < 0
        ):
            raise ValueError("Obstacle counts must be non-negative integers")
        self.static_obstacle_count = static_obstacle_count
        self.dynamic_obstacle_count = dynamic_obstacle_count
        if not isinstance(randomize_dynamic_start, bool):
            raise TypeError("randomize_dynamic_start must be a boolean")
        self.randomize_dynamic_start = randomize_dynamic_start

        self.road_path = os.path.join(
            self.package_share_path,
            self.get_parameter("road").value,
            "road.py",
        )

    def spawn_road(self) -> None:
        """Spawns the road in the gazebo simulation."""
        road_dir = os.path.dirname(self.road_path)
        size = self.road.render_to_file(road_dir)
        image_path = os.path.join(
            road_dir.split("/simulation/")[2],
            f"{self.road._name}.png",
        )

        xml = f"""
            <sdf version="1.8">
            <model name="tile">
                <static>true</static>
                <link name="link">
                <visual name="visual">
                    <cast_shadows>false</cast_shadows>
                    <geometry>
                    <plane>
                        <normal>0 0 1</normal>
                        <size>{size.x} {size.y}</size>
                    </plane>
                    </geometry>
                    <material>
                    <ambient>0.8 0.8 0.8 1</ambient>
                    <diffuse>0.8 0.8 0.8 1</diffuse>
                    <specular>0.2 0.2 0.2 1</specular>
                    <pbr>
                        <metal>
                            <albedo_map>package://{image_path}</albedo_map>
                            <roughness>0.8</roughness>
                        </metal>
                    </pbr>
                    </material>
                </visual>
                </link>
            </model>
            </sdf>
            """

        self.spawn_model(
            model=xml,
            name="road",
            position=[0.0, 0.0, 0.0],
            orientation=np.asarray([0.0, 0.0, 0.0]),
        )

    def spawn_road_signs(self) -> None:
        """Spawns the road signs in the gazebo simulation."""
        # Get signs from the road sections and flatten the list
        signs = list(
            itertools.chain.from_iterable(
                section.traffic_signs for section in self.road.sections
            )
        )

        # Group the signs by their id
        signs.sort(key=lambda sign: sign.kind.id_)
        signs_grouped = itertools.groupby(signs, key=lambda sign: sign.kind.id_)

        # Iterate through each group of signs and prepend a incrementing number to the
        # name to avoid name collisions
        for _, sign_group in signs_grouped:
            for idx, sign in enumerate(sign_group):
                name = f"{sign.kind.mesh}_{idx}"
                xml = renderer.traffic_sign.generate_sdf_model(
                    mesh=sign.kind.mesh,
                    collision_box_position=sign.kind.collision_box_position,
                    collision_box_size=sign.kind.collision_box_size,
                )
                self.spawn_model(
                    model=xml,
                    name=name,
                    position=np.asarray([sign.center.x, sign.center.y, 0.0]),
                    orientation=np.asarray([0.0, 0.0, sign.orientation]),
                )

    def spawn_obstacles(self) -> None:
        """Spawns the obstacles in the gazebo simulation."""
        # Get obstacles from the road sections and flatten the list
        obstacles = [
            (section, obstacle)
            for section in self.road.sections
            for obstacle in section.obstacles
        ]
        authored_obstacles, generated_static_count = select_authored_obstacles(
            self.road, self.static_obstacle_count
        )
        retained_obstacle_ids = {id(obstacle) for _, obstacle in authored_obstacles}

        for idx, (_, obstacle) in enumerate(obstacles):
            if id(obstacle) not in retained_obstacle_ids:
                continue
            name = f"obstacle_{idx}"
            xml = renderer.obstacle.generate_sdf_model(
                obstacle_size=np.array(
                    [obstacle.depth, obstacle.width, obstacle.height]
                ),
                is_static=True,
            )
            self.spawn_model(
                model=xml,
                name=name,
                position=np.asarray(
                    [obstacle.center.x, obstacle.center.y, obstacle.height / 2]
                ),
                orientation=np.asarray([0.0, 0.0, obstacle.orientation]),
            )

        placements = generate_obstacle_placements(
            self.road,
            generated_static_count,
            self.dynamic_obstacle_count,
            randomize_dynamic_start=self.randomize_dynamic_start,
            reserved_obstacle_ids=retained_obstacle_ids,
        )
        dynamic_names = []
        generated_static_index = 0
        dynamic_index = 0
        for placement in placements:
            is_dynamic = placement.dynamic
            name = (
                f"dynamic_obstacle_{dynamic_index}"
                if is_dynamic
                else f"generated_obstacle_{generated_static_index}"
            )
            if is_dynamic:
                dynamic_names.append(name)
                self.dynamic_heights[name] = placement.height / 2
                dynamic_index += 1
            else:
                generated_static_index += 1
            xml = renderer.obstacle.generate_sdf_model(
                obstacle_size=np.array(
                    [placement.length, placement.width, placement.height]
                ),
                is_static=not is_dynamic,
            )
            self.spawn_model(
                model=xml,
                name=name,
                position=np.asarray([placement.x, placement.y, placement.z]),
                orientation=np.asarray([0.0, 0.0, placement.yaw]),
            )

        if dynamic_names:
            self.dynamic_motion = DynamicObstacleController(
                self.road,
                placements,
                dynamic_names,
                authored_obstacle_ids=retained_obstacle_ids,
            )
            dynamic_pose_client = self.create_client(
                SetEntityPose,
                f"/world/{self.world_name}/set_pose",
            )
            if not dynamic_pose_client.wait_for_service(timeout_sec=10.0):
                raise RuntimeError(
                    "Gazebo set_pose service is unavailable for dynamic obstacles"
                )
            self.dynamic_pose_client = dynamic_pose_client
            self.create_timer(0.05, self.update_dynamic_obstacles)

    def update_dynamic_obstacles(self) -> None:
        """Move dynamic models along the seeded right-lane road route."""
        if self.dynamic_pose_client is None:
            return
        sim_time = self.get_clock().now().nanoseconds / 1e9
        updates = self.dynamic_motion.advance(sim_time)
        for name, point in updates.items():
            if name in self.dynamic_pose_requests:
                continue
            previous = self.dynamic_pose_sent.get(name)
            if (
                previous is not None
                and math.hypot(point.x - previous.x, point.y - previous.y)
                < POSE_UPDATE_EPSILON
                and abs(math.remainder(point.yaw - previous.yaw, 2 * math.pi))
                < POSE_UPDATE_EPSILON
            ):
                continue
            request = SetEntityPose.Request()
            request.entity.name = name
            request.entity.type = Entity.MODEL
            request.pose.position.x = point.x
            request.pose.position.y = point.y
            request.pose.position.z = self.dynamic_heights[name]
            request.pose.orientation.z = math.sin(point.yaw / 2)
            request.pose.orientation.w = math.cos(point.yaw / 2)
            self.dynamic_pose_requests.add(name)
            future = self.dynamic_pose_client.call_async(request)
            future.add_done_callback(
                lambda result, entity_name=name, pose=point: self._pose_request_done(
                    entity_name, pose, result
                )
            )

    def _pose_request_done(self, name: str, pose: RoutePoint, future: Future) -> None:
        self.dynamic_pose_requests.discard(name)
        try:
            response = future.result()
        except Exception as error:
            self.get_logger().error(f"Failed to update {name}: {error}")
            return
        if response is None:
            self.get_logger().error(f"Gazebo returned no pose response for {name}")
            return
        if not response.success:
            self.get_logger().warning(f"Gazebo rejected pose update for {name}")
            return
        self.dynamic_pose_sent[name] = pose

    def spawn_model(
        self,
        model: str,
        name: str,
        position: np.ndarray = None,
        orientation: np.ndarray = None,
    ) -> None:
        """Spawn a model in Gazebo.

        Args:
            model: Path to the URDF/SDF model file or xml string of the model.
            name: Name of the entity in Gazebo. Duplicates will not be spawned.
            position: A numpy array [x, y, z] representing the position.
            orientation: A numpy array [roll, pitch, yaw] representing the orientation.
        """
        self.get_logger().info(f"Spawning {name}")
        gz_spawn_model_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [
                    PathJoinSubstitution(
                        [
                            get_package_share_directory("ros_gz_sim"),
                            "launch",
                            "gz_spawn_model.launch.py",
                        ]
                    )
                ]
            ),
            launch_arguments={
                "world": self.world_name,
                "model_string": model,
                "entity_name": name,
                "x": str(position[0]),
                "y": str(position[1]),
                "z": str(position[2]),
                "R": str(orientation[0]),
                "P": str(orientation[1]),
                "Y": str(orientation[2]),
            }.items(),
        )

        ls = launch.LaunchService()
        ls.include_launch_description(LaunchDescription([gz_spawn_model_launch]))
        ls.run()


def main(args: list[str] | None = None) -> None:
    """Main function to start the WorldSpawner.

    Args:
        args: Command-line arguments passed to rclpy.init().
    """
    rclpy.init(args=args)
    node = WorldSpawner()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        # Shutdown if not already done by the ROS2 launch system
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
