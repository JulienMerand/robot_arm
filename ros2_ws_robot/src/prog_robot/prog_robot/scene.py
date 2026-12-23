"""Add the workspace's collision objects to the MoveIt planning scene.

    ros2 run prog_robot scene --ros-args --params-file config/scene.yaml

The boxes are read from the parameters (see config/scene.yaml). The node waits
for move_group, applies the boxes once and exits (with an error if a box could
not be added). Run it again after editing
the file: an object with the same name is replaced.
"""
import sys

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive


def make_box(frame_id, name, size, position):
    box = CollisionObject()
    box.header.frame_id = frame_id
    box.id = name
    primitive = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(v) for v in size])
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (float(v) for v in position)
    pose.orientation.w = 1.0
    box.primitives.append(primitive)
    box.primitive_poses.append(pose)
    box.operation = CollisionObject.ADD
    return box


def main():
    rclpy.init()
    node = Node("scene", automatically_declare_parameters_from_overrides=True)
    log = node.get_logger()

    frame_id = node.get_parameter_or("frame_id").value or "world"
    names = node.get_parameter_or("boxes").value or []
    scene = PlanningScene(is_diff=True)
    ok = True
    for name in names:
        size = node.get_parameter_or(f"{name}.size").value
        position = node.get_parameter_or(f"{name}.position").value
        if size is None or position is None or len(size) != 3 or len(position) != 3:
            log.error(f"Box '{name}' needs size: [x, y, z] and position: [x, y, z]; skipped")
            ok = False
            continue
        scene.world.collision_objects.append(make_box(frame_id, name, size, position))

    client = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    while not client.wait_for_service(timeout_sec=2.0):
        log.info("Waiting for move_group (/apply_planning_scene)...")
    future = client.call_async(ApplyPlanningScene.Request(scene=scene))
    rclpy.spin_until_future_complete(node, future)
    added = [o.id for o in scene.world.collision_objects]
    if future.result() is not None and future.result().success:
        log.info(f"Added {len(added)} collision objects to the planning scene: {', '.join(added)}")
    else:
        log.error("move_group refused the collision objects")
        ok = False
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
