#!/usr/bin/env python3
"""Añade la mesa como objeto de colisión a la escena de planificación de MoveIt 2 y termina."""
from __future__ import annotations

import sys

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive

from surgical_cell_sim.cell import load_cell, table_box


def make_scene(table) -> PlanningScene:
    size, center = table_box(table)
    box = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size))
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = center
    pose.orientation.w = 1.0
    obj = CollisionObject()
    obj.header.frame_id = table['frame_id']
    obj.id = table['id']
    obj.primitives.append(box)
    obj.primitive_poses.append(pose)
    obj.operation = CollisionObject.ADD
    scene = PlanningScene(is_diff=True)
    scene.robot_state.is_diff = True
    scene.world.collision_objects.append(obj)
    return scene


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Node('table_scene_node')
    node.declare_parameter('cell_file', '')
    node.declare_parameter('timeout_s', 60.0)
    ok = False
    try:
        table = load_cell(node.get_parameter('cell_file').value)['table']
        client = node.create_client(ApplyPlanningScene, 'apply_planning_scene')
        if not client.wait_for_service(timeout_sec=float(node.get_parameter('timeout_s').value)):
            node.get_logger().error('apply_planning_scene no disponible: ¿está activo move_group?')
        else:
            future = client.call_async(ApplyPlanningScene.Request(scene=make_scene(table)))
            rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
            ok = future.done() and future.result().success
            size, center = table_box(table)
            if ok:
                node.get_logger().info(f'Mesa añadida: tamaño={size} centro={tuple(round(c, 4) for c in center)}')
            else:
                node.get_logger().error('MoveIt no aceptó la mesa en la escena.')
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
