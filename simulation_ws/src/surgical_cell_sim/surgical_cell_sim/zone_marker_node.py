#!/usr/bin/env python3
"""Publica las zonas de la celda como marcadores de RViz2. Son visuales: MoveIt no las evita."""
from __future__ import annotations

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray

from surgical_cell_sim.cell import load_cell, zone_boxes
from surgical_cell_sim.rviz import ZONES_TOPIC


def make_markers(cell) -> MarkerArray:
    frame = cell['table']['frame_id']
    out = MarkerArray()
    for i, (name, zone, size, center) in enumerate(zone_boxes(cell)):
        area = Marker(ns=name, id=2 * i, type=Marker.CUBE, action=Marker.ADD)
        text = Marker(ns=name, id=2 * i + 1, type=Marker.TEXT_VIEW_FACING, action=Marker.ADD,
                      text=zone['label'])
        for m in (area, text):
            m.header.frame_id = frame
            m.pose.position.x, m.pose.position.y, m.pose.position.z = center
            m.pose.orientation.w = 1.0
        area.scale.x, area.scale.y, area.scale.z = size
        area.color.r, area.color.g, area.color.b = (float(v) for v in zone['color'])
        area.color.a = 0.6
        text.pose.position.z += 0.03
        text.scale.z = 0.025
        text.color.r = text.color.g = text.color.b = text.color.a = 1.0
        out.markers += [area, text]
    return out


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Node('zone_marker_node')
    node.declare_parameter('cell_file', '')
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher = node.create_publisher(MarkerArray, ZONES_TOPIC, qos)
    publisher.publish(make_markers(load_cell(node.get_parameter('cell_file').value)))
    try:
        rclpy.spin(node)    # se mantiene activo para entregar los marcadores a quien llegue después
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
