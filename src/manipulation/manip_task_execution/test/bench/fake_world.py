#!/usr/bin/env python3
"""Mundo falso da bancada do pick/place (2026-12-02, limpeza do manip_task_execution).

Publica a 20 Hz, com carimbo ATUAL (o pick/place recusa TF velha), as tags e os
containers que os cenarios do bench_client usam, todos em base_footprint:
  tag_5 / tag_6  mesa comum (Mesa10) a ~0,50 m da base
  tag_9          prateleira (MesaSh), alcancavel pela IK propria (forward, free)
  ct_azul        container azul na mesa
Posicoes conferidas com custom_ik_check (frame do braco: frente = +y).
So' publica TF: nao move nada. Uso: python3 fake_world.py
"""
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

# frame -> (x, y, z) em base_footprint (frente = +x)
OBJETOS = {
    'tag_5': (0.517, 0.00, 0.142),
    'tag_6': (0.497, -0.05, 0.142),
    'tag_9': (0.597, 0.00, 0.299),
    'ct_azul': (0.50, 0.08, 0.12),
}


class FakeWorld(Node):

    def __init__(self):
        super().__init__('bench_fake_world')
        self._br = TransformBroadcaster(self)
        self.create_timer(0.05, self._tick)

    def _tick(self):
        agora = self.get_clock().now().to_msg()
        msgs = []
        for frame, (x, y, z) in OBJETOS.items():
            t = TransformStamped()
            t.header.stamp = agora
            t.header.frame_id = 'base_footprint'
            t.child_frame_id = frame
            t.transform.translation.x = x
            t.transform.translation.y = y
            t.transform.translation.z = z
            t.transform.rotation.w = 1.0
            msgs.append(t)
        self._br.sendTransform(msgs)


def main():
    rclpy.init()
    node = FakeWorld()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
