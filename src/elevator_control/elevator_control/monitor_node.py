#!/usr/bin/env python3
"""Nodo elevator_monitor: estadisticas a partir del topic de estado."""

import rclpy
from rclpy.node import Node

from elevator_interfaces.msg import ElevatorState
from elevator_interfaces.srv import GetStats


class MonitorNode(Node):
    """Escucha /elevator/state y ofrece /elevator/get_stats."""

    def __init__(self):
        super().__init__('elevator_monitor')
        self.messages_received = 0
        self.trips = 0
        self.most_visited_floor = -1
        self.max_stops = 0
        self.stop_counts = {}
        self.prev_moving = None

        self.subscription = self.create_subscription(
            ElevatorState, '/elevator/state', self.on_state, 10)
        self.stats_srv = self.create_service(
            GetStats, '/elevator/get_stats', self.handle_get_stats)

        self.get_logger().info('Monitor del ascensor en marcha')

    def on_state(self, msg):
        self.messages_received += 1
        if self.prev_moving is True and msg.moving is False:
            self.trips += 1
            floor = int(msg.current_floor)
            self.stop_counts[floor] = self.stop_counts.get(floor, 0) + 1
            # En empate se queda la planta que llego antes al maximo.
            if self.stop_counts[floor] > self.max_stops:
                self.max_stops = self.stop_counts[floor]
                self.most_visited_floor = floor
        self.prev_moving = bool(msg.moving)

    def handle_get_stats(self, request, response):
        response.messages_received = int(self.messages_received)
        response.trips = int(self.trips)
        response.most_visited_floor = int(self.most_visited_floor)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = MonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
