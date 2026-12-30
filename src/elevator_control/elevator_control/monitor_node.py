import rclpy
from rclpy.node import Node

from elevator_interfaces.msg import ElevatorState
from elevator_interfaces.srv import GetStats


class ElevatorMonitor(Node):

    def __init__(self):
        super().__init__('elevator_monitor')
        self.subscription = self.create_subscription(
            ElevatorState,
            '/elevator/state',
            self.listener_callback,
            10)
        self.subscription  # prevent unused variable warning

        self.srv = self.create_service(
            GetStats, '/elevator/get_stats', self.get_stats_callback)

        self.messages_received = 0
        self.trips = 0
        self.most_visited_floor = -1
        self.max_stops = 0
        self.stop_counts = {}
        self.prev_moving = None

    def listener_callback(self, msg):
        self.messages_received += 1

        if self.prev_moving is True and msg.moving is False:
            self.trips += 1
            floor = msg.current_floor
            if floor not in self.stop_counts:
                self.stop_counts[floor] = 0
            self.stop_counts[floor] += 1
            # En empate se queda la planta que llego antes al maximo
            if self.stop_counts[floor] > self.max_stops:
                self.max_stops = self.stop_counts[floor]
                self.most_visited_floor = floor

        self.prev_moving = msg.moving

    def get_stats_callback(self, request, response):
        response.messages_received = self.messages_received
        response.trips = self.trips
        response.most_visited_floor = self.most_visited_floor
        return response


def main(args=None):
    rclpy.init(args=args)

    elevator_monitor = ElevatorMonitor()

    rclpy.spin(elevator_monitor)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    elevator_monitor.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
