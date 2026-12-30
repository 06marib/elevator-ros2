import math
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from elevator_interfaces.action import GoToFloor
from elevator_interfaces.msg import ElevatorState
from elevator_interfaces.srv import SetDoor


class ElevatorNode(Node):

    def __init__(self):
        super().__init__('elevator')

        self.declare_parameter('num_floors', 6)
        self.declare_parameter('speed', 1.0)
        self.declare_parameter('initial_floor', 0)

        self.num_floors = self.get_parameter('num_floors').value
        self.speed = self.get_parameter('speed').value
        initial_floor = self.get_parameter('initial_floor').value

        self.position = float(initial_floor)
        self.direction = 0
        self.moving = False
        self.door_open = False
        self.goal_active = False
        self.lock = threading.Lock()

        self.cb_group = ReentrantCallbackGroup()

        self.publisher_ = self.create_publisher(ElevatorState, '/elevator/state', 10)
        timer_period = 0.2  # seconds, 5 Hz
        self.timer = self.create_timer(
            timer_period, self.timer_callback, callback_group=self.cb_group)

        self.srv = self.create_service(
            SetDoor, '/elevator/set_door', self.set_door_callback,
            callback_group=self.cb_group)

        self._action_server = ActionServer(
            self,
            GoToFloor,
            '/elevator/go_to_floor',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.cb_group)

    def nearest_floor(self):
        return int(math.floor(self.position + 0.5))

    def get_state_msg(self):
        msg = ElevatorState()
        msg.current_floor = self.nearest_floor()
        msg.position = float(self.position)
        msg.direction = int(self.direction)
        msg.moving = bool(self.moving)
        msg.door_open = bool(self.door_open)
        return msg

    def timer_callback(self):
        with self.lock:
            msg = self.get_state_msg()
        self.publisher_.publish(msg)

    def set_door_callback(self, request, response):
        with self.lock:
            ocupado = self.moving or self.goal_active
            if request.open:
                if ocupado:
                    response.success = False
                    response.message = 'No se puede abrir la puerta: el ascensor se esta moviendo'
                    response.door_open = self.door_open
                    return response
                self.door_open = True
                response.success = True
                response.message = 'Puerta abierta'
                response.door_open = True
                return response

            self.door_open = False
            response.success = True
            response.message = 'Puerta cerrada'
            response.door_open = False
            return response

    def goal_callback(self, goal_request):
        target = goal_request.target_floor
        with self.lock:
            if target < 0 or target >= self.num_floors:
                self.get_logger().info('Goal rechazado: planta fuera de rango')
                return GoalResponse.REJECT
            if self.door_open:
                self.get_logger().info('Goal rechazado: la puerta esta abierta')
                return GoalResponse.REJECT
            if self.moving or self.goal_active:
                self.get_logger().info('Goal rechazado: ya hay un trayecto en curso')
                return GoalResponse.REJECT
            self.goal_active = True
            return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().info('Cancelacion recibida')
        return CancelResponse.ACCEPT

    def next_floor_in_direction(self):
        if self.direction > 0:
            floor = int(math.ceil(self.position - 1e-9))
        elif self.direction < 0:
            floor = int(math.floor(self.position + 1e-9))
        else:
            floor = self.nearest_floor()
        if floor < 0:
            floor = 0
        if floor >= self.num_floors:
            floor = self.num_floors - 1
        return floor

    def execute_callback(self, goal_handle):
        target = goal_handle.request.target_floor
        start_time = time.time()
        step_time = 0.1  # seconds

        with self.lock:
            start_position = self.position
            if target == self.nearest_floor() and abs(self.position - float(target)) < 1e-6:
                result = GoToFloor.Result()
                result.final_floor = self.nearest_floor()
                result.elapsed_time = time.time() - start_time
                result.floors_travelled = 0.0
                self.goal_active = False
                goal_handle.succeed()
                return result

            self.moving = True
            if target > self.position:
                self.direction = 1
            else:
                self.direction = -1

        cancelled = False
        feedback_msg = GoToFloor.Feedback()

        while rclpy.ok():
            if goal_handle.is_cancel_requested and not cancelled:
                cancelled = True
                with self.lock:
                    target = self.next_floor_in_direction()

            with self.lock:
                remaining = float(target) - self.position
                if abs(remaining) < 1e-6:
                    self.position = float(target)
                    self.moving = False
                    self.direction = 0
                    break

            # Primero se espera el paso de 0,1 s y despues se mueve la cabina
            time.sleep(step_time)

            with self.lock:
                remaining = float(target) - self.position
                step = self.speed * step_time
                if abs(remaining) <= step:
                    self.position = float(target)
                elif remaining > 0.0:
                    self.position = self.position + step
                    self.direction = 1
                else:
                    self.position = self.position - step
                    self.direction = -1

                feedback_msg.state = self.get_state_msg()
                feedback_msg.remaining = abs(float(target) - self.position)
                arrived = abs(float(target) - self.position) < 1e-6

            goal_handle.publish_feedback(feedback_msg)
            if arrived:
                break

        with self.lock:
            self.position = float(target)
            self.moving = False
            self.direction = 0
            self.goal_active = False
            result = GoToFloor.Result()
            result.final_floor = self.nearest_floor()
            result.elapsed_time = time.time() - start_time
            result.floors_travelled = abs(self.position - start_position)

        if cancelled:
            goal_handle.canceled()
        else:
            goal_handle.succeed()
        return result


def main(args=None):
    rclpy.init(args=args)

    elevator = ElevatorNode()
    executor = MultiThreadedExecutor()
    executor.add_node(elevator)

    try:
        executor.spin()
    finally:
        elevator.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
