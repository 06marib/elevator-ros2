#!/usr/bin/env python3
"""Nodo elevator: estado, publicacion periodica, puerta y accion de movimiento."""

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
    """Simula un ascensor de varias plantas con puerta y trayectos cancelables."""

    def __init__(self):
        super().__init__('elevator')

        self.declare_parameter('num_floors', 6)
        self.declare_parameter('speed', 1.0)
        self.declare_parameter('initial_floor', 0)

        self.num_floors = int(self.get_parameter('num_floors').value)
        self.speed = float(self.get_parameter('speed').value)
        initial_floor = int(self.get_parameter('initial_floor').value)

        if self.num_floors < 1:
            self.get_logger().warn('num_floors invalido; se usa 6')
            self.num_floors = 6
        if self.speed <= 0.0:
            self.get_logger().warn('speed invalida; se usa 1.0')
            self.speed = 1.0
        if initial_floor < 0 or initial_floor >= self.num_floors:
            self.get_logger().warn('initial_floor fuera de rango; se usa 0')
            initial_floor = 0

        self.position = float(initial_floor)
        self.direction = 0
        self.moving = False
        self.door_open = False
        self.goal_active = False
        self.lock = threading.Lock()

        self.cb_group = ReentrantCallbackGroup()
        self.publisher = self.create_publisher(ElevatorState, '/elevator/state', 10)
        self.timer = self.create_timer(
            0.2, self.publish_state, callback_group=self.cb_group)
        self.door_srv = self.create_service(
            SetDoor, '/elevator/set_door', self.handle_set_door,
            callback_group=self.cb_group)
        self.action_server = ActionServer(
            self,
            GoToFloor,
            '/elevator/go_to_floor',
            execute_callback=self.execute_go_to_floor,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.cb_group,
        )

        self.get_logger().info(
            f'Ascensor listo: plantas 0..{self.num_floors - 1}, '
            f'speed={self.speed}, initial_floor={initial_floor}')

    def nearest_floor(self):
        """Planta mas cercana. Evita el redondeo bancario de round()."""
        return int(math.floor(self.position + 0.5))

    def make_state_msg(self):
        msg = ElevatorState()
        msg.position = float(self.position)
        msg.current_floor = self.nearest_floor()
        msg.direction = int(self.direction)
        msg.moving = bool(self.moving)
        msg.door_open = bool(self.door_open)
        return msg

    def publish_state(self):
        with self.lock:
            self.publisher.publish(self.make_state_msg())

    def handle_set_door(self, request, response):
        with self.lock:
            ocupado = self.moving or self.goal_active
            if request.open:
                if ocupado:
                    response.success = False
                    response.message = (
                        'No se puede abrir la puerta mientras el ascensor se mueve')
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
        target = int(goal_request.target_floor)
        with self.lock:
            if target < 0 or target >= self.num_floors:
                self.get_logger().info(
                    f'Goal rechazado: planta {target} fuera de '
                    f'[0, {self.num_floors - 1}]')
                return GoalResponse.REJECT
            if self.door_open:
                self.get_logger().info('Goal rechazado: la puerta esta abierta')
                return GoalResponse.REJECT
            if self.moving or self.goal_active:
                self.get_logger().info(
                    'Goal rechazado: ya hay un trayecto en curso')
                return GoalResponse.REJECT
            self.goal_active = True
            return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().info('Cancelacion aceptada; se parara en la siguiente planta')
        return CancelResponse.ACCEPT

    def next_floor_in_direction(self, position, direction):
        """Siguiente planta en el sentido de la marcha. Si ya esta en una, esa."""
        if direction > 0:
            floor = int(math.ceil(position - 1e-9))
        elif direction < 0:
            floor = int(math.floor(position + 1e-9))
        else:
            floor = int(math.floor(position + 0.5))
        return max(0, min(self.num_floors - 1, floor))

    def execute_go_to_floor(self, goal_handle):
        requested = int(goal_handle.request.target_floor)
        start_time = time.monotonic()

        with self.lock:
            start_position = self.position
            current = self.nearest_floor()
            already_there = (
                requested == current and abs(self.position - float(requested)) < 1e-6)
            if already_there:
                result = GoToFloor.Result()
                result.final_floor = current
                result.elapsed_time = float(time.monotonic() - start_time)
                result.floors_travelled = 0.0
                self.moving = False
                self.direction = 0
                self.goal_active = False
                goal_handle.succeed()
                return result

            self.moving = True
            self.direction = 1 if requested > self.position else -1
            target = requested

        cancelled = False
        last_t = time.monotonic()
        result = GoToFloor.Result()

        try:
            while rclpy.ok():
                if goal_handle.is_cancel_requested and not cancelled:
                    cancelled = True
                    with self.lock:
                        target = self.next_floor_in_direction(
                            self.position, self.direction)

                now = time.monotonic()
                dt = max(0.0, now - last_t)
                last_t = now

                with self.lock:
                    remaining = float(target) - self.position
                    if abs(remaining) < 1e-3:
                        self.position = float(target)
                        self.moving = False
                        self.direction = 0
                        final_floor = self.nearest_floor()
                        floors_travelled = abs(self.position - start_position)
                        elapsed = time.monotonic() - start_time
                        result.final_floor = int(final_floor)
                        result.elapsed_time = float(elapsed)
                        result.floors_travelled = float(floors_travelled)
                        break

                    step = self.speed * dt
                    if step > 0.0:
                        if abs(remaining) <= step:
                            self.position = float(target)
                        else:
                            self.position += step if remaining > 0.0 else -step
                            self.direction = 1 if remaining > 0.0 else -1

                    feedback = GoToFloor.Feedback()
                    feedback.state = self.make_state_msg()
                    feedback.remaining = abs(float(target) - self.position)
                    goal_handle.publish_feedback(feedback)

                time.sleep(0.05)
        finally:
            with self.lock:
                self.moving = False
                self.direction = 0
                self.goal_active = False
                if abs(self.position - self.nearest_floor()) < 1e-3:
                    self.position = float(self.nearest_floor())

        if not rclpy.ok():
            goal_handle.abort()
            result.final_floor = self.nearest_floor()
            result.elapsed_time = float(time.monotonic() - start_time)
            result.floors_travelled = abs(self.position - start_position)
            return result

        if cancelled:
            goal_handle.canceled()
        else:
            goal_handle.succeed()
        return result


def main(args=None):
    rclpy.init(args=args)
    node = ElevatorNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
