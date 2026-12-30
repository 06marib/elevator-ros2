import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.node import Node

from elevator_interfaces.action import GoToFloor


class CallElevator(Node):

    def __init__(self):
        super().__init__('call_elevator')
        self._action_client = ActionClient(self, GoToFloor, '/elevator/go_to_floor')
        self.goal_handle = None
        self.target_floor = 0
        self.cancel_after = None
        self.cancel_sent = False
        self.start_time = None
        self.finished = False

    def send_goal(self, target_floor, cancel_after):
        self.target_floor = target_floor
        self.cancel_after = cancel_after
        goal_msg = GoToFloor.Goal()
        goal_msg.target_floor = target_floor

        if not self._action_client.wait_for_server(timeout_sec=5.0):
            print('RECHAZADO el servidor de la accion no responde')
            print('RESULTADO: REJECTED planta=-1 tiempo=0.0')
            self.finished = True
            return

        self._send_goal_future = self._action_client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback)
        self._send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            print('RECHAZADO el goal no ha sido aceptado')
            print('RESULTADO: REJECTED planta=-1 tiempo=0.0')
            self.finished = True
            return

        print('ACEPTADO planta de destino %d' % self.target_floor)
        self.goal_handle = goal_handle
        self.start_time = time.time()
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

        if self.cancel_after is not None:
            self.timer = self.create_timer(0.1, self.cancel_timer_callback)

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        print('FEEDBACK posicion=%.2f planta=%d restante=%.2f' % (
            feedback.state.position,
            feedback.state.current_floor,
            feedback.remaining))

    def cancel_timer_callback(self):
        if self.finished or self.cancel_sent or self.start_time is None:
            return
        if (time.time() - self.start_time) >= self.cancel_after:
            self.cancel_sent = True
            print('CANCELANDO se pide detener el trayecto')
            self._cancel_future = self.goal_handle.cancel_goal_async()
            self._cancel_future.add_done_callback(self.cancel_response_callback)

    def cancel_response_callback(self, future):
        cancel_response = future.result()
        if len(cancel_response.goals_canceling) > 0:
            print('CANCELACION ACEPTADA el servidor detendra la cabina')
        else:
            print('CANCELACION RECHAZADA el servidor no cancelo el goal')

    def get_result_callback(self, future):
        status = future.result().status
        result = future.result().result

        if status == GoalStatus.STATUS_SUCCEEDED:
            estado = 'SUCCEEDED'
        elif status == GoalStatus.STATUS_CANCELED:
            estado = 'CANCELED'
        else:
            estado = 'ABORTED'

        print('RESULTADO: %s planta=%d tiempo=%.1f' % (
            estado, result.final_floor, result.elapsed_time))
        self.finished = True


def main(args=None):
    rclpy.init(args=args)

    if len(sys.argv) < 2:
        print('RECHAZADO falta la planta de destino')
        print('RESULTADO: REJECTED planta=-1 tiempo=0.0')
        rclpy.shutdown()
        return

    target_floor = int(sys.argv[1])
    cancel_after = None
    if len(sys.argv) > 2:
        cancel_after = float(sys.argv[2])

    call_elevator = CallElevator()
    call_elevator.send_goal(target_floor, cancel_after)

    while rclpy.ok() and not call_elevator.finished:
        rclpy.spin_once(call_elevator, timeout_sec=0.1)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    call_elevator.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
