#!/usr/bin/env python3
"""Cliente de la accion /elevator/go_to_floor."""

import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.node import Node

from elevator_interfaces.action import GoToFloor


def parse_args(argv):
    """Lee planta y, si existe, el retardo de cancelacion. Ignora --ros-args."""
    args = []
    skip_next = False
    for item in argv[1:]:
        if skip_next:
            skip_next = False
            continue
        if item == '--ros-args':
            break
        if item.startswith('-'):
            continue
        args.append(item)

    if not args:
        return None, None, 'Falta la planta de destino'
    try:
        target = int(args[0])
    except ValueError:
        return None, None, f'Planta invalida: {args[0]}'

    cancel_after = None
    if len(args) >= 2:
        try:
            cancel_after = float(args[1])
        except ValueError:
            return None, None, f'Tiempo de cancelacion invalido: {args[1]}'
        if cancel_after < 0.0:
            return None, None, 'El tiempo de cancelacion no puede ser negativo'
    return target, cancel_after, None


def status_name(status):
    mapping = {
        GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
        GoalStatus.STATUS_CANCELED: 'CANCELED',
        GoalStatus.STATUS_ABORTED: 'ABORTED',
        GoalStatus.STATUS_UNKNOWN: 'ABORTED',
    }
    return mapping.get(status, 'ABORTED')


class CallElevator(Node):
    def __init__(self):
        super().__init__('call_elevator')
        self._client = ActionClient(self, GoToFloor, '/elevator/go_to_floor')

    def feedback_cb(self, feedback_msg):
        fb = feedback_msg.feedback
        print(
            f'FEEDBACK posicion={fb.state.position:.2f} '
            f'planta={fb.state.current_floor} '
            f'restante={fb.remaining:.2f}',
            flush=True)

    def print_rejected(self, motivo):
        print(f'RECHAZADO {motivo}', flush=True)
        print('RESULTADO: REJECTED planta=-1 tiempo=0.0', flush=True)

    def run(self, target_floor, cancel_after):
        if not self._client.wait_for_server(timeout_sec=5.0):
            self.print_rejected('el servidor de la accion no responde')
            return

        goal = GoToFloor.Goal()
        goal.target_floor = int(target_floor)
        send_future = self._client.send_goal_async(
            goal, feedback_callback=self.feedback_cb)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=5.0)

        if not send_future.done() or send_future.result() is None:
            self.print_rejected('el servidor de la accion no responde')
            return

        goal_handle = send_future.result()
        if not goal_handle.accepted:
            self.print_rejected(f'goal a la planta {target_floor} no aceptado')
            return

        print(f'ACEPTADO planta de destino {target_floor}', flush=True)

        result_future = goal_handle.get_result_async()
        start = time.monotonic()
        cancel_sent = False

        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            if (cancel_after is not None and not cancel_sent
                    and (time.monotonic() - start) >= cancel_after):
                cancel_sent = True
                print('CANCELANDO se pide detener el trayecto', flush=True)
                cancel_future = goal_handle.cancel_goal_async()
                rclpy.spin_until_future_complete(
                    self, cancel_future, timeout_sec=2.0)
                cancel_response = cancel_future.result()
                if (cancel_response is not None
                        and len(cancel_response.goals_canceling) > 0):
                    print('CANCELACION ACEPTADA el servidor detendra la cabina',
                          flush=True)
                else:
                    print('CANCELACION RECHAZADA el servidor no cancelo el goal',
                          flush=True)

        if not result_future.done():
            rclpy.spin_until_future_complete(self, result_future, timeout_sec=30.0)

        if not result_future.done() or result_future.result() is None:
            print('RESULTADO: ABORTED planta=-1 tiempo=0.0', flush=True)
            return

        wrapped = result_future.result()
        result = wrapped.result
        estado = status_name(wrapped.status)
        print(
            f'RESULTADO: {estado} planta={int(result.final_floor)} '
            f'tiempo={float(result.elapsed_time):.1f}',
            flush=True)


def main(args=None):
    target, cancel_after, error = parse_args(sys.argv)
    rclpy.init(args=args)
    node = CallElevator()
    try:
        if error is not None:
            node.print_rejected(error)
        else:
            node.run(target, cancel_after)
    except KeyboardInterrupt:
        print('RESULTADO: ABORTED planta=-1 tiempo=0.0', flush=True)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
