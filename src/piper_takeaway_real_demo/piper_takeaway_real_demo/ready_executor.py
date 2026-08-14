"""Call the physical takeaway execute service once on a fresh READY state."""

import argparse
import json
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger


class ReadyExecutor(Node):
    """Wait through one non-READY lifecycle, then execute exactly once."""

    def __init__(self):
        super().__init__('takeaway_execute_on_fresh_ready_once')
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.client = self.create_client(
            Trigger,
            '/piper_takeaway_real_demo/execute',
        )
        self.create_subscription(
            String,
            '/piper_takeaway_real_demo/status',
            self._on_status,
            qos,
        )
        self.observed_non_ready = False
        self.request_future = None
        self.last_state_detail = None

    def _on_status(self, message):
        try:
            payload = json.loads(message.data)
        except json.JSONDecodeError:
            return
        state = payload.get('state')
        detail = payload.get('detail')
        state_detail = (state, detail)
        if state_detail != self.last_state_detail:
            print(json.dumps({
                'state': state,
                'detail': detail,
                'stable_cycles': payload.get('stable_cycles'),
            }), flush=True)
            self.last_state_detail = state_detail

        if state != 'READY':
            self.observed_non_ready = True
            return
        if (
            not self.observed_non_ready
            or self.request_future is not None
            or not self.client.service_is_ready()
        ):
            return
        print(
            'Fresh READY observed; calling execute exactly once.',
            flush=True,
        )
        self.request_future = self.client.call_async(Trigger.Request())


def make_argument_parser():
    parser = argparse.ArgumentParser(
        description=(
            'Start this before the physical launch. It waits for a fresh '
            'non-READY -> READY transition and calls the guarded execute '
            'service exactly once.'
        )
    )
    parser.add_argument(
        '--timeout',
        type=float,
        default=300.0,
        help='Maximum seconds to wait for one fresh READY transition.',
    )
    return parser


def main(argv=None):
    parser = make_argument_parser()
    arguments, ros_arguments = parser.parse_known_args(argv)
    if not math.isfinite(arguments.timeout) or arguments.timeout <= 0.0:
        parser.error('--timeout must be finite and positive')

    rclpy.init(args=ros_arguments)
    node = ReadyExecutor()
    deadline = time.monotonic() + arguments.timeout
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            future = node.request_future
            if future is None or not future.done():
                continue
            response = future.result()
            result = {
                'execute_success': bool(response and response.success),
                'message': response.message if response else 'no response',
            }
            print(json.dumps(result), flush=True)
            return 0 if response and response.success else 1
        print('Timed out waiting for a fresh READY state.', flush=True)
        return 2
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
