from collections import deque

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger

from battery_monitor.logic import judge_state


class BatteryMonitor(Node):

    def __init__(self):
        super().__init__('battery_monitor')
        self.declare_parameter('low_threshold', 11.0)
        self.declare_parameter('critical_threshold', 10.5)
        self.declare_parameter('hysteresis', 0.2)
        self.declare_parameter('window', 5)

        self._samples = deque(maxlen=self.get_parameter('window').value)
        self._state = None

        state_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._avg_pub = self.create_publisher(Float32, '/battery/average', 10)
        self._state_pub = self.create_publisher(String, '/battery/state', state_qos)
        self.create_subscription(Float32, '/battery/voltage', self._on_voltage, 10)
        self.create_service(Trigger, '/battery/reset', self._on_reset)
        self.add_on_set_parameters_callback(self._on_params)
        self.add_post_set_parameters_callback(self._after_params)

    def _on_params(self, params):
        new = {
            'low_threshold': self.get_parameter('low_threshold').value,
            'critical_threshold': self.get_parameter('critical_threshold').value,
            'hysteresis': self.get_parameter('hysteresis').value,
            'window': self.get_parameter('window').value,
        }
        for p in params:
            if p.name in new:
                new[p.name] = p.value
        try:
            if new['critical_threshold'] >= new['low_threshold']:
                return SetParametersResult(
                    successful=False,
                    reason='critical_threshold must be less than low_threshold')
            if new['window'] < 1:
                return SetParametersResult(successful=False, reason='window must be >= 1')
        except TypeError:
            return SetParametersResult(successful=False, reason='invalid parameter type')
        return SetParametersResult(successful=True)

    def _after_params(self, params):
        window = self.get_parameter('window').value
        if window != self._samples.maxlen:
            self._samples = deque(self._samples, maxlen=window)

    def _on_voltage(self, msg):
        self._samples.append(float(msg.data))
        avg = sum(self._samples) / len(self._samples)
        self._avg_pub.publish(Float32(data=avg))

        new_state = judge_state(
            self._state,
            avg,
            self.get_parameter('low_threshold').value,
            self.get_parameter('critical_threshold').value,
            self.get_parameter('hysteresis').value,
        )
        if new_state != self._state:
            self._state = new_state
            self._state_pub.publish(String(data=new_state))

    def _on_reset(self, request, response):
        self._samples.clear()
        self._state = None
        response.success = True
        response.message = 'reset'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = BatteryMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
