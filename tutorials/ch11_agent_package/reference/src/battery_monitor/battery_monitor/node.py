"""배터리 전압을 감시해 상태를 발행하는 노드."""
from battery_monitor.logic import MovingAverage, next_state
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger

STATE_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)


class BatteryMonitor(Node):

    def __init__(self):
        super().__init__('battery_monitor')
        self.declare_parameter('low_threshold', 11.0)
        self.declare_parameter('critical_threshold', 10.5)
        self.declare_parameter('hysteresis', 0.2)
        self.declare_parameter('window', 5)
        self.avg = MovingAverage(self.p('window'))
        self.state = None
        self.add_on_set_parameters_callback(self.validate)
        self.add_post_set_parameters_callback(self.applied)
        self.pub_avg = self.create_publisher(Float32, '/battery/average', 10)
        self.pub_state = self.create_publisher(String, '/battery/state', STATE_QOS)
        self.create_subscription(Float32, '/battery/voltage', self.on_voltage, 10)
        self.create_service(Trigger, '/battery/reset', self.on_reset)

    def p(self, name):
        return self.get_parameter(name).value

    def validate(self, params):
        new = {n: self.p(n) for n in ('low_threshold', 'critical_threshold', 'window')}
        new.update({q.name: q.value for q in params if q.name in new})
        if not new['critical_threshold'] < new['low_threshold']:
            return SetParametersResult(successful=False,
                                       reason='critical_threshold < low_threshold 이어야 합니다')
        if new['window'] < 1:
            return SetParametersResult(successful=False, reason='window는 1 이상이어야 합니다')
        return SetParametersResult(successful=True)

    def applied(self, params):
        if any(q.name == 'window' for q in params):
            self.avg.resize(self.p('window'))

    def on_voltage(self, msg):
        v = self.avg.add(msg.data)
        self.pub_avg.publish(Float32(data=v))
        state = next_state(self.state, v, self.p('low_threshold'),
                           self.p('critical_threshold'), self.p('hysteresis'))
        if state != self.state:
            self.get_logger().info(f'{self.state} → {state} (평균 {v:.2f} V)')
            self.state = state
            self.pub_state.publish(String(data=state))

    def on_reset(self, request, response):
        self.avg.clear()
        self.state = None
        response.success = True
        response.message = 'reset'
        return response


def main():
    rclpy.init()
    node = BatteryMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
