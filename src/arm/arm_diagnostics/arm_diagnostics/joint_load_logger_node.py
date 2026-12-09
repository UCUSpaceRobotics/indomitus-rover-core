"""Optional joint load logger: /joint_states -> one CSV file per run.

Launched inside the /arm namespace, so the relative ``joint_states`` topic is
``/arm/joint_states``. Only joints that report a load (finite ``effort``) are
logged, which leaves out the gripper fingers.
"""

import math
import os

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from arm_diagnostics.load_log import JointLoadLog

NAN = float('nan')


def default_log_dir():
    # /work is the repo root mounted into the dev container, so logs written
    # there land on the host. Anywhere else: a logs/ folder in the working dir.
    return '/work/logs' if os.path.isdir('/work') else 'logs'


class JointLoadLoggerNode(Node):

    def __init__(self):
        super().__init__('joint_load_logger_node')

        self.declare_parameter('topic', 'joint_states')
        self.declare_parameter('log_dir', '')
        self.declare_parameter('log_prefix', 'arm_log')

        topic = self.get_parameter('topic').value
        log_dir = self.get_parameter('log_dir').value or default_log_dir()

        self._log = JointLoadLog(
            directory=log_dir,
            prefix=self.get_parameter('log_prefix').value,
            on_error=lambda exc: self.get_logger().error(
                'Joint load log write failed, logging stopped: {}'.format(exc)),
        )

        self._sub = self.create_subscription(JointState, topic, self._on_joint_states, 100)
        self.get_logger().info(
            'Joint load logger writing to {} (watching {})'.format(self._log.path, topic))

    @staticmethod
    def _at(values, index):
        return values[index] if index < len(values) else NAN

    def _on_joint_states(self, msg):
        stamp = msg.header.stamp
        t = stamp.sec + stamp.nanosec * 1e-9
        if t == 0.0:
            t = self.get_clock().now().nanoseconds * 1e-9

        for i, name in enumerate(msg.name):
            effort = self._at(msg.effort, i)
            if math.isnan(effort):
                continue
            self._log.write(t, name, self._at(msg.position, i),
                            self._at(msg.velocity, i), effort)

    def destroy_node(self):
        self._log.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = JointLoadLoggerNode()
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
