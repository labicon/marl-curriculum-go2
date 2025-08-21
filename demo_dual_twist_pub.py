import threading
import sys

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

class DemoDualTwistPublisher(Node):
    def __init__(self):
        super().__init__('demo_dual_twist_publisher')

        # publish rate
        self.declare_parameter('rate_hz', 40)

        self.declare_parameter('vx_mag', 0.4)   
        self.declare_parameter('vy_mag', 0.4)   
        self.declare_parameter('wz_mag', 0.4)   
        # topics
        self.declare_parameter('topic1', '/cmd_vel')
        self.declare_parameter('topic2', '/cmd_vel_milou')

        rate_hz = int(self.get_parameter('rate_hz').value)
        self.vx_mag = float(self.get_parameter('vx_mag').value)
        self.vy_mag = float(self.get_parameter('vy_mag').value)
        self.wz_mag = float(self.get_parameter('wz_mag').value)

        topic1 = self.get_parameter('topic1').get_parameter_value().string_value
        topic2 = self.get_parameter('topic2').get_parameter_value().string_value

        self.pub1 = self.create_publisher(Twist, topic1, 10)
        self.pub2 = self.create_publisher(Twist, topic2, 10)

        # current command (shared with input thread)
        self._lock = threading.Lock()
        self._vx = 0.0
        self._vy = 0.0
        self._wz = 0.0
        self._running = True

        # timer loop
        self.timer = self.create_timer(1.0 / max(rate_hz, 1), self._tick)

        # start input thread
        self._thread = threading.Thread(target=self._input_loop, daemon=True)
        self._thread.start()

        self.get_logger().info(
            f'Publishing to "{topic1}" and "{topic2}" at {rate_hz} Hz\n'
            f"Commands: s=straight, b=back, l=left, r=right, z=stop, q=quit\n"
            f"(vx_mag={self.vx_mag}, vy_mag={self.vy_mag}, wz_mag={self.wz_mag})"
        )

    def _set_motion(self, vx, vy, wz, label):
        with self._lock:
            self._vx, self._vy, self._wz = float(vx), float(vy), float(wz)
        self.get_logger().info(f"Command: {label} -> vx={vx:.3f}, vy={vy:.3f}, wz={wz:.3f}")

    def _input_loop(self):
        prompt = "[s]traight, [b]ack, [l]eft, [r]ight, [z]ero stop, [q]uit > "
        while self._running:
            try:
                sys.stdout.write(prompt)
                sys.stdout.flush()
                line = sys.stdin.readline()
                if not line:  # EOF
                    break
                key = line.strip().lower()

                if key == 's':
                    self._set_motion(+self.vx_mag, 0.0, 0.0, "straight")
                elif key == 'b':
                    self._set_motion(-self.vx_mag, 0.0, 0.0, "back")
                elif key == 'l':
                    self._set_motion(0.0, +self.vy_mag, 0.0, "left")
                elif key == 'r':
                    self._set_motion(0.0, -self.vy_mag, 0.0, "right")
                elif key == 'z':
                    self._set_motion(0.0, 0.0, 0.0, "stop")
                elif key == 'q':
                    self.get_logger().info("Quit requested.")
                    self._running = False
                    # trigger shutdown from ROS thread
                    rclpy.shutdown()
                else:
                    self.get_logger().warn("Unknown key. Use s/b/l/r/z/q.")
            except Exception as e:
                self.get_logger().error(f"input loop error: {e}")
                break

    def _tick(self):
        # publish last commanded twist
        with self._lock:
            vx, vy, wz = self._vx, self._vy, self._wz
        msg = Twist()
        msg.linear.x = vx
        msg.linear.y = vy
        msg.angular.z = wz
        self.pub1.publish(msg)
        self.pub2.publish(msg)

def main():
    rclpy.init()
    node = DemoDualTwistPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node._running = False
    node.destroy_node()
    # rclpy.shutdown() may already be called from input thread; safe to call again
    try:
        rclpy.shutdown()
    except Exception:
        pass
