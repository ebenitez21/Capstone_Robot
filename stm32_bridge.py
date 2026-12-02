#!/usr/bin/env python3
import time
import threading
import serial
import serial.tools.list_ports
import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, Float32
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory

JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
LIMITS = [
    (-3.1416, 3.1416),
    (-1.2217, 2.6180),
    (-1.6406, 1.7453),
    (-3.1416, 3.1416),
    (-3.1416, 0.0000),
    (-3.1416, 3.1416),
]

def find_stm32_port():
    for port in serial.tools.list_ports.comports():
        desc = (port.description or "").lower()
        if any(k in desc for k in ["stm", "maple", "ch340", "cp210", "usb serial", "acm"]):
            return port.device
    return "/dev/ttyACM0"

class STM32Bridge(Node):
    def __init__(self):
        super().__init__("stm32_hardware_bridge")
        self.declare_parameter("port", find_stm32_port())
        self.declare_parameter("baud", 115200)

        port = self.get_parameter("port").value
        baud = self.get_parameter("baud").value

        self.target = [0.0] * 6
        self.actual = [0.0] * 6
        self.speed_scale = 0.25
        self.send_zero = False
        self.send_speed = True
        self.lock = threading.Lock()
        self.ser = None

        try:
            self.ser = serial.Serial(port, baud, timeout=0.05)
            time.sleep(1.5)
            self.get_logger().info(f"Connected to STM32 on {port} @ {baud} baud")
        except Exception as e:
            self.get_logger().warn(f"STM32 not plugged in ({port}): {e} — running in dry-run loopback mode")

        self.js_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.traj_sub = self.create_subscription(
            JointTrajectory, "/arm_controller/joint_trajectory", self.traj_cb, 10
        )
        self.zero_sub = self.create_subscription(
            Empty, "/stm32/calibrate_zero", self.zero_cb, 10
        )
        self.speed_sub = self.create_subscription(
            Float32, "/stm32/speed_scale", self.speed_cb, 10
        )
        self.create_timer(0.02, self.io_loop)

    def zero_cb(self, _msg: Empty):
        with self.lock:
            self.target = [0.0] * 6
            self.actual = [0.0] * 6
            self.send_zero = True
        self.get_logger().info("Calibrated current physical pose as 0.00 rad (ZERO sent to STM32)")

    def speed_cb(self, msg: Float32):
        val = max(0.10, min(1.00, float(msg.data)))
        with self.lock:
            self.speed_scale = val
            self.send_speed = True
        self.get_logger().info(f"Speed scale updated to {int(round(val * 100))}%")

    def traj_cb(self, msg: JointTrajectory):
        if not msg.points:
            return
        pt = msg.points[-1]
        with self.lock:
            for name, pos in zip(msg.joint_names, pt.positions):
                if name in JOINTS:
                    idx = JOINTS.index(name)
                    lo, hi = LIMITS[idx]
                    self.target[idx] = max(lo, min(hi, float(pos)))

    def io_loop(self):
        with self.lock:
            cmd = list(self.target)
            spd = self.speed_scale
            do_zero = self.send_zero
            do_speed = self.send_speed
            self.send_zero = False
            self.send_speed = False

        packets = []
        if do_zero:
            packets.append("ZERO\n")
        else:
            if do_speed:
                packets.append(f"SPD {spd:.2f}\n")
            packets.append("CMD " + " ".join(f"{v:.5f}" for v in cmd) + "\n")

        if self.ser and self.ser.is_open:
            try:
                for pkt in packets:
                    self.ser.write(pkt.encode("ascii"))
                while self.ser.in_waiting:
                    raw = self.ser.readline().decode("ascii", errors="ignore").strip()
                    if raw.startswith("POS "):
                        parts = raw.split()[1:]
                        if len(parts) == 6:
                            with self.lock:
                                self.actual = [float(x) for x in parts]
            except Exception as e:
                self.get_logger().error(f"Serial I/O error: {e}")
        else:
            with self.lock:
                alpha = 0.08 + 0.42 * spd
                self.actual = [
                    a + (t - a) * alpha for a, t in zip(self.actual, cmd)
                ]

        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = JOINTS
        with self.lock:
            js.position = list(self.actual)
        self.js_pub.publish(js)

def main():
    rclpy.init()
    node = STM32Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.ser and node.ser.is_open:
            node.ser.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
