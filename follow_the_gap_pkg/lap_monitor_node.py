import sys
import time
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

BLACK_ON_LIGHT = '\033[30;47m'
BOLD = '\033[1m'
RESET = '\033[0m'

def fmt_time(sec):
    m = int(sec // 60)
    s = int(sec % 60)
    return f"{m:02d}:{s:02d}"

class LapMonitorNode(Node):
    def __init__(self):
        super().__init__('lap_monitor_node')
        self.declare_parameter('namespace', 'ego_racecar')
        self.declare_parameter('label', 'EGO')
        self.declare_parameter('target_laps', 10)
        self.declare_parameter('start_x', 0.0)
        self.declare_parameter('start_y', 0.0)

        self.ns = self.get_parameter('namespace').value
        self.label = self.get_parameter('label').value.upper()
        self.target_laps = int(self.get_parameter('target_laps').value)
        self.sx = float(self.get_parameter('start_x').value)
        self.sy = float(self.get_parameter('start_y').value)

        self.start_time = None
        self.lap_start = None
        self.speed = 0.0
        self.lap_times = []
        self.left_start_zone = False

        self.create_subscription(Odometry, f'/{self.ns}/odom', self.odom_cb, 10)
        self.create_timer(0.2, self.render)

    def odom_cb(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        self.speed = msg.twist.twist.linear.x

        if self.start_time is None and abs(self.speed) > 0.05:
            now = time.time()
            self.start_time = now
            self.lap_start = now

        if self.start_time is None:
            return

        dist = math.hypot(x - self.sx, y - self.sy)
        if dist > 4.0:
            self.left_start_zone = True
        elif dist < 1.8 and self.left_start_zone:
            now = time.time()
            if len(self.lap_times) < self.target_laps:
                self.lap_times.append(now - self.lap_start)
                self.lap_start = now
            self.left_start_zone = False

    def render(self):
        now = time.time()
        total = (now - self.start_time) if self.start_time else 0.0
        current = (now - self.lap_start) if (self.lap_start and len(self.lap_times) < self.target_laps) else 0.0
        completed = len(self.lap_times)
        active_lap = min(completed + 1, self.target_laps)

        lines = [
            f" {self.label:<8} {completed}/{self.target_laps} LAPS ",
            f" SPEED  {self.speed:5.2f} m/s   ",
            f" TOTAL  {fmt_time(total)}        ",
            f" LAP {active_lap:02d} {fmt_time(current)}        ",
        ]
        for i in range(0, self.target_laps, 2):
            c1 = f"L{i+1:02d} {fmt_time(self.lap_times[i])}" if i < completed else ""
            c2 = f"L{i+2:02d} {fmt_time(self.lap_times[i+1])}" if (i + 1) < completed else ""
            if c1 or c2:
                lines.append(f" {c1:<10} {c2:<9} ")

        sys.stdout.write('\033[2J\033[H')
        for idx, line in enumerate(lines):
            prefix = f"{BOLD}{BLACK_ON_LIGHT}" if idx == 0 else BLACK_ON_LIGHT
            sys.stdout.write(f"{prefix}{line:<22}{RESET}\n")
        sys.stdout.flush()

def main(args=None):
    rclpy.init(args=args)
    node = LapMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
