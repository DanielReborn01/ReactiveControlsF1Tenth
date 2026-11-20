import rclpy
from rclpy.node import Node
import numpy as np
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped, AckermannDrive


class OppFollowTheGap(Node):
    def __init__(self):
        super().__init__('opp_gap_node')
        self.lidar_sub = self.create_subscription(LaserScan, 'opp_scan', self.lidar_callback, 10)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, 'opp_drive', 10)

        self.straight_speed = 1.8
        self.corner_speed = 1.2
        self.hairpin_speed = 0.8
        self.prev_speed = 2.0
        self.prev_steer = 0.0
        self.max_accel_step = 0.15
        self.max_decel_step = 0.30

    def lidar_callback(self, data):
        ranges = np.array(data.ranges, dtype=np.float32)
        ranges = np.nan_to_num(ranges, nan=0.0, posinf=10.0, neginf=0.0)
        ranges = np.clip(ranges, 0.0, 10.0)

        n = len(ranges)
        angles = data.angle_min + np.arange(n) * data.angle_increment
        front_mask = np.abs(angles) <= np.deg2rad(80.0)
        proc = np.where(front_mask, ranges, 0.0)

        valid = np.where(proc > 0.05)[0]
        if len(valid) > 0:
            min_idx = valid[np.argmin(proc[valid])]
            min_dist = proc[min_idx]
            bubble_r = 0.45
            d_angle = np.arctan2(bubble_r, max(min_dist, 0.2))
            idx_rad = int(d_angle / data.angle_increment)
            proc[max(0, min_idx - idx_rad):min(n, min_idx + idx_rad + 1)] = 0.0

        free = proc > 1.2
        padded = np.concatenate(([False], free, [False]))
        diffs = np.diff(padded.astype(int))
        starts = np.where(diffs == 1)[0]
        ends = np.where(diffs == -1)[0]

        if len(starts) == 0:
            best_idx = int(np.argmax(proc))
        else:
            lengths = ends - starts
            best = int(np.argmax(lengths))
            s, e = starts[best], ends[best]
            seg = proc[s:e]
            weights = seg ** 2
            best_idx = int(s + np.sum(np.arange(len(seg)) * weights) / (np.sum(weights) + 1e-6))

        raw_steer = float(angles[best_idx])
        steering_angle = float(np.clip(0.65 * raw_steer + 0.35 * self.prev_steer, -0.4189, 0.4189))
        self.prev_steer = steering_angle

        center_slice = ranges[n // 2 - 25:n // 2 + 25]
        front_dist = float(np.percentile(center_slice, 20))
        if front_dist > 6.5:
            dist_speed = self.straight_speed
        elif front_dist > 2.8:
            ratio = (front_dist - 2.8) / (6.5 - 2.8)
            dist_speed = self.corner_speed + (self.straight_speed - self.corner_speed) * ratio
        else:
            ratio = np.clip(front_dist / 2.8, 0.0, 1.0)
            dist_speed = self.hairpin_speed + (self.corner_speed - self.hairpin_speed) * (ratio ** 1.2)

        steer_ratio = min(abs(steering_angle) / 0.35, 1.0)
        steer_cap = self.straight_speed - (self.straight_speed - self.corner_speed) * steer_ratio
        target_speed = min(dist_speed, steer_cap)

        speed_diff = np.clip(target_speed - self.prev_speed, -self.max_decel_step, self.max_accel_step)
        speed = float(self.prev_speed + speed_diff)
        self.prev_speed = speed

        msg = AckermannDriveStamped()
        msg.drive = AckermannDrive()
        msg.drive.steering_angle = steering_angle
        msg.drive.speed = speed
        self.drive_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = OppFollowTheGap()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
