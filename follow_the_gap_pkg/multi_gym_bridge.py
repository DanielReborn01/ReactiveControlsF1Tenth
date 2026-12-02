import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist, TransformStamped, Transform, Quaternion
from ackermann_msgs.msg import AckermannDriveStamped
from tf2_ros import TransformBroadcaster
import gym
import numpy as np
from transforms3d import euler

class MultiGymBridge(Node):
    def __init__(self):
        super().__init__('bridge')

        params = [
            'ego_namespace', 'ego_scan_topic', 'ego_odom_topic', 'ego_drive_topic',
            'opp_namespace', 'opp_scan_topic', 'opp_odom_topic', 'opp_drive_topic',
            'opp2_namespace', 'opp2_scan_topic', 'opp2_odom_topic', 'opp2_drive_topic',
            'opp3_namespace', 'opp3_scan_topic', 'opp3_odom_topic', 'opp3_drive_topic',
            'scan_distance_to_base_link', 'scan_fov', 'scan_beams',
            'map_path', 'map_img_ext', 'num_agent',
            'sx', 'sy', 'stheta',
            'sx1', 'sy1', 'stheta1',
            'sx2', 'sy2', 'stheta2',
            'sx3', 'sy3', 'stheta3',
            'kb_teleop'
        ]
        for p in params:
            self.declare_parameter(p)

        self.num_agents = int(self.get_parameter('num_agent').value)
        self.scan_dist = float(self.get_parameter('scan_distance_to_base_link').value)
        scan_fov = float(self.get_parameter('scan_fov').value)
        scan_beams = int(self.get_parameter('scan_beams').value)
        self.angle_min = -scan_fov / 2.0
        self.angle_max = scan_fov / 2.0
        self.angle_inc = scan_fov / scan_beams

        self.env = gym.make(
            'f110_gym:f110-v0',
            map=self.get_parameter('map_path').value,
            map_ext=self.get_parameter('map_img_ext').value,
            num_agents=self.num_agents,
            lidar_dist=self.scan_dist
        )

        # Poses iniciales (hasta 4 vehículos)
        all_poses = [
            [self.get_parameter('sx').value, self.get_parameter('sy').value, self.get_parameter('stheta').value],
            [self.get_parameter('sx1').value, self.get_parameter('sy1').value, self.get_parameter('stheta1').value],
            [self.get_parameter('sx2').value, self.get_parameter('sy2').value, self.get_parameter('stheta2').value],
            [self.get_parameter('sx3').value, self.get_parameter('sy3').value, self.get_parameter('stheta3').value],
        ]
        init_poses = np.array(all_poses[:self.num_agents], dtype=np.float64)
        self.obs, _, self.done, _ = self.env.reset(init_poses)

        self.namespaces = [
            self.get_parameter('ego_namespace').value,
            self.get_parameter('opp_namespace').value,
            self.get_parameter('opp2_namespace').value,
            self.get_parameter('opp3_namespace').value,
        ][:self.num_agents]

        scan_topics = [
            self.get_parameter('ego_scan_topic').value,
            self.get_parameter('opp_scan_topic').value,
            self.get_parameter('opp2_scan_topic').value,
            self.get_parameter('opp3_scan_topic').value,
        ][:self.num_agents]

        odom_topics = [
            f"{self.namespaces[0]}/{self.get_parameter('ego_odom_topic').value}",
            f"{self.namespaces[1]}/{self.get_parameter('opp_odom_topic').value}" if self.num_agents > 1 else '',
            f"{self.namespaces[2]}/{self.get_parameter('opp2_odom_topic').value}" if self.num_agents > 2 else '',
            f"{self.namespaces[3]}/{self.get_parameter('opp3_odom_topic').value}" if self.num_agents > 3 else '',
        ][:self.num_agents]

        drive_topics = [
            self.get_parameter('ego_drive_topic').value,
            self.get_parameter('opp_drive_topic').value,
            self.get_parameter('opp2_drive_topic').value,
            self.get_parameter('opp3_drive_topic').value,
        ][:self.num_agents]

        self.speeds = [0.0] * self.num_agents
        self.steers = [0.0] * self.num_agents
        self.drive_published = [False] * self.num_agents

        self.scan_pubs = [self.create_publisher(LaserScan, t, 10) for t in scan_topics]
        self.odom_pubs = [self.create_publisher(Odometry, t, 10) for t in odom_topics]
        self.br = TransformBroadcaster(self)

        for i, topic in enumerate(drive_topics):
            self.create_subscription(
                AckermannDriveStamped,
                topic,
                lambda msg, idx=i: self.drive_callback(msg, idx),
                10
            )

        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.reset_callback, 10)

        self.drive_timer = self.create_timer(0.01, self.drive_timer_callback)
        self.timer = self.create_timer(0.004, self.timer_callback)

    def drive_callback(self, msg, idx):
        self.speeds[idx] = msg.drive.speed
        self.steers[idx] = msg.drive.steering_angle
        self.drive_published[idx] = True

    def reset_callback(self, msg):
        rx = msg.pose.pose.position.x
        ry = msg.pose.pose.position.y
        rq = msg.pose.pose.orientation
        _, _, rtheta = euler.quat2euler([rq.w, rq.x, rq.y, rq.z], axes='sxyz')
        poses = np.array([
            [rx, ry, rtheta],
            [self.get_parameter('sx1').value, self.get_parameter('sy1').value, self.get_parameter('stheta1').value],
            [self.get_parameter('sx2').value, self.get_parameter('sy2').value, self.get_parameter('stheta2').value],
            [self.get_parameter('sx3').value, self.get_parameter('sy3').value, self.get_parameter('stheta3').value],
        ][:self.num_agents], dtype=np.float64)
        self.obs, _, self.done, _ = self.env.reset(poses)

    def drive_timer_callback(self):
        if any(self.drive_published):
            actions = np.array([[self.steers[i], self.speeds[i]] for i in range(self.num_agents)], dtype=np.float64)
            self.obs, _, self.done, _ = self.env.step(actions)

    def timer_callback(self):
        ts = self.get_clock().now().to_msg()
        for i in range(self.num_agents):
            ns = self.namespaces[i]
            x = float(self.obs['poses_x'][i])
            y = float(self.obs['poses_y'][i])
            theta = float(self.obs['poses_theta'][i])
            vx = float(self.obs['linear_vels_x'][i])
            vy = float(self.obs['linear_vels_y'][i])
            ang_vel = float(self.obs['ang_vels_z'][i])

            # LaserScan
            scan = LaserScan()
            scan.header.stamp = ts
            scan.header.frame_id = f'{ns}/laser'
            scan.angle_min = self.angle_min
            scan.angle_max = self.angle_max
            scan.angle_increment = self.angle_inc
            scan.range_min = 0.0
            scan.range_max = 30.0
            scan.ranges = list(self.obs['scans'][i])
            self.scan_pubs[i].publish(scan)

            # Odometry
            q = euler.euler2quat(0.0, 0.0, theta, axes='sxyz')
            quat = Quaternion(x=q[1], y=q[2], z=q[3], w=q[0])
            odom = Odometry()
            odom.header.stamp = ts
            odom.header.frame_id = 'map'
            odom.child_frame_id = f'{ns}/base_link'
            odom.pose.pose.position.x = x
            odom.pose.pose.position.y = y
            odom.pose.pose.orientation = quat
            odom.twist.twist.linear.x = vx
            odom.twist.twist.linear.y = vy
            odom.twist.twist.angular.z = ang_vel
            self.odom_pubs[i].publish(odom)

            # TF map -> base_link
            t = TransformStamped()
            t.header.stamp = ts
            t.header.frame_id = 'map'
            t.child_frame_id = f'{ns}/base_link'
            t.transform.translation.x = x
            t.transform.translation.y = y
            t.transform.rotation = quat
            self.br.sendTransform(t)

            # TF base_link -> laser
            tl = TransformStamped()
            tl.header.stamp = ts
            tl.header.frame_id = f'{ns}/base_link'
            tl.child_frame_id = f'{ns}/laser'
            tl.transform.translation.x = self.scan_dist
            tl.transform.rotation.w = 1.0
            self.br.sendTransform(tl)

            # TF ruedas delanteras
            for wheel in ['front_left_hinge', 'front_right_hinge']:
                tw = TransformStamped()
                tw.header.stamp = ts
                tw.header.frame_id = f'{ns}/{wheel}'
                tw.child_frame_id = f'{ns}/{wheel.replace("hinge", "wheel")}'
                wq = euler.euler2quat(0.0, 0.0, self.steers[i], axes='sxyz')
                tw.transform.rotation = Quaternion(x=wq[1], y=wq[2], z=wq[3], w=wq[0])
                self.br.sendTransform(tw)

def main(args=None):
    rclpy.init(args=args)
    node = MultiGymBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
