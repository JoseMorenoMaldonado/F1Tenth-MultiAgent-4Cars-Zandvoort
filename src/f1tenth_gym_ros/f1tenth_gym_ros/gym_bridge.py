import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist, TransformStamped
from ackermann_msgs.msg import AckermannDriveStamped
from tf2_ros import TransformBroadcaster
import gym
import numpy as np
from transforms3d import euler


class GymBridge(Node):
    def __init__(self):
        super().__init__('gym_bridge')
        params = [
            ('ego_namespace', 'ego_racecar'), ('ego_odom_topic', 'odom'),
            ('ego_opp_odom_topic', 'opp_odom'), ('ego_scan_topic', 'scan'),
            ('ego_drive_topic', 'drive'),
            ('opp_namespace', 'opp_racecar'), ('opp_odom_topic', 'odom'),
            ('opp_ego_odom_topic', 'opp_odom'), ('opp_scan_topic', 'opp_scan'),
            ('opp_drive_topic', 'opp_drive'),
            ('opp2_namespace', 'opp2_racecar'), ('opp2_odom_topic', 'odom'),
            ('opp2_scan_topic', 'opp2_scan'), ('opp2_drive_topic', 'opp2_drive'),
            ('opp3_namespace', 'opp3_racecar'), ('opp3_odom_topic', 'odom'),
            ('opp3_scan_topic', 'opp3_scan'), ('opp3_drive_topic', 'opp3_drive'),
            ('scan_distance_to_base_link', 0.0), ('scan_fov', 4.7), ('scan_beams', 1080),
            ('map_path', '/home/jose/sim_ws/src/F1Tenth-MultiAgent-4Cars-Zandvoort/src/f1tenth_gym_ros/maps/Zandvoort_obs_map'),
            ('map_img_ext', '.png'), ('num_agent', 4),
            ('sx', -4.77), ('sy', -13.33), ('stheta', 1.2435),
            ('sx1', -3.10), ('sy1', -8.40), ('stheta1', 1.2435),
            ('sx2', -1.43), ('sy2', -3.48), ('stheta2', 1.2435),
            ('sx3', 0.24), ('sy3', 1.45), ('stheta3', 1.2435),
            ('kb_teleop', True)
        ]
        for name, default in params:
            self.declare_parameter(name, default)

        self.num_agents = self.get_parameter('num_agent').value or 4
        map_path = self.get_parameter('map_path').value or '/home/jose/sim_ws/src/F1Tenth-MultiAgent-4Cars-Zandvoort/src/f1tenth_gym_ros/maps/Zandvoort_obs_map'
        map_img_ext = self.get_parameter('map_img_ext').value or '.png'
        scan_fov = self.get_parameter('scan_fov').value or 4.7
        scan_beams = self.get_parameter('scan_beams').value or 1080

        self.angle_min = -scan_fov / 2.
        self.angle_max = scan_fov / 2.
        self.angle_inc = scan_fov / scan_beams
        self.scan_distance_to_base_link = self.get_parameter('scan_distance_to_base_link').value

        self.env = gym.make('f110_gym:f110-v0', map=map_path, map_ext=map_img_ext,
                            num_agents=self.num_agents, timestep=0.01)

        self.namespaces = [self.get_parameter('ego_namespace').value or 'ego_racecar']
        self.scan_topics = [self.get_parameter('ego_scan_topic').value or 'scan']
        self.odom_topics = [self.namespaces[0] + '/' + (self.get_parameter('ego_odom_topic').value or 'odom')]
        self.drive_topics = [self.get_parameter('ego_drive_topic').value or 'drive']
        init_poses = [[
            self.get_parameter('sx').value,
            self.get_parameter('sy').value,
            self.get_parameter('stheta').value or 1.2435
        ]]

        opp_defs = [
            ('opp', '1', -3.17, -7.57),
            ('opp2', '2', -2.40, -3.64),
            ('opp3', '3', -1.62, 0.28)
        ]
        for idx in range(1, self.num_agents):
            prefix, s_idx, def_x, def_y = opp_defs[idx - 1]
            ns = self.get_parameter(f'{prefix}_namespace').value or f'{prefix}_racecar'
            self.namespaces.append(ns)
            self.scan_topics.append(self.get_parameter(f'{prefix}_scan_topic').value or f'{prefix}_scan')
            self.odom_topics.append(ns + '/' + (self.get_parameter(f'{prefix}_odom_topic').value or 'odom'))
            self.drive_topics.append(self.get_parameter(f'{prefix}_drive_topic').value or f'{prefix}_drive')
            init_poses.append([
                self.get_parameter(f'sx{s_idx}').value or def_x,
                self.get_parameter(f'sy{s_idx}').value or def_y,
                self.get_parameter(f'stheta{s_idx}').value or 1.2435
            ])

        self.poses = [list(p) for p in init_poses]
        self.speeds = [[0.0, 0.0, 0.0] for _ in range(self.num_agents)]
        self.req_speeds = [0.0] * self.num_agents
        self.steers = [0.0] * self.num_agents
        self.drive_published = [False] * self.num_agents

        self.obs, _, self.done, _ = self.env.reset(np.array(init_poses))
        self.scans = [list(self.obs['scans'][i]) for i in range(self.num_agents)]

        self.drive_timer = self.create_timer(0.01, self.drive_timer_callback)
        self.timer = self.create_timer(0.004, self.timer_callback)
        self.br = TransformBroadcaster(self)

        self.scan_pubs = [self.create_publisher(LaserScan, t, 10) for t in self.scan_topics]
        self.odom_pubs = [self.create_publisher(Odometry, t, 10) for t in self.odom_topics]
        self.drive_subs = [
            self.create_subscription(AckermannDriveStamped, t, lambda msg, i=idx: self.drive_cb(msg, i), 10)
            for idx, t in enumerate(self.drive_topics)
        ]

        if self.num_agents >= 2:
            self.ego_opp_odom_pub = self.create_publisher(Odometry, self.namespaces[0] + '/opp_odom', 10)
            self.opp_ego_odom_pub = self.create_publisher(Odometry, self.namespaces[1] + '/opp_odom', 10)

        self.ego_reset_sub = self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.ego_reset_callback, 10)
        if self.get_parameter('kb_teleop').value:
            self.teleop_sub = self.create_subscription(Twist, '/cmd_vel', self.teleop_callback, 10)

    def drive_cb(self, msg, idx):
        self.req_speeds[idx] = msg.drive.speed
        self.steers[idx] = msg.drive.steering_angle
        self.drive_published[idx] = True

    def ego_reset_callback(self, pose_msg):
        rx = pose_msg.pose.pose.position.x
        ry = pose_msg.pose.pose.position.y
        q = pose_msg.pose.pose.orientation
        _, _, rtheta = euler.quat2euler([q.w, q.x, q.y, q.z], axes='sxyz')
        new_poses = [[rx, ry, rtheta]] + [list(self.poses[i]) for i in range(1, self.num_agents)]
        self.obs, _, self.done, _ = self.env.reset(np.array(new_poses))

    def teleop_callback(self, twist_msg):
        self.drive_published[0] = True
        self.req_speeds[0] = twist_msg.linear.x
        self.steers[0] = 0.3 if twist_msg.angular.z > 0.0 else (-0.3 if twist_msg.angular.z < 0.0 else 0.0)

    def drive_timer_callback(self):
        if self.drive_published[0]:
            actions = np.array([[self.steers[i], self.req_speeds[i]] for i in range(self.num_agents)])
            self.obs, _, self.done, _ = self.env.step(actions)
        self._update_sim_state()

    def _update_sim_state(self):
        for i in range(self.num_agents):
            self.scans[i] = list(self.obs['scans'][i])
            self.poses[i] = [self.obs['poses_x'][i], self.obs['poses_y'][i], self.obs['poses_theta'][i]]
            self.speeds[i] = [self.obs['linear_vels_x'][i], self.obs['linear_vels_y'][i], self.obs['ang_vels_z'][i]]

    def timer_callback(self):
        ts = self.get_clock().now().to_msg()
        odoms = []
        for i in range(self.num_agents):
            ns = self.namespaces[i]
            scan = LaserScan()
            scan.header.stamp = ts
            scan.header.frame_id = ns + '/laser'
            scan.angle_min = self.angle_min
            scan.angle_max = self.angle_max
            scan.angle_increment = self.angle_inc
            scan.range_min = 0.
            scan.range_max = 30.
            scan.ranges = self.scans[i]
            self.scan_pubs[i].publish(scan)

            odom = Odometry()
            odom.header.stamp = ts
            odom.header.frame_id = 'map'
            odom.child_frame_id = ns + '/base_link'
            odom.pose.pose.position.x = self.poses[i][0]
            odom.pose.pose.position.y = self.poses[i][1]
            quat = euler.euler2quat(0., 0., self.poses[i][2], axes='sxyz')
            odom.pose.pose.orientation.x = quat[1]
            odom.pose.pose.orientation.y = quat[2]
            odom.pose.pose.orientation.z = quat[3]
            odom.pose.pose.orientation.w = quat[0]
            odom.twist.twist.linear.x = self.speeds[i][0]
            odom.twist.twist.linear.y = self.speeds[i][1]
            odom.twist.twist.angular.z = self.speeds[i][2]
            self.odom_pubs[i].publish(odom)
            odoms.append(odom)

            t_base = TransformStamped()
            t_base.header.stamp = ts
            t_base.header.frame_id = 'map'
            t_base.child_frame_id = ns + '/base_link'
            t_base.transform.translation.x = self.poses[i][0]
            t_base.transform.translation.y = self.poses[i][1]
            t_base.transform.rotation = odom.pose.pose.orientation
            self.br.sendTransform(t_base)

            t_laser = TransformStamped()
            t_laser.header.stamp = ts
            t_laser.header.frame_id = ns + '/base_link'
            t_laser.child_frame_id = ns + '/laser'
            t_laser.transform.translation.x = self.scan_distance_to_base_link
            t_laser.transform.rotation.w = 1.0
            self.br.sendTransform(t_laser)

            w_ts = TransformStamped()
            w_quat = euler.euler2quat(0., 0., self.steers[i], axes='sxyz')
            w_ts.transform.rotation.x = w_quat[1]
            w_ts.transform.rotation.y = w_quat[2]
            w_ts.transform.rotation.z = w_quat[3]
            w_ts.transform.rotation.w = w_quat[0]
            w_ts.header.stamp = ts
            for side in ('front_left', 'front_right'):
                w_ts.header.frame_id = f'{ns}/{side}_hinge'
                w_ts.child_frame_id = f'{ns}/{side}_wheel'
                self.br.sendTransform(w_ts)

        if self.num_agents >= 2:
            self.opp_ego_odom_pub.publish(odoms[0])
            self.ego_opp_odom_pub.publish(odoms[1])


def main(args=None):
    rclpy.init(args=args)
    gym_bridge = GymBridge()
    rclpy.spin(gym_bridge)


if __name__ == '__main__':
    main()