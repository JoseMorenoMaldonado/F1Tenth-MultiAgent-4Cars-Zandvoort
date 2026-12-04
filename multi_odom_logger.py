import os
import csv
import math
import time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped

AGENTS = [
    ('ego', 'ego_racecar', '/ego_racecar/odom', '/ego_racecar/path'),
    ('opp1', 'opp_racecar', '/opp_racecar/odom', '/opp_racecar/path'),
    ('opp2', 'opp2_racecar', '/opp2_racecar/odom', '/opp2_racecar/path'),
    ('opp3', 'opp3_racecar', '/opp3_racecar/odom', '/opp3_racecar/path'),
]


class MultiOdomLogger(Node):
    def __init__(self):
        super().__init__('multi_odom_logger')
        self.start_time = time.time()
        self.csv_path = os.path.expanduser(
            '~/sim_ws/src/F1Tenth-MultiAgent-4Cars-Zandvoort/media/telemetria_4_vehiculos.csv'
        )
        os.makedirs(os.path.dirname(self.csv_path), exist_ok=True)
        self.csv_file = open(self.csv_path, 'w', newline='')
        self.writer = csv.writer(self.csv_file)
        self.writer.writerow([
            'tiempo_s', 'agente', 'x_m', 'y_m', 'theta_rad',
            'vel_x_ms', 'vel_ang_rads', 'distancia_acum_m',
            'vueltas', 'ultimo_tiempo_vuelta_s', 'dist_a_ego_m'
        ])

        self.state = {}
        self.path_pubs = {}
        self.paths = {}

        for key, ns, odom_topic, path_topic in AGENTS:
            self.state[key] = {
                'ns': ns,
                'x': 0.0, 'y': 0.0, 'theta': 0.0,
                'vx': 0.0, 'wz': 0.0,
                'prev_x': None, 'prev_y': None,
                'start_x': None, 'start_y': None,
                'dist': 0.0,
                'laps': 0,
                'lap_start_t': self.start_time,
                'last_lap_t': 0.0,
                'left_start_zone': False,
                'ready': False,
            }
            path_msg = Path()
            path_msg.header.frame_id = 'map'
            self.paths[key] = path_msg
            self.path_pubs[key] = self.create_publisher(Path, path_topic, 10)
            self.create_subscription(
                Odometry, odom_topic,
                lambda msg, k=key: self.odom_cb(msg, k), 10
            )

        self.log_timer = self.create_timer(0.1, self.record_step)
        self.print_timer = self.create_timer(2.0, self.print_summary)
        self.get_logger().info(f'Odometría multi-agente activa (4 vehículos). CSV: {self.csv_path}')

    def odom_cb(self, msg: Odometry, key: str):
        st = self.state[key]
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        theta = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

        if not st['ready']:
            st['start_x'], st['start_y'] = x, y
            st['prev_x'], st['prev_y'] = x, y
            st['ready'] = True
        else:
            step_d = math.hypot(x - st['prev_x'], y - st['prev_y'])
            st['dist'] += step_d
            st['prev_x'], st['prev_y'] = x, y

            d_start = math.hypot(x - st['start_x'], y - st['start_y'])
            if d_start > 8.0:
                st['left_start_zone'] = True
            elif st['left_start_zone'] and d_start < 2.2:
                now = time.time()
                st['laps'] += 1
                st['last_lap_t'] = now - st['lap_start_t']
                st['lap_start_t'] = now
                st['left_start_zone'] = False
                self.get_logger().info(
                    f"[{st['ns']}] Vuelta {st['laps']} completada en {st['last_lap_t']:.2f} s"
                )

        st['x'], st['y'], st['theta'] = x, y, theta
        st['vx'] = msg.twist.twist.linear.x
        st['wz'] = msg.twist.twist.angular.z

    def record_step(self):
        now = time.time() - self.start_time
        ego = self.state['ego']
        stamp = self.get_clock().now().to_msg()

        for key, _, _, _ in AGENTS:
            st = self.state[key]
            if not st['ready']:
                continue
            dist_ego = math.hypot(st['x'] - ego['x'], st['y'] - ego['y']) if ego['ready'] else 0.0
            self.writer.writerow([
                round(now, 3), st['ns'],
                round(st['x'], 3), round(st['y'], 3), round(st['theta'], 4),
                round(st['vx'], 3), round(st['wz'], 3), round(st['dist'], 2),
                st['laps'], round(st['last_lap_t'], 2), round(dist_ego, 2)
            ])

            ps = PoseStamped()
            ps.header.stamp = stamp
            ps.header.frame_id = 'map'
            ps.pose.position.x = st['x']
            ps.pose.position.y = st['y']
            self.paths[key].header.stamp = stamp
            self.paths[key].poses.append(ps)
            if len(self.paths[key].poses) > 1500:
                self.paths[key].poses.pop(0)
            self.path_pubs[key].publish(self.paths[key])

    def print_summary(self):
        lines = []
        ego = self.state['ego']
        for key, _, _, _ in AGENTS:
            st = self.state[key]
            if not st['ready']:
                continue
            d_ego = math.hypot(st['x'] - ego['x'], st['y'] - ego['y']) if key != 'ego' and ego['ready'] else 0.0
            extra = f" | dist_ego={d_ego:.1f}m" if key != 'ego' else ""
            lines.append(
                f"{st['ns']:12s}: pos=({st['x']:6.2f},{st['y']:6.2f}) v={st['vx']:4.2f}m/s laps={st['laps']}{extra}"
            )
        if lines:
            self.get_logger().info("\n" + "\n".join(lines))

    def destroy_node(self):
        self.csv_file.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MultiOdomLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()import os
import csv
import math
import time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped

AGENTS = [
    ('ego', 'ego_racecar', '/ego_racecar/odom', '/ego_racecar/path'),
    ('opp1', 'opp_racecar', '/opp_racecar/odom', '/opp_racecar/path'),
    ('opp2', 'opp2_racecar', '/opp2_racecar/odom', '/opp2_racecar/path'),
    ('opp3', 'opp3_racecar', '/opp3_racecar/odom', '/opp3_racecar/path'),
]


class MultiOdomLogger(Node):
    def __init__(self):
        super().__init__('multi_odom_logger')
        self.start_time = time.time()
        self.csv_path = os.path.expanduser(
            '~/sim_ws/src/F1Tenth-MultiAgent-4Cars-Zandvoort/media/telemetria_4_vehiculos.csv'
        )
        os.makedirs(os.path.dirname(self.csv_path), exist_ok=True)
        self.csv_file = open(self.csv_path, 'w', newline='')
        self.writer = csv.writer(self.csv_file)
        self.writer.writerow([
            'tiempo_s', 'agente', 'x_m', 'y_m', 'theta_rad',
            'vel_x_ms', 'vel_ang_rads', 'distancia_acum_m',
            'vueltas', 'ultimo_tiempo_vuelta_s', 'dist_a_ego_m'
        ])

        self.state = {}
        self.path_pubs = {}
        self.paths = {}

        for key, ns, odom_topic, path_topic in AGENTS:
            self.state[key] = {
                'ns': ns,
                'x': 0.0, 'y': 0.0, 'theta': 0.0,
                'vx': 0.0, 'wz': 0.0,
                'prev_x': None, 'prev_y': None,
                'start_x': None, 'start_y': None,
                'dist': 0.0,
                'laps': 0,
                'lap_start_t': self.start_time,
                'last_lap_t': 0.0,
                'left_start_zone': False,
                'ready': False,
            }
            path_msg = Path()
            path_msg.header.frame_id = 'map'
            self.paths[key] = path_msg
            self.path_pubs[key] = self.create_publisher(Path, path_topic, 10)
            self.create_subscription(
                Odometry, odom_topic,
                lambda msg, k=key: self.odom_cb(msg, k), 10
            )

        self.log_timer = self.create_timer(0.1, self.record_step)
        self.print_timer = self.create_timer(2.0, self.print_summary)
        self.get_logger().info(f'Odometría multi-agente activa (4 vehículos). CSV: {self.csv_path}')

    def odom_cb(self, msg: Odometry, key: str):
        st = self.state[key]
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        theta = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

        if not st['ready']:
            st['start_x'], st['start_y'] = x, y
            st['prev_x'], st['prev_y'] = x, y
            st['ready'] = True
        else:
            step_d = math.hypot(x - st['prev_x'], y - st['prev_y'])
            st['dist'] += step_d
            st['prev_x'], st['prev_y'] = x, y

            d_start = math.hypot(x - st['start_x'], y - st['start_y'])
            if d_start > 8.0:
                st['left_start_zone'] = True
            elif st['left_start_zone'] and d_start < 2.2:
                now = time.time()
                st['laps'] += 1
                st['last_lap_t'] = now - st['lap_start_t']
                st['lap_start_t'] = now
                st['left_start_zone'] = False
                self.get_logger().info(
                    f"[{st['ns']}] Vuelta {st['laps']} completada en {st['last_lap_t']:.2f} s"
                )

        st['x'], st['y'], st['theta'] = x, y, theta
        st['vx'] = msg.twist.twist.linear.x
        st['wz'] = msg.twist.twist.angular.z

    def record_step(self):
        now = time.time() - self.start_time
        ego = self.state['ego']
        stamp = self.get_clock().now().to_msg()

        for key, _, _, _ in AGENTS:
            st = self.state[key]
            if not st['ready']:
                continue
            dist_ego = math.hypot(st['x'] - ego['x'], st['y'] - ego['y']) if ego['ready'] else 0.0
            self.writer.writerow([
                round(now, 3), st['ns'],
                round(st['x'], 3), round(st['y'], 3), round(st['theta'], 4),
                round(st['vx'], 3), round(st['wz'], 3), round(st['dist'], 2),
                st['laps'], round(st['last_lap_t'], 2), round(dist_ego, 2)
            ])

            ps = PoseStamped()
            ps.header.stamp = stamp
            ps.header.frame_id = 'map'
            ps.pose.position.x = st['x']
            ps.pose.position.y = st['y']
            self.paths[key].header.stamp = stamp
            self.paths[key].poses.append(ps)
            if len(self.paths[key].poses) > 1500:
                self.paths[key].poses.pop(0)
            self.path_pubs[key].publish(self.paths[key])

    def print_summary(self):
        lines = []
        ego = self.state['ego']
        for key, _, _, _ in AGENTS:
            st = self.state[key]
            if not st['ready']:
                continue
            d_ego = math.hypot(st['x'] - ego['x'], st['y'] - ego['y']) if key != 'ego' and ego['ready'] else 0.0
            extra = f" | dist_ego={d_ego:.1f}m" if key != 'ego' else ""
            lines.append(
                f"{st['ns']:12s}: pos=({st['x']:6.2f},{st['y']:6.2f}) v={st['vx']:4.2f}m/s laps={st['laps']}{extra}"
            )
        if lines:
            self.get_logger().info("\n" + "\n".join(lines))

    def destroy_node(self):
        self.csv_file.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MultiOdomLogger()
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