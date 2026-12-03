#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
import time
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped

class FollowTheGap(Node):
    def __init__(self):
        super().__init__('follow_the_gap_node')
        
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/ego_racecar/odom', self.odom_callback, 10)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        
        self.CAR_WIDTH = 0.74           # Margen lateral amplio para rodear bordes
        self.DISPARITY_THRESHOLD = 0.30 # Detecta cualquier salto de distancia
        self.PREPROC_MAX_DIST = 4.0     # Alcance máximo del LiDAR
        
        self.MAX_STEER_ANGLE = 0.4189
        self.MIN_SPEED = 1.2
        self.MAX_SPEED = 5.0
        
        self.lap_count = 0
        self.last_lap_time = time.time()
        self.is_near_start = True
        self.START_LINE_RADIUS = 2.0
        self.start_x = None
        self.start_y = None

    def odom_callback(self, odom_msg):
        x = odom_msg.pose.pose.position.x
        y = odom_msg.pose.pose.position.y
        
        if self.start_x is None and self.start_y is None:
            self.start_x = x
            self.start_y = y
            return
            
        dist_to_start = np.hypot(x - self.start_x, y - self.start_y)
        current_time = time.time()
        
        if dist_to_start < self.START_LINE_RADIUS:
            if not self.is_near_start and (current_time - self.last_lap_time) > 10.0:
                self.lap_count += 1
                lap_duration = current_time - self.last_lap_time
                self.get_logger().info(f"--- LAP {self.lap_count} COMPLETED --- Lap Time: {lap_duration:.2f} s")
                self.last_lap_time = current_time
                self.is_near_start = True
        else:
            self.is_near_start = False

    def preprocess_lidar(self, ranges, angle_min, angle_increment):
        proc_ranges = np.array(ranges, dtype=np.float32)
        
        fov_rad = np.radians(85.0)
        start_idx = max(0, int((-fov_rad - angle_min) / angle_increment))
        end_idx = min(len(proc_ranges), int((fov_rad - angle_min) / angle_increment))
        
        proc_ranges = proc_ranges[start_idx:end_idx]
        proc_ranges = np.nan_to_num(proc_ranges, nan=0.0, posinf=self.PREPROC_MAX_DIST, neginf=0.0)
        proc_ranges = np.clip(proc_ranges, 0.0, self.PREPROC_MAX_DIST)
        
        return proc_ranges, start_idx

    def extend_disparities(self, ranges, angle_increment):
        extended = np.copy(ranges)
        diffs = np.abs(np.diff(ranges))
        disparity_indices = np.where(diffs > self.DISPARITY_THRESHOLD)[0]
        
        for idx in disparity_indices:
            if ranges[idx] < ranges[idx + 1]:
                near_idx = idx
                near_dist = ranges[idx]
                direction = 1
            else:
                near_idx = idx + 1
                near_dist = ranges[idx + 1]
                direction = -1
                
            if near_dist <= 0.05:
                continue
                
            arc_angle = np.arctan2(self.CAR_WIDTH / 2.0, near_dist)
            num_beams = int(np.ceil(arc_angle / angle_increment))
            
            for step in range(1, num_beams + 1):
                target = near_idx + (direction * step)
                if 0 <= target < len(extended):
                    extended[target] = min(extended[target], near_dist)
                    
        return extended

    def find_max_gap(self, free_space_ranges):
        # Umbral dinámico: solo considera libres los rayos cercanos a la máxima apertura visible
        max_visible = np.max(free_space_ranges)
        dynamic_threshold = max(0.85, max_visible * 0.78)
        
        masked = free_space_ranges >= dynamic_threshold
        gap_starts = np.where(np.diff(np.pad(masked.astype(int), (1, 1))) == 1)[0]
        gap_ends = np.where(np.diff(np.pad(masked.astype(int), (1, 1))) == -1)[0]
        
        if len(gap_starts) == 0:
            max_idx = np.argmax(free_space_ranges)
            return max_idx, max_idx
        
        gap_lengths = gap_ends - gap_starts
        best_gap_idx = np.argmax(gap_lengths)
        
        return gap_starts[best_gap_idx], gap_ends[best_gap_idx] - 1

    def scan_callback(self, scan_msg):
        proc_ranges, offset_idx = self.preprocess_lidar(
            scan_msg.ranges, scan_msg.angle_min, scan_msg.angle_increment
        )
        
        proc_ranges = self.extend_disparities(proc_ranges, scan_msg.angle_increment)
        
        gap_start, gap_end = self.find_max_gap(proc_ranges)
        best_idx_relative = (gap_start + gap_end) // 2
        best_idx_global = offset_idx + best_idx_relative
        
        steering_angle = scan_msg.angle_min + (best_idx_global * scan_msg.angle_increment)
        steering_angle = np.clip(steering_angle, -self.MAX_STEER_ANGLE, self.MAX_STEER_ANGLE)
        
        mid = len(proc_ranges) // 2
        front_cone = proc_ranges[max(0, mid - 25):min(len(proc_ranges), mid + 25)]
        front_dist = np.min(front_cone)
        dist_factor = np.clip(front_dist / 2.8, 0.25, 1.0)
        steer_factor = 1.0 - (abs(steering_angle) / self.MAX_STEER_ANGLE)**1.5
        
        speed = self.MAX_SPEED * steer_factor * dist_factor
        speed = max(self.MIN_SPEED, speed)
        
        drive_msg = AckermannDriveStamped()
        drive_msg.header.stamp = self.get_clock().now().to_msg()
        drive_msg.drive.steering_angle = float(steering_angle)
        drive_msg.drive.speed = float(speed)
        self.drive_pub.publish(drive_msg)

def main(args=None):
    rclpy.init(args=args)
    node = FollowTheGap()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
