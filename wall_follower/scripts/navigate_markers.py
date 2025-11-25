#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import csv
import math
import os

class MarkerNavigator(Node):
    def __init__(self):
        super().__init__('marker_navigator')
        
        # Declare parameters
        self.declare_parameter('csv_file', os.path.expanduser('~/turtlebot3_ws/src/wall_follower/marker_positions.csv'))
        self.declare_parameter('marker_order', [])  # Empty = visit all in sequence
        
        # Get parameters
        self.csv_file = self.get_parameter('csv_file').value
        marker_order = self.get_parameter('marker_order').value
        
        # Initialize Nav2 navigator
        self.navigator = BasicNavigator()
        
        # Load markers from CSV
        self.markers = self.load_markers_from_csv()
        
        if not self.markers:
            self.get_logger().error('No markers loaded from CSV!')
            return
        
        self.get_logger().info(f'Loaded {len(self.markers)} markers from {self.csv_file}')
        
        # Wait for Nav2 to be ready
        self.get_logger().info('Waiting for Nav2 to become active...')
        self.navigator.waitUntilNav2Active()
        self.get_logger().info('Nav2 is active!')
        
        # Determine navigation order
        if marker_order:
            self.navigation_order = marker_order
        else:
            self.navigation_order = list(range(len(self.markers)))
        
        self.get_logger().info(f'Will navigate to markers in order: {self.navigation_order}')
        
        # Start navigation
        self.navigate_to_all_markers()
    
    def load_markers_from_csv(self):
        """Load marker positions from CSV file"""
        markers = []
        
        if not os.path.exists(self.csv_file):
            self.get_logger().error(f'CSV file not found: {self.csv_file}')
            return markers
        
        try:
            with open(self.csv_file, 'r') as f:
                reader = csv.DictReader(f)
                for row in reader:
                    marker = {
                        'id': int(row['marker_id']),
                        'x': float(row['x']),
                        'y': float(row['y'])
                    }
                    markers.append(marker)
                    self.get_logger().info(f"  Marker {marker['id']}: ({marker['x']:.2f}, {marker['y']:.2f})")
        except Exception as e:
            self.get_logger().error(f'Error reading CSV: {e}')
        
        return markers
    
    def create_pose_stamped(self, x, y):
        """Create a PoseStamped message for navigation"""
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.navigator.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0
        
        # Default orientation (robot can face any direction)
        pose.pose.orientation.w = 1.0
        
        return pose
    
    def navigate_to_all_markers(self):
        """Navigate to all markers in specified order"""
        
        for idx in self.navigation_order:
            if idx >= len(self.markers):
                self.get_logger().warn(f'Marker index {idx} out of range, skipping')
                continue
            
            marker = self.markers[idx]
            self.get_logger().info(f'\\n=== Navigating to Marker {marker["id"]} ===')
            self.get_logger().info(f'Position: ({marker["x"]:.2f}, {marker["y"]:.2f})')
            
            # Create goal pose
            goal_pose = self.create_pose_stamped(marker['x'], marker['y'])
            
            # Send navigation goal
            self.navigator.goToPose(goal_pose)
            
            # Wait for navigation to complete
            i = 0
            while not self.navigator.isTaskComplete():
                i += 1
                feedback = self.navigator.getFeedback()
                if feedback and i % 10 == 0:
                    distance = feedback.distance_remaining
                    self.get_logger().info(f'Distance remaining: {distance:.2f}m')
                
                rclpy.spin_once(self, timeout_sec=0.1)
            
            # Check result
            result = self.navigator.getResult()
            if result == TaskResult.SUCCEEDED:
                self.get_logger().info(f'✓ Successfully reached Marker {marker["id"]}!')
            elif result == TaskResult.CANCELED:
                self.get_logger().warn('Navigation was canceled')
                break
            elif result == TaskResult.FAILED:
                self.get_logger().error(f'✗ Failed to reach Marker {marker["id"]}')
            
            # Pause briefly at each marker
            self.get_logger().info('Pausing for 2 seconds...')
            import time
            time.sleep(2)
        
        self.get_logger().info('\\n=== Navigation Complete ===')
        self.get_logger().info(f'Visited {len(self.navigation_order)} markers')

def main(args=None):
    rclpy.init(args=args)
    
    navigator = MarkerNavigator()
    
    # Keep node alive
    try:
        rclpy.spin(navigator)
    except KeyboardInterrupt:
        pass
    
    navigator.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()