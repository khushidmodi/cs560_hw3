import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
import math
import random # For the unstuck logic

class HospitalExplorer(Node):
  def __init__(self):
      super().__init__('hospital_explorer')
    
      self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
      self.lidar_sub = self.create_subscription(LaserScan, '/base_scan', self.sensor_callback, 10)
      self.odom_sub = self.create_subscription(Odometry, '/ground_truth', self.odom_callback, 10)
      self.timer = self.create_timer(0.1, self.main_loop)

      self.robot_state = "WAITING_FOR_ODOM"
      self.state_timer_end = 0.0 # Timer for timed states
      self.turn_direction = 1.0 # To store which way to turn
      
      self.unstuck_sub_state = "START" 
    
      # Sensor data
      self.narrow_front_dist = 999.0
      self.wide_front_dist = 999.0
      self.left_dist = 999.0
      self.right_dist = 999.0
    
      self.steering_left_dist = 999.0
      self.steering_right_dist = 999.0
      
      self.shoulder_left_dist = 999.0
      self.shoulder_right_dist = 999.0
    
      # --- FIX: Time variables to be driven by odom ---
      self.start_time_sec = 0.0
      self.current_time_sec = 0.0
      self.TIME_LIMIT_SEC = 300.0 # 5 minutes

      # Using your fine-tuned thresholds
      self.DANGER_THRESHOLD = 0.7
      self.SAFE_THRESHOLD = 0.9
      self.SHOULDER_THRESHOLD = 0.22
      # --- NEW: Tunnel detection threshold ---
      self.TUNNEL_THRESHOLD = 0.8
      self.TUNNEL_SAFE = 3.0 
    
      self.MAX_SPEED = 0.4 # POSITIVE for forward
      self.STEERING_GAIN = 0.4
    
      self.start_pos = None
      self.current_pos = None
      self.current_euclidean_distance = 0.0
      
      self.stuck_check_timer = 0.0
      self.stuck_check_position = None
      self.STUCK_TIME_THRESHOLD = 5.0 # (seconds)
      self.STUCK_DIST_THRESHOLD = 0.2 # (meters)

  def sensor_callback(self, msg):
      # Using 135-degree front orientation
      narrow_rays = msg.ranges[130:140]
      self.narrow_front_dist = min([r for r in narrow_rays if r > 0.1] or [999.0])
    
      wide_rays = msg.ranges[120:150]
      self.wide_front_dist = min([r for r in wide_rays if r > 0.1] or [999.0])
    
      steering_left_rays = msg.ranges[160:170]
      self.steering_left_dist = min([r for r in steering_left_rays if r > 0.1] or [999.0])
    
      steering_right_rays = msg.ranges[100:110]
      self.steering_right_dist = min([r for r in steering_right_rays if r > 0.1] or [999.0])
    
      shoulder_left_rays = msg.ranges[190:210]
      self.shoulder_left_dist = min([r for r in shoulder_left_rays if r > 0.1] or [999.0])
      
      shoulder_right_rays = msg.ranges[60:80]
      self.shoulder_right_dist = min([r for r in shoulder_right_rays if r > 0.1] or [999.0])
    
      # These are now used for tunnel detection
      left_rays = msg.ranges[230:269]
      self.left_dist = min([r for r in left_rays if r > 0.1] or [999.0])
    
      right_rays = msg.ranges[0:40]
      self.right_dist = min([r for r in right_rays if r > 0.1] or [999.0])
          
  def odom_callback(self, msg):
      self.current_pos = msg.pose.pose.position
      
      # --- FIX: Get current time from the odom message header ---
      self.current_time_sec = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9

      if self.start_pos is None:
          self.start_pos = msg.pose.pose.position
          # --- FIX: Set start time from this first message ---
          self.start_time_sec = self.current_time_sec
          self.stuck_check_position = self.current_pos 
          self.robot_state = "GO_STRAIGHT"
    
      dx = self.current_pos.x - self.start_pos.x
      dy = self.current_pos.y - self.start_pos.y
      self.current_euclidean_distance = math.sqrt(dx*dx + dy*dy)
          
  def main_loop(self):
      if self.robot_state == "WAITING_FOR_ODOM":
          return

      # --- FIX: Calculate elapsed time using odom-based time ---
      elapsed_time = self.current_time_sec - self.start_time_sec
    
      self.get_logger().info(
          f'State: {self.robot_state} | Time: {elapsed_time:.0f}s | '
          f'Dist: {self.current_euclidean_distance:.2f}m | '
          f'F: {self.narrow_front_dist:.2f} | L: {self.left_dist:.2f} R: {self.right_dist:.2f}'
      )
    
      msg = Twist()
    
      if elapsed_time >= self.TIME_LIMIT_SEC:
          self.robot_state = "STOP"

      # Stuck Detector Logic
      if self.robot_state not in ["UNSTUCK", "BACKING_UP"]:
          if elapsed_time > self.stuck_check_timer + self.STUCK_TIME_THRESHOLD:
              dist_moved = math.sqrt(
                  (self.current_pos.x - self.stuck_check_position.x)**2 +
                  (self.current_pos.y - self.stuck_check_position.y)**2
              )
              
              if dist_moved < self.STUCK_DIST_THRESHOLD:
                  self.get_logger().warn("STUCK DETECTED! Triggering unstuck maneuver.")
                  self.robot_state = "UNSTUCK"
                  self.unstuck_sub_state = "START" # Start the jiggle sequence
              
              self.stuck_check_timer = elapsed_time
              self.stuck_check_position = self.current_pos

      # --- Main State Machine ---
      if self.robot_state == "GO_STRAIGHT":
          # --- NEW: Check for TUNNEL state first ---
          if (self.narrow_front_dist < self.TUNNEL_THRESHOLD and
              self.left_dist < self.TUNNEL_THRESHOLD and
              self.right_dist < self.TUNNEL_THRESHOLD):
              
              self.get_logger().warn("TUNNEL DETECTED! Reversing straight back.")
              self.robot_state = "TUNNEL"
          
          # Check for normal obstacles
          elif (self.narrow_front_dist < self.DANGER_THRESHOLD or 
                self.shoulder_left_dist < self.SHOULDER_THRESHOLD or 
                self.shoulder_right_dist < self.SHOULDER_THRESHOLD):
              
              self.robot_state = "BACKING_UP"
              self.state_timer_end = elapsed_time + 0.6 # Your 0.6s backup
              
              if (self.left_dist + self.steering_left_dist) > (self.right_dist + self.steering_right_dist):
                  self.turn_direction = 0.8 # Turn left
              else:
                  self.turn_direction = -0.8 # Turn right
          
          else:
              msg.linear.x = self.MAX_SPEED # +0.4
              error = self.steering_left_dist - self.steering_right_dist
              msg.angular.z = error * self.STEERING_GAIN
              
              if msg.angular.z > 0.7: msg.angular.z = 0.7
              if msg.angular.z < -0.7: msg.angular.z = -0.7

      # --- NEW: TUNNEL state logic ---
      elif self.robot_state == "TUNNEL":
          # Back up until the front is clear
          if self.left_dist > self.TUNNEL_THRESHOLD or self.right_dist > self.TUNNEL_THRESHOLD :
              # Front is clear, now transition to a turn
              self.get_logger().info("Tunnel clear, now turning away.")
              self.robot_state = "BACKING_UP"
              self.state_timer_end = elapsed_time + 1.0 # 1 second turn
              self.turn_direction = random.choice([-0.8, 0.8])
          else:
              # Keep backing up straight
              msg.linear.x = -0.4 # Straight backup
              msg.angular.z = 0.0

      elif self.robot_state == "BACKING_UP":
          if elapsed_time > self.state_timer_end:
              self.robot_state = "GO_STRAIGHT"
          else:
              msg.linear.x = -0.4 # NEGATIVE for backup
              msg.angular.z = self.turn_direction
    
      elif self.robot_state == "UNSTUCK":
          if self.unstuck_sub_state == "START":
              msg.linear.x = -0.2
              self.state_timer_end = elapsed_time + 0.5
              self.unstuck_sub_state = "JIGGLE_BACK"
              
          elif self.unstuck_sub_state == "JIGGLE_BACK":
              msg.linear.x = -0.2
              if elapsed_time > self.state_timer_end:
                  self.state_timer_end = elapsed_time + 0.5
                  self.unstuck_sub_state = "JIGGLE_FORWARD"
                  
          elif self.unstuck_sub_state == "JIGGLE_FORWARD":
              msg.linear.x = 0.2
              if elapsed_time > self.state_timer_end:
                  self.state_timer_end = elapsed_time + 1.0
                  self.turn_direction = random.choice([1.0, -1.0])
                  self.unstuck_sub_state = "TURN"

          elif self.unstuck_sub_state == "TURN":
              msg.linear.x = -0.1
              msg.angular.z = self.turn_direction * 1.0
              if elapsed_time > self.state_timer_end:
                  self.robot_state = "GO_STRAIGHT"
                  self.stuck_check_timer = elapsed_time # Reset stuck timer

      elif self.robot_state == "STOP":
          pass
        
      self.publisher_.publish(msg)
    
      if self.robot_state == "STOP":
          self.get_logger().info(f"5-minute (300s) exploration time complete! Shutting down.")
          if self.current_euclidean_distance >= 10.0:
                 self.get_logger().info(f"Success! Final distance {self.current_euclidean_distance:.2f}m is >= 10m.")
          else:
                 self.get_logger().warn(f"Warning: Final distance {self.current_euclidean_distance:.2f}m is < 10m.")
          
          rclpy.shutdown()
          return

def main(args=None):
  rclpy.init(args=args)
  explorer_node = HospitalExplorer()
  try:
      rclpy.spin(explorer_node)
  except KeyboardInterrupt:
      pass
  finally:
      explorer_node.destroy_node()
      rclpy.shutdown()

if __name__ == '__main__':
  main()





