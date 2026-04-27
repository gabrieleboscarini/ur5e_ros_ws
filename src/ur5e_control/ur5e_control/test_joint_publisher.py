import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import numpy as np
import time

class UR5eTestBridge(Node):
    def __init__(self):
        super().__init__("ur5e_test_ros2bridge")
        
        self.publisher_ = self.create_publisher(JointState, "joint_command", 10)
        
        self.joint_state = JointState()
        self.joint_state.name = [
            "shoulder_pan_joint",
            "shoulder_lift_joint",
            "elbow_joint",
            "wrist_1_joint",
            "wrist_2_joint",
            "wrist_3_joint",
            "left_finger_joint",
            "right_finger_joint"
        ]
        
        num_joints = len(self.joint_state.name)
        self.joint_state.position = np.array([0.0] * num_joints, dtype=np.float64).tolist()
        
        # UR5e safe home position (radians)
        self.default_joints = [0.0, -1.57, 0.0, -1.57, 0.0, 0.0]
        #                       pan   lift   elbow  w1    w2   w3
        
        # wiggle ±0.2 rad around default (conservative for safety)
        self.max_joints = np.array(self.default_joints) + 0.2
        self.min_joints = np.array(self.default_joints) - 0.2

        self.gripper_open = [0.01, 0.01]   # fingers apart
        self.gripper_closed = [0.0, 0.0]   # fingers closed

        self.gripper_state = "open"
        self.last_toggle_time = time.time()
        self.toggle_interval = 3.0  # seconds
        
        self.time_start = time.time()
        timer_period = 0.05  # 20 Hz
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.get_logger().info("UR5e test node started, publishing to /joint_command")

    def timer_callback(self):
        now = time.time()
        self.joint_state.header.stamp = self.get_clock().now().to_msg()
        
        # Arm motion (same as before)
        arm_position = (
            np.sin(now - self.time_start)
            * (self.max_joints - self.min_joints) * 0.5
            + self.default_joints
        )

        # Toggle gripper
        if now - self.last_toggle_time > self.toggle_interval:
            self.gripper_state = "closed" if self.gripper_state == "open" else "open"
            self.last_toggle_time = now

        if self.gripper_state == "open":
            gripper_position = self.gripper_open
        else:
            gripper_position = self.gripper_closed

        # Combine arm + gripper
        full_position = np.concatenate([arm_position, gripper_position])

        self.joint_state.position = full_position.tolist()
        self.publisher_.publish(self.joint_state)

def main(args=None):
    rclpy.init(args=args)
    node = UR5eTestBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
