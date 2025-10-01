#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleVisualOdometry
import numpy as np

def quat_to_mat(q):
    x, y, z, w = q
    R = np.array([
        [1 - 2*(y*y + z*z),     2*(x*y - z*w),       2*(x*z + y*w)],
        [2*(x*y + z*w),         1 - 2*(x*x + z*z),   2*(y*z - x*w)],
        [2*(x*z - y*w),         2*(y*z + x*w),       1 - 2*(x*x + y*y)]
    ], dtype=np.float32)
    return R

def mat_to_quat(R):
    # Returns [x, y, z, w]
    t = np.trace(R)
    if t > 0:
        s = np.sqrt(t + 1.0) * 2
        w = 0.25 * s
        x = (R[2,1] - R[1,2]) / s
        y = (R[0,2] - R[2,0]) / s
        z = (R[1,0] - R[0,1]) / s
    else:
        if R[0,0] > R[1,1] and R[0,0] > R[2,2]:
            s = np.sqrt(1.0 + R[0,0] - R[1,1] - R[2,2]) * 2
            w = (R[2,1] - R[1,2]) / s
            x = 0.25 * s
            y = (R[0,1] + R[1,0]) / s
            z = (R[0,2] + R[2,0]) / s
        elif R[1,1] > R[2,2]:
            s = np.sqrt(1.0 + R[1,1] - R[0,0] - R[2,2]) * 2
            w = (R[0,2] - R[2,0]) / s
            x = (R[0,1] + R[1,0]) / s
            y = 0.25 * s
            z = (R[1,2] + R[2,1]) / s
        else:
            s = np.sqrt(1.0 + R[2,2] - R[0,0] - R[1,1]) * 2
            w = (R[1,0] - R[0,1]) / s
            x = (R[0,2] + R[2,0]) / s
            y = (R[1,2] + R[2,1]) / s
            z = 0.25 * s
    return np.array([x, y, z, w], dtype=np.float32)

class Px4VioPublisher(Node):
    def __init__(self):
        super().__init__('px4_vio_pub')
        self.input_topic = self.declare_parameter('input_odom_topic', '/odometry/filtered').get_parameter_value().string_value
        self.px4_topic = self.declare_parameter('px4_topic', '/fmu/in/vehicle_visual_odometry').get_parameter_value().string_value
        self.publish_rate_hz = self.declare_parameter('publish_rate_hz', 30.0).get_parameter_value().double_value

        self.sub = self.create_subscription(Odometry, self.input_topic, self.odom_cb, 10)
        self.pub = self.create_publisher(VehicleVisualOdometry, self.px4_topic, 10)

        # ENU->NED and FLU->FRD rotation matrices
        self.R_ENU_to_NED = np.array([[0,1,0],[1,0,0],[0,0,-1]], dtype=np.float32)
        self.R_FLU_to_FRD = np.diag([1,-1,-1]).astype(np.float32)

        self.last_msg = None
        self.timer = self.create_timer(1.0 / max(1.0, self.publish_rate_hz), self.tick)

    def odom_cb(self, msg: Odometry):
        self.last_msg = msg

    def tick(self):
        if self.last_msg is None:
            return
        msg = self.last_msg

        # Position ENU -> NED (world frame change)
        p_enu = np.array([msg.pose.pose.position.x,
                          msg.pose.pose.position.y,
                          msg.pose.pose.position.z], dtype=np.float32)
        p_ned = self.R_ENU_to_NED @ p_enu

        # Orientation: R_ned_w_frdb = R_ENU_to_NED * R_enu_w_flub * R_FRD_to_FLU
        q_enu_xyzw = np.array([msg.pose.pose.orientation.x,
                               msg.pose.pose.orientation.y,
                               msg.pose.pose.orientation.z,
                               msg.pose.pose.orientation.w], dtype=np.float32)
        R_enu_w_flub = quat_to_mat(q_enu_xyzw)
        R_ned_w_frdb = self.R_ENU_to_NED @ R_enu_w_flub @ self.R_FLU_to_FRD
        q_ned_xyzw = mat_to_quat(R_ned_w_frdb)

        # Velocities: twist.linear in child frame (base_link FLU) -> FRD, then world frame selection
        v_body_flu = np.array([msg.twist.twist.linear.x,
                               msg.twist.twist.linear.y,
                               msg.twist.twist.linear.z], dtype=np.float32)
        v_body_frd = (self.R_FLU_to_FRD @ v_body_flu).astype(np.float32)

        o = VehicleVisualOdometry()
        now = self.get_clock().now()
        o.timestamp = np.uint64(now.nanoseconds // 1000)
        o.timestamp_sample = o.timestamp

        # Pose in FRD world (set pose_frame to FRD)
        o.pose_frame = VehicleVisualOdometry.POSE_FRAME_FRD
        o.position = [float(p_ned[0]), float(p_ned[1]), float(p_ned[2])]
        # PX4 expects q as [w, x, y, z] in many uORB fields; reorder if needed
        o.q = [float(q_ned_xyzw[3]), float(q_ned_xyzw[0]), float(q_ned_xyzw[1]), float(q_ned_xyzw[2])]

        # Velocity in body FRD
        o.velocity_frame = VehicleVisualOdometry.VELOCITY_FRAME_BODY_FRD
        o.velocity = [float(v_body_frd[0]), float(v_body_frd[1]), float(v_body_frd[2])]

        # Angular velocity unknown here; leave NaNs
        o.angular_velocity = [float('nan'), float('nan'), float('nan')]

        # Basic variances (tune as appropriate)
        o.position_variance = [0.05, 0.05, 0.1]
        o.orientation_variance = [0.02, 0.02, 0.05]
        o.velocity_variance = [0.1, 0.1, 0.2]
        o.reset_counter = 0
        o.quality = 0

        self.pub.publish(o)

def main():
    rclpy.init()
    node = Px4VioPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
