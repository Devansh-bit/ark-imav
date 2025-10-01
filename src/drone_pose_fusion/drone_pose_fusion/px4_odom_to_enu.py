# drone_pose_fusion/px4_odom_to_enu.py
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from px4_msgs.msg import VehicleOdometry
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion
import numpy as np

def quat_to_mat_xyzw(q):
    x, y, z, w = q
    return np.array([
        [1 - 2*(y*y + z*z),     2*(x*y - z*w),       2*(x*z + y*w)],
        [2*(x*y + z*w),         1 - 2*(x*x + z*z),   2*(y*z - x*w)],
        [2*(x*z - y*w),         2*(y*z + x*w),       1 - 2*(x*x + y*y)]
    ], dtype=np.float32)

def mat_to_quat_xyzw(R):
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

class Px4OdomToEnu(Node):
    def __init__(self):
        super().__init__('px4_odom_to_enu')
        self.sub = self.create_subscription(VehicleOdometry, '/fmu/out/vehicle_odometry', self.cb, 10)
        self.pub = self.create_publisher(Odometry, '/px4/vehicle_odometry_enu', 10)

        # Frame transforms: ENU<->NED (world), FLU<->FRD (body)
        self.R_NED_to_ENU = np.array([[0,1,0],[1,0,0],[0,0,-1]], dtype=np.float32)
        self.R_FRD_to_FLU = np.diag([1,-1,-1]).astype(np.float32)

    def cb(self, m: VehicleOdometry):
        # Position: NED -> ENU
        p_ned = np.array(m.position, dtype=np.float32)
        p_enu = (self.R_NED_to_ENU @ p_ned).astype(np.float32)

        # Orientation: q is [w,x,y,z] in PX4; build matrix (world: NED, body: FRD)
        q_wxyz = np.array(m.q, dtype=np.float32)
        q_xyzw = np.array([q_wxyz[1], q_wxyz[2], q_wxyz[3], q_wxyz[0]], dtype=np.float32)
        R_ned_w_frdb = quat_to_mat_xyzw(q_xyzw)

        # Convert to ENU/FLU: R_enu_w_flub = R_NED_to_ENU * R_ned_w_frdb * R_FRD_to_FLU
        R_enu_w_flub = self.R_NED_to_ENU @ R_ned_w_frdb @ self.R_FRD_to_FLU
        q_enu_xyzw = mat_to_quat_xyzw(R_enu_w_flub)

        od = Odometry()
        od.header.stamp = self.get_clock().now().to_msg()
        od.header.frame_id = 'odom'        # world frame (ENU)
        od.child_frame_id = 'base_link'    # body frame (FLU)

        od.pose.pose.position.x = float(p_enu[0])
        od.pose.pose.position.y = float(p_enu[1])
        od.pose.pose.position.z = float(p_enu[2])
        od.pose.pose.orientation = Quaternion(
            x=float(q_enu_xyzw[0]), y=float(q_enu_xyzw[1]),
            z=float(q_enu_xyzw[2]), w=float(q_enu_xyzw[3])
        )

        # Linear velocity: handle based on frame enum
        v = np.array(m.velocity, dtype=np.float32)
        if m.velocity_frame == VehicleOdometry.VELOCITY_FRAME_LOCAL_NED:
            v_enu = self.R_NED_to_ENU @ v
            od.twist.twist.linear.x = float(v_enu[0])
            od.twist.twist.linear.y = float(v_enu[1])
            od.twist.twist.linear.z = float(v_enu[2])
        elif m.velocity_frame == VehicleOdometry.VELOCITY_FRAME_BODY_FRD:
            v_flu = self.R_FRD_to_FLU @ v
            od.twist.twist.linear.x = float(v_flu[0])
            od.twist.twist.linear.y = float(v_flu[1])
            od.twist.twist.linear.z = float(v_flu[2])

        self.pub.publish(od)

def main():
    rclpy.init()
    node = Px4OdomToEnu()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
