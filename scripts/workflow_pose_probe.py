import json
import math
import os
import time

from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '67' or os.environ.get('FASTDDS_BUILTIN_TRANSPORTS') != 'SHM':
        raise ValueError('requires workflow test domain 67 and SHM')
    rclpy.init()
    node = rclpy.create_node('workflow_pose_probe')
    values = {}

    def pose(message):
        p = message.pose.pose
        q = p.orientation
        values['ndt'] = {'x': p.position.x, 'y': p.position.y,
                         'yaw': math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                         'sim_time': message.header.stamp.sec + message.header.stamp.nanosec * 1e-9}
    node.create_subscription(PoseWithCovarianceStamped, '/ndt/pose_with_covariance', pose, 10)
    node.create_subscription(TwistWithCovarianceStamped, '/open_loop/twist',
                             lambda msg: values.update(open_loop_vx=msg.twist.twist.linear.x), 10)
    node.create_subscription(Imu, '/imu/data',
                             lambda msg: values.update(imu_wz=msg.angular_velocity.z), qos_profile_sensor_data)
    deadline = time.monotonic() + 5
    try:
        while len(values) < 3 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)
        if 'ndt' not in values:
            raise RuntimeError('no current NDT pose')
        print(json.dumps(values))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
