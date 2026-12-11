import rclpy
import time
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped
from rosgraph_msgs.msg import Clock

rclpy.init()
node = Node('initial_pose_fix')
clock_msg = None

def clock_callback(msg):
    global clock_msg
    clock_msg = msg.clock

sub = node.create_subscription(
    Clock, '/clock',
    clock_callback,
    qos_profile_sensor_data
)

pub = node.create_publisher(
    PoseWithCovarianceStamped, '/initialpose', 10
)

deadline = time.monotonic() + 15

while clock_msg is None or pub.get_subscription_count() == 0:
    if time.monotonic() > deadline:
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit("Clock or subscriber unavailable")

    rclpy.spin_once(node, timeout_sec=0.2)

msg = PoseWithCovarianceStamped()
msg.header.frame_id = 'map'
msg.pose.pose.position.x = -2.0
msg.pose.pose.position.y = -0.5
msg.pose.pose.orientation.w = 1.0
msg.pose.covariance[0] = 0.25
msg.pose.covariance[7] = 0.25
msg.pose.covariance[35] = 0.0685

for i in range(5):
    rclpy.spin_once(node, timeout_sec=0.3)
    msg.header.stamp = clock_msg
    pub.publish(msg)
    print("Published initial pose:", clock_msg.sec)
    time.sleep(0.5)

node.destroy_node()
rclpy.shutdown()
