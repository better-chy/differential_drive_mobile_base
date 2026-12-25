"""Blank RGB input or a looping single-person test image with simulated depth. Only for an isolated virtual chassis."""
import os, sys
assert os.environ['ROS_DOMAIN_ID']=='94' and os.environ['ROS_LOCALHOST_ONLY']=='1'
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
rclpy.init()
node=rclpy.create_node('synthetic_camera')
pub=node.create_publisher(Image,'/camera/color/image_raw',qos_profile_sensor_data)
msg=Image(height=480,width=848,encoding='rgb8',step=848*3,data=bytes(848*480*3))
if len(sys.argv) == 2:
    import cv2
    import numpy as np
    image = cv2.imread(sys.argv[1])
    h,w = image.shape[:2]
    scale = min(848/w,480/h)
    resized = cv2.resize(image, (round(w*scale),round(h*scale)))
    frame = np.zeros((480,848,3),np.uint8)
    offset = (848-resized.shape[1])//2
    frame[:resized.shape[0],offset:offset+resized.shape[1]] = resized
    msg.encoding = 'bgr8'
    msg.data = frame.tobytes()
    depth = Image(height=480,width=848,encoding='16UC1',step=848*2,
                  data=np.full((480,848),1750,np.uint16).tobytes())
    depth_pub = node.create_publisher(Image,'/camera/depth/image_raw',qos_profile_sensor_data)
def tick():
    msg.header.stamp=node.get_clock().now().to_msg()
    if len(sys.argv) == 2:
        depth.header.stamp = msg.header.stamp
        depth_pub.publish(depth)
    pub.publish(msg)
node.create_timer(.08,tick)
rclpy.spin(node)
