#!/usr/bin/env python3
"""Publish tiny placeholder images on the two camera topics read by waypoints_navigator.py.

waypoints_navigator.py saves a "front" (/camera/color/image_raw) and an "up"
(/pointgrey/image_rect_color) snapshot at every reached waypoint; those cameras only exist
on the real robot. Without any message the snapshot call fails on a None image, so this
node publishes an 8x8 black bgr8 frame on both topics at 2 Hz.
"""

import rospy
from sensor_msgs.msg import Image


def main():
    rospy.init_node("dummy_cameras")
    topics = ["/camera/color/image_raw", "/pointgrey/image_rect_color"]
    pubs = [rospy.Publisher(t, Image, queue_size=1) for t in topics]
    msg = Image(height=8, width=8, encoding="bgr8", is_bigendian=0, step=24, data=bytes(8 * 8 * 3))
    rate = rospy.Rate(2.0)
    while not rospy.is_shutdown():
        msg.header.stamp = rospy.Time.now()
        for pub in pubs:
            pub.publish(msg)
        rate.sleep()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
