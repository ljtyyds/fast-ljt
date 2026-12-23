#!/usr/bin/env python3
"""Read-only ROS status. No ground file or fixed-height requirement."""
import sys
import time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from goal_shuttle import Feed, rospy

if __name__=='__main__':
    rospy.init_node('ljt_watch',anonymous=True,disable_rosout=True)
    feed=Feed()
    while not rospy.is_shutdown():
        print(feed.status(), flush=True)
        time.sleep(.25)
