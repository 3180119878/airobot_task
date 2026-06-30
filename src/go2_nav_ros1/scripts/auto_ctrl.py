#!/usr/bin/env python3
import rospy
import time
from geometry_msgs.msg import Twist

def main():
    rospy.init_node('auto_controller')
    pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
    rate = rospy.Rate(10)
    
    cmd = Twist()
    
    rospy.loginfo('Starting auto movement...')
    
    # Move forward
    cmd.linear.x = 0.3
    cmd.angular.z = 0.0
    for _ in range(60):
        pub.publish(cmd)
        rate.sleep()
    
    # Stop
    cmd.linear.x = 0.0
    cmd.angular.z = 0.0
    pub.publish(cmd)
    rospy.sleep(1)
    
    # Turn left
    cmd.linear.x = 0.0
    cmd.angular.z = 0.8
    for _ in range(30):
        pub.publish(cmd)
        rate.sleep()
    
    # Stop
    cmd.linear.x = 0.0
    cmd.angular.z = 0.0
    pub.publish(cmd)
    rospy.sleep(1)
    
    # Move forward
    cmd.linear.x = 0.3
    cmd.angular.z = 0.0
    for _ in range(60):
        pub.publish(cmd)
        rate.sleep()
    
    # Stop
    cmd.linear.x = 0.0
    cmd.angular.z = 0.0
    pub.publish(cmd)
    
    rospy.loginfo('Auto movement completed.')

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
