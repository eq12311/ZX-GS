#!/usr/bin/env python3
# coding:utf-8
import rospy
from sensor_msgs.msg import Joy
import time
import threading
import traceback
import copy
import math
from enum import Enum

class Status(Enum):
    Idle = "Idle"
    Busy = "Busy"
    Error = "Error"
    

class JoySubscriber(threading.Thread):
    def __init__(self):
        super().__init__(name="JoySubscriber")
        self.subscriber = rospy.Subscriber('/joy', Joy, self.joy_callback)
        self.count = 0
        self.CurrentStatus = Status.Idle 
        self.function = ""
        
    def run(self): 
        print("upperConnectRemo")       
        while not rospy.is_shutdown():  # 检查 ROS 是否已关闭
            try:                                                          
                #self.count += 1
                #print(self.count)
                time.sleep(1)
            except Exception as e:
                print('other error occur:{}'.format(str(e)))
                time.sleep(1)  
                    

    def joy_callback(self, data):                       
        if data.buttons[0]>0 and self.function == "":
            self.function = "PalletToPlatform"
            rospy.loginfo("Forward:%s", data.buttons[0])
    	    
        if data.buttons[1]>0 and self.function == "":
    	    self.function = "PlatformToHook"
    	    rospy.loginfo("Reverse:%s", data.buttons[1])                             
    	     	        	                
        if data.buttons[2]>0 and self.function == "":                
            self.function = "HookToPlatform"
            rospy.loginfo("left:%s", data.buttons[2])
    	      	    
        if data.buttons[3]>0 and self.function == "":    	        
    	    self.function = "PlatformToPallet"
    	    rospy.loginfo("right:%s", data.buttons[3])                         
            
        if data.buttons[8]>0 :                                                                        
    	    self.function = ""
    	    rospy.loginfo("back:%s", data.buttons[8])   	        	          	    

            
def main():
    rospy.init_node('joy_subscriber', anonymous=True)
    joy_subscriber = JoySubscriber()
    joy_subscriber.start()
       
    rospy.spin()  # 保持节点运行直到关闭

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
