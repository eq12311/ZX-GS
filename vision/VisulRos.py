#!/usr/bin/env python3
# coding:utf-8
import rospy
import ConfigGS
import time
from jyzn_msgs.msg import IdentificationControl, IdentificationResult, Coordinates

class VisualGSNode:
    def __init__(self):
        print("VisulRos.VisualGSNode()init_node")
        rospy.init_node('visualGSROS', anonymous=True)
        self.pub = rospy.Publisher('/visualFeedback', IdentificationResult, queue_size=10)
        rospy.Subscriber('/visualCommand', IdentificationControl, self.callback)
        self.rate = rospy.Rate(10)  # 10hz
        self.IdentificationResultMsg = IdentificationResult()
        self.IdentificationControlMsg = IdentificationControl()
        self.CoordinatesMsg = Coordinates()
        print("VisulRos.VisualGSNode()init_node-")

    def callback(self, data):
        if ConfigGS.realsenseExec != True:
            self.IdentificationResultMsg = data
            ConfigGS.realsenseExec = True
            ConfigGS.realsenseMode = self.IdentificationResultMsg.mode
            
            
    def run(self):
        try:
            print("VisulRos.VisualGSNode()run")
            while True:#not rospy.is_shutdown():
                time.sleep(1)
            #self.rate.sleep()
        except rospy.ROSInterruptException:
            print("VisulRos.VisualGSNode()error")
            pass
            
        
            
        
    def resultPublish(self,cmd):
        print("VisulRos.resultPublish()")
        ResultMsg = IdentificationResult()
        if cmd == 0x82:            
            self.pub.publish(ResultMsg)
        elif cmd == 0x83:            
            self.pub.publish(ResultMsg)
        elif cmd == 0x84:            
            self.pub.publish(ResultMsg)
        elif cmd == 0x85:            
            self.pub.publish(ResultMsg)
        elif cmd == 0x86:            
            self.pub.publish(ResultMsg)
            
        ConfigGS.realsenseMode = 0
        ConfigGS.realsenseExec = False
        ConfigGS.realsenseExecEnd = False




# if __name__ == '__main__':
#     try:
#         node = VisualGSNode()
#         node.run()
#     except rospy.ROSInterruptException:
#         pass
