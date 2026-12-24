#!/usr/bin/env python3
import rospy
#from sensor_msgs.msg import Joy
#from armControl.msg import armControl
#from jyzn_msgs.msg import armControl
#from jyzn_msgs.msg import armControlData
#from jyzn_msgs.msg import armCurrentData
#from jyzn_msgs.msg import armCurrentStatus
from jyzn_msgs.msg import Coordinates
from jyzn_msgs.msg import IdentificationControl
from jyzn_msgs.msg import IdentificationResult
import time
import threading
import traceback
import copy
import math
#from jyzn_msgs.srv import armHoming  
from datetime import datetime
import queue

class upperConnectVisual(threading.Thread):
    def __init__(self):
        super().__init__(name="visualConnect")
        self.subscriber = rospy.Subscriber('/visualFeedback', IdentificationResult, self.visualFeedback_callback)
        self.upper_pub = rospy.Publisher('/visualCommand', IdentificationControl, queue_size=10)
        rate = rospy.Rate(10)
        self.visualFeedback = IdentificationResult()
        self.visualCommand = IdentificationControl() 
        self.recvQueue = queue.Queue()                           
        self.singletime = 2
        self.init = False
        self.count = 0
        self.number = 0
        
    def run(self):
        self.sendthread = threading.Thread(target=self.Sender, name='visualSender', daemon=True)
        self.sendthread.start()
        
        while not rospy.is_shutdown():  # 检查 ROS 是否已关闭
            try:                                                       
                time.sleep(self.singletime)
                Command = IdentificationControl()
                Command.Mode = 0x82
                Command.visualType = 0
                Command.ID = "CA203152"
                Command.InnerD = 70
                Command.OutsideD = 200
                Command.SpindlesId = 1
                Command.SpindlesHeight = 300
                Command.CameraHeight = 800
                Command.BarcodeLeft = 23
                Command.BarcodeRight = 24
                self.vis_commuications(Command)                
            except Exception as e:
                print('other error occur:{}'.format(str(e)))
                time.sleep(1)  
                                              
    def Sender(self):
        control = 0
        while not rospy.is_shutdown():  # 检查 ROS 是否已关闭            
            try:                                                                                                       
                self.upper_pub.publish(self.visualCommand)
                time.sleep(self.singletime)
            except Exception as e:
                print('other error occur:{}'.format(str(e)))
                time.sleep(1) 

    def vis_commuications(self,Command):            
        try:
            current_time = datetime.now()
            formatted_time = current_time.strftime('%Y%m%d%H%M%S')
            self.number += 1                        
            self.visualCommand = copy.deepcopy(Command)
            self.visualCommand.ID = Command.ID +'_'+ formatted_time +'_' + "{:06d}".format(self.number)
            self.recvQueue.queue.clear()
            rdata = self.recvQueue.get(timeout = 10)
            if rdata.ID == self.visualCommand.ID and rdata.Results == True:
                print("--------------------------")
                print(self.visualCommand)
                print("--------------------------")
                print(rdata)
                return True,rdata
            else:
                return False,rdata                             
        except Exception as e:
            time.sleep(1) 
            return False,IdentificationResult()
            
    def visualFeedback_callback(self, data):
        if data.ID == self.visualCommand.ID :
            self.recvQueue.put(copy.deepcopy(data))

def main():
    rospy.init_node('upperConnectVisual', anonymous=True)
    ucv = upperConnectVisual()
    ucv.start()            
    rospy.spin()  # 保持节点运行直到关闭

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
