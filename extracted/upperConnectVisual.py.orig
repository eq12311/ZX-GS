#!/usr/bin/env python3
# coding:utf-8
import rospy

from jyzn_msgs.msg import Coordinates
from jyzn_msgs.msg import IdentificationControl
from jyzn_msgs.msg import IdentificationResult
import time
import threading
import traceback
import copy
import math
from datetime import datetime
import queue
import config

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
        print("upperConnectVis")
        while not rospy.is_shutdown():  # 检查 ROS 是否已关闭
            
            try:                                                       
                time.sleep(self.singletime)

                #self.vis_commuications(Command)   
                time.sleep(1)              
            except Exception as e:
                print('other error occur:{}'.format(str(e)))
                time.sleep(1)  
                                              
    def Sender(self):
        control = 0
        while not rospy.is_shutdown():  # 检查 ROS 是否已关闭            
            try:                                                                                                       
                
                time.sleep(self.singletime)
            except Exception as e:
                print('other error occur:{}'.format(str(e)))
                time.sleep(1) 
                
    def pubTest(self):
        self.visualCommand = IdentificationControl()
        self.visualCommand.Mode = 0x10
        while 1:
            try:
                self.recvQueue.queue.clear()
                self.upper_pub.publish(self.visualCommand)
                
                rdata = self.recvQueue.get(timeout = 3)
                if rdata.Mode == 0x10:
                    config.log.logger.info("-----VISUAL OK --------")
                    break
                else:
                    config.log.logger.info("-----VISUAL Error --------")
                    time.sleep(1)
            except Exception as e:
                config.log.logger.info("----- VISUAL Error --------")
                time.sleep(0.1)
    def vis_commuications(self,link):            
        try:
            current_time = datetime.now()
            formatted_time = current_time.strftime('%Y%m%d%H%M%S')
            self.number += 1   
            Command = IdentificationControl()
            Command.Mode = link['Mode']
            Command.visualType = link['visualType']
            Command.ID = link['ID']
            Command.InnerD = link['InnerD']
            Command.OutsideD = link['OutsideD']
            Command.SpindlesId = link['SpindlesId']
            Command.SpindlesHeight = link['SpindlesHeight']
            Command.CameraHeight = link['CameraHeight']
            Command.BarcodeLeft = link['BarcodeLeft']
            Command.BarcodeRight = link['BarcodeRight']                                 
            self.visualCommand = copy.deepcopy(Command)
            self.visualCommand.ID = Command.ID +'_'+ formatted_time +'_' + "{:06d}".format(self.number)
            self.recvQueue.queue.clear()
            self.upper_pub.publish(self.visualCommand)
            rdata = self.recvQueue.get(timeout = 10)
            if rdata.ID == self.visualCommand.ID and rdata.Results == True:
                config.log.logger.info("--------------------------")
                #print(self.visualCommand)
                config.log.logger.info(str(self.visualCommand))
                config.log.logger.info("--------------------------")
                #print(rdata)
                config.log.logger.info(str(rdata))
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
