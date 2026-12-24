#!/usr/bin/env python3
# coding:utf-8
import rospy

import copy
#from msilib.schema import SelfReg
from re import X
from sys import byteorder
import numpy as np
import cv2
import math
from _socket import *
import configparser
from struct import pack , unpack
from threading import Thread ,Timer
import queue
import datetime
import time
import yaml
#import Tmodule
#import Sdatabase
import inspect
import config
import traceback
import threading
from SetLink import *
from ScaraDriver import *
from ActionSingle import *
from remoteControlRobot import JoySubscriber
from upperConnectRCS import upperConnectRCS
from upperConnectVisual import upperConnectVisual



class Business(threading.Thread):
    def __init__(self):
        super().__init__(name="MainRun")
        config.scaraStart()

        self.lock = threading.Lock()
        self.stateThread = threading.Thread(target=self.stateManage, name='stateManage', daemon=True)
        self.state = threading.Condition()
        self.scara = SCARAConnect(config.ScaraHost,config.ScaraPort)        
        self.scara.start()
        self.ucv = []
        self.ucv = upperConnectVisual()
        self.ucv.start()   

        self.singleAction = SingleAction(self.scara,self.ucv)
        self.singleAction.start()


        self.ucr = upperConnectRCS()
        self.ucr.start()
        self.joy_subscriber = JoySubscriber()
        self.joy_subscriber.start()

    """ 
    状态管理
    """
    def stateManage(self):
        while not rospy.is_shutdown():
            #self.singleAction.stopAction(1)
            #time.sleep(10)
            #self.singleAction.continueAction(1)
            #time.sleep(10)
            time.sleep(0.01)

    """ 
    业务线程
    """
    def run(self):
        self.stateThread.start()
        time.sleep(1)
        pos_mren = []
        poss = []
        flag = True
        config.links = []
        #robotInit()
        flag2 = 1
        #self.singleAction.visual()
        current_vector = self.singleAction.robotInit()
        while not rospy.is_shutdown():
            if flag2 == 1:
                #self.singleAction.robotInit()
                vector = current_vector["vector300"]
                euler = current_vector["euler300"] 
                current_vector =self.singleAction.platform_Yarn(vector,euler,3,155)
                #current_vector =self.singleAction.tray_platform(vector,euler,3,155)
                flag2 = 2
                
            if flag2 == 2:
                current_vector = self.singleAction.robotInit()
                flag2 = 3
                
            if flag2 == 3:
                vector = current_vector["vector300"]
                euler = current_vector["euler300"]
                current_vector =self.singleAction.Yarn_platform(vector,euler,3,155)
                #current_vector =self.singleAction.platform_tray(vector,euler,3,155)
                #time.sleep(5)
                flag2 = 4
                
            if flag2 == 4:
                current_vector = self.singleAction.robotInit()
                flag2 = 1
            #time.sleep(0.01)

def main():

    rospy.init_node('guasharobot')
    # 读取配置
    config.reparam()
    # 初始化LOG
    config.loginit()
    business = Business()
    business.start()
    
         
    rospy.spin()  # 保持节点运行直到关闭    
    config.moveState = False
    print(1)


if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        config.log.logger.info("Main Error:" + str(e.args))
