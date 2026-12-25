#!/usr/bin/env python3
# coding:utf-8
import subprocess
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
from upperConnectRCS import Status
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
        link = []
        self.singleAction.monivisual(link)
        #self.singleAction.visual()
        current_vector = self.singleAction.robotInit()
        while not rospy.is_shutdown():
            project = self.ucr.hangingYarnQueue.get()
            #print(project)
            print(project['task']['TaskType'])
            if project['task']['TaskType'] == 0:
                vector = current_vector["vector300"]
                euler = current_vector["euler300"]
                current_vector =self.singleAction.tray_platform(vector,euler,3,155) 
                current_vector = self.singleAction.robotInit()
                data = {
                        "result": "pass",
                        "codeList":[],
                        "count":project['task']['count'],
                        "palletInformation":project['task']['palletInformation']
                        }
                link = {'number':project['number'],'data':data,'type':"taskStartFeedback",'typeID':"11",'buttonName':"feedback"}
                time.sleep(3)
                self.ucr.feedback(link)                        
                self.ucr.CurrentStatus = "Idle"
                
            if project['task']['TaskType'] == 1:
                vector = current_vector["vector300"]
                euler = current_vector["euler300"]
                current_vector =self.singleAction.platform_Yarn(vector,euler,3,155) 
                current_vector = self.singleAction.robotInit()
                data = {
                        "result": "pass",
                        "codeList":[],
                        "count":project['task']['count'],
                        "palletInformation":project['task']['palletInformation']
                        }
                link = {'number':project['number'],'data':data,'type':"taskStartFeedback",'typeID':"11",'buttonName':"feedback"}
                time.sleep(3)
                self.ucr.feedback(link)                        
                self.ucr.CurrentStatus = "Idle"    
                           
            if project['task']['TaskType'] == 2:
                vector = current_vector["vector300"]
                euler = current_vector["euler300"]
                current_vector =self.singleAction.Yarn_platform(vector,euler,3,155) 
                current_vector = self.singleAction.robotInit()
                data = {
                        "result": "pass",
                        "codeList":[],
                        "count":project['task']['count'],
                        "palletInformation":project['task']['palletInformation']
                        }
                link = {'number':project['number'],'data':data,'type':"taskStartFeedback",'typeID':"11",'buttonName':"feedback"}
                time.sleep(3)
                self.ucr.feedback(link)                        
                self.ucr.CurrentStatus = "Idle"  
                 
            if project['task']['TaskType'] == 3:
                vector = current_vector["vector300"]
                euler = current_vector["euler300"]
                current_vector =self.singleAction.platform_tray(vector,euler,3,155) 
                current_vector = self.singleAction.robotInit()
                data = {
                        "result": "pass",
                        "codeList":[],
                        "count":project['task']['count'],
                        "palletInformation":project['task']['palletInformation']
                        }
                link = {'number':project['number'],'data':data,'type':"taskStartFeedback",'typeID':"11",'buttonName':"feedback"}
                time.sleep(3)
                self.ucr.feedback(link)                        
                self.ucr.CurrentStatus = "Idle"                   
                                                           
            #if flag2 == 1:
                #self.singleAction.robotInit()
            #    vector = current_vector["vector300"]
            #    euler = current_vector["euler300"]
            #    current_vector =self.singleAction.platform_Yarn(vector,euler,3,155)
            #    flag2 = 2
            #if flag2 == 2:
            #    vector = current_vector["vector300"]
            #    euler = current_vector["euler300"]
            #    current_vector =self.singleAction.Yarn_platform(vector,euler,3,155)
            #    flag2 = 3
            time.sleep(0.01)
        print("exit")
        self.scara.threadPause()
        self.scara.sck.settimeout(1)    

def main():

    try:
    # 查找节点
        nodes = subprocess.check_output(['rosnode', 'list', '|', 'grep', 'guasharobot'], shell=True)
        nodes = nodes.decode().strip().split('\n')  # 解码输出并分割成列表
    
    # 对每个匹配的节点执行kill命令
        for node in nodes:
            if node:  # 防止空字符串执行命令
                subprocess.call(['rosnode', 'kill', node])
                print("kill node")    
    except subprocess.CalledProcessError:
        pass  # 忽略找不到节点的错误


    node = rospy.init_node('guasharobot')
    # 读取配置
    config.reparam()
    # 初始化LOG
    config.loginit()
    business = Business()
    business.start()
    
    
     
    #rospy.on_shutdown(lambda: print("\nClosing the node..."))
    #rospy.on_shutdown("Shutting down due to signal.")
    rospy.spin()  # 保持节点运行直到关闭    
    
    config.moveState = False
    
    print(1)


if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        config.log.logger.info("Main Error:" + str(e.args))
