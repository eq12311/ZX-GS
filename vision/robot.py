#!/usr/bin/env python3
# coding:utf-8

from sys import byteorder
import numpy as np
import cv2
import math
from _socket import *
import configparser
from struct import pack , unpack
import queue
import datetime
import time
import yaml
import inspect
import ConfigGS
import VisulGS
import traceback
import threading
from threading import Thread ,Timer
import rospy
import time
from jyzn_msgs.msg import IdentificationControl, IdentificationResult, Coordinates


# my_param:=my_value
# my_param = rospy.get_param('~my_param', default_value)

class VisualGSNode(threading.Thread):
    def __init__(self):
        print("VisulRos.VisualGSNode()init_node")
        super().__init__(name="robot")
        saveLog = f"V1.0A-VisualGSNode()init_node"
        ConfigGS.log.logger.info(saveLog)
        self.spinthread = threading.Thread(target = self.spinjob)
        self.spinthread.start()
        
        self.pub = rospy.Publisher('/visualFeedback', IdentificationResult, queue_size=10)
        rospy.Subscriber('/visualCommand', IdentificationControl, self.callback, queue_size=10)
        self.rate = rospy.Rate(10)  # 10hz
        #self.recvQueue = queue.Queue()
        self.IdentificationResultMsg = IdentificationResult()
        self.IdentificationControlMsg = IdentificationControl()
        self.CoordinatesMsg = Coordinates()

    def spinjob(self):
        while not rospy.is_shutdown(): 
            rospy.spin()

    def callback(self, data):
        try:

                
            if ConfigGS.realsenseExec != True:
                
                self.IdentificationControlMsg = data
                #print(f"收到识别任务：{self.IdentificationControlMsg.Mode}-{self.IdentificationControlMsg.visualType}")
                #print(f"任务ID：{self.IdentificationControlMsg.ID}")
                saveLog = f"V1.0A-收到识别任务：{self.IdentificationControlMsg.Mode}-{self.IdentificationControlMsg.visualType}-任务ID：{self.IdentificationControlMsg.ID}"
                ConfigGS.visLogInfo(saveLog)
                if self.IdentificationControlMsg.Mode == 0x10:
                    busyResultMsg = IdentificationResult()
                    busyResultMsg.ID = self.IdentificationControlMsg.ID
                    busyResultMsg.Results = False
                    busyResultMsg.Mode = self.IdentificationControlMsg.Mode
                    #State 0：空闲 1：忙 2：异常
                    busyResultMsg.State = 0

                    ConfigGS.visLogInfo(f"ACK-空闲响应(0x10) ID={busyResultMsg.ID} State=0")
                    self.pub.publish(busyResultMsg)
                else:
                    if not ConfigGS.cameraOnline:
                        #相机离线，直接回异常ACK，不进识别
                        busyResultMsg = IdentificationResult()
                        busyResultMsg.ID = self.IdentificationControlMsg.ID
                        busyResultMsg.Results = False
                        busyResultMsg.Mode = self.IdentificationControlMsg.Mode
                        #State 0：空闲 1：忙 2：异常
                        busyResultMsg.State = 2
                        ConfigGS.visLogInfo(f"ACK-相机离线拒绝识别 ID={busyResultMsg.ID} mode={busyResultMsg.Mode}")
                        self.pub.publish(busyResultMsg)
                    else:
                        #功能码 内径 外径 纱锭高度 相机高度 物距
                        #视觉功能
                        ConfigGS.realsenseMode = self.IdentificationControlMsg.Mode
                        ConfigGS.innerD = self.IdentificationControlMsg.InnerD
                        ConfigGS.outsideD = self.IdentificationControlMsg.OutsideD
                        ConfigGS.spindlesHeight = self.IdentificationControlMsg.SpindlesHeight
                        ConfigGS.cameraHeight = self.IdentificationControlMsg.CameraHeight
                        ConfigGS.objectD = ConfigGS.cameraHeight - ConfigGS.spindlesHeight
                        #print(f"内径：{self.IdentificationControlMsg.InnerD}mm 物距：{ConfigGS.objectD}mm 纱锭高度 : {ConfigGS.spindlesHeight}")
                        saveLog = f"内径：{self.IdentificationControlMsg.InnerD}mm cameraHeight：{ConfigGS.cameraHeight}mm 物距：{ConfigGS.objectD}mm 纱锭高度 : {ConfigGS.spindlesHeight}"
                        ConfigGS.visLogInfo(saveLog)
                        #视觉功能：
                        #   0x83 0：上挂钩   1：下挂钩
                        #   0x84 0：全局识别 1：单个识别
                        ConfigGS.visualType = self. IdentificationControlMsg.visualType
                        ConfigGS.realsenseExec = True
                        ConfigGS.realsenseExecEnd = False
            else:
                ConfigGS.visLogInfo(f"识别中收到新任务(拒绝) ID={self.IdentificationControlMsg.ID} 当前mode={ConfigGS.realsenseMode}")
                busyResultMsg = IdentificationResult()
                busyResultMsg.ID = self.IdentificationControlMsg.ID
                busyResultMsg.Results = False
                busyResultMsg.Mode = self.IdentificationControlMsg.Mode
                #State 0：空闲 1：忙 2：异常
                busyResultMsg.State = 1

                ConfigGS.visLogInfo(f"ACK-忙响应 ID={busyResultMsg.ID} State=1")
                self.pub.publish(busyResultMsg)
                #self.IdentificationControlMsg = data

        except rospy.ROSInterruptException:
            print("VisulRos.callback()error")
            pass
            
            
    def run(self):
        self.sendthread = threading.Thread(target = self.sender, name = 'visualSender', daemon=True)
        self.sendthread.start()


        try:
            print("VisulRos.VisualGSNode()run")
            while not rospy.is_shutdown():
                time.sleep(1)
            #self.rate.sleep()
        except rospy.ROSInterruptException:
            print("VisulRos.VisualGSNode()error")
            pass
            
        
            
    def sender(self):
        control = 0
        while not rospy.is_shutdown():  # 检查 ROS 是否已关闭            
            try:
                time.sleep(0.5)
                if ConfigGS.realsenseExecEnd == True:
                    print("ConfigGS.realsenseExecEnd == True:")
                          #  time.sleep(0.01)
                           # ConfigGS.realsenseExecEnd = False
                    #ConfigGS.realsenseMode = 0x82
                    self.resultPublish(ConfigGS.realsenseMode)
            except Exception as e:
                ConfigGS.visLogInfo('sender error occur:{}'.format(str(e)))
                time.sleep(1)

    def resultPublish(self,cmd):
        print("VisulRos.resultPublish()" + str(cmd))
        ResultMsg = IdentificationResult()
        ResultMsg.ID = self.IdentificationControlMsg.ID
        ResultMsg.Results = True
        ResultMsg.Mode = cmd
        ResultMsg.visualType = ConfigGS.visualType
        ResultMsg.Exception = ConfigGS.FailNum
        ConfigGS.visLogInfo(f"开始上报 cmd={hex(cmd)} visualType={ConfigGS.visualType} ID={ResultMsg.ID} FailNum={ConfigGS.FailNum}")
        if cmd == 0x82:
            print("0x82 send")
            if len(ConfigGS.msgCodeList) == 2 and len(ConfigGS.msgUpperHookList) == 6 and len(ConfigGS.msgBottomHookList) == 6 :
                for pt in ConfigGS.msgCodeList:
                    msgPt = Coordinates()
                    msgPt.x = round(pt['x']/10, 1)
                    msgPt.y = round(pt['y']/10, 1)
                    msgPt.z = round(pt['z']/10, 1)
                    msgPt.id = pt['id']
                    ResultMsg.Code.append(msgPt)
                for pt in ConfigGS.msgUpperHookList:
                    msgPt = Coordinates()
                    msgPt.x = round(pt['x']/10, 1)
                    msgPt.y = round(pt['y']/10, 1)
                    msgPt.z = round(pt['z']/10, 1)
                    ResultMsg.UpperHook.append(msgPt)
                for pt in ConfigGS.msgBottomHookList:
                    msgPt = Coordinates()
                    msgPt.x = round(pt['x']/10, 1)
                    msgPt.y = round(pt['y']/10, 1)
                    msgPt.z = round(pt['z']/10, 1)
                    ResultMsg.BottomHook.append(msgPt)
            else:
                ResultMsg.Results = False
                ResultMsg.Exception = ConfigGS.FailNum
                ResultMsg.State = 0
            print(ResultMsg)
            self.pub.publish(ResultMsg)
        elif cmd == 0x83:
            if len(ConfigGS.msgUpperHookList) == 2 and ConfigGS.visualType == 0:
                for pt in ConfigGS.msgUpperHookList:
                    msgPt = Coordinates()
                    msgPt.x = round(pt['x']/10, 1)
                    msgPt.y = round(pt['y']/10, 1)
                    msgPt.z = round(pt['z']/10, 1)
                    ResultMsg.UpperHook.append(msgPt)

            elif len(ConfigGS.msgBottomHookList) == 2 and ConfigGS.visualType == 1:
                for pt in ConfigGS.msgBottomHookList:
                    msgPt = Coordinates()
                    msgPt.x = round(pt['x']/10, 1)
                    msgPt.y = round(pt['y']/10, 1)
                    msgPt.z = round(pt['z']/10, 1)
                    ResultMsg.BottomHook.append(msgPt)
            else:
                ResultMsg.Results = False
                ResultMsg.Exception = ConfigGS.FailNum
                ResultMsg.State = 0
            print(ResultMsg)
            self.pub.publish(ResultMsg)

        elif cmd == 0x84 and ConfigGS.visualType == 0:
            print("0x84 publish")
            for pt in ConfigGS.msgGrabList:
                msgPt = Coordinates()
                msgPt.x = round(pt['x']/10, 1)
                msgPt.y = round(pt['y']/10, 1)
                msgPt.z = round(pt['z']/10, 1)
                ResultMsg.Grab.append(msgPt)
            ResultMsg.SpindlesNum = ConfigGS.spindlesCnt
            print(ResultMsg)
            self.pub.publish(ResultMsg)
        elif cmd == 0x84 and ConfigGS.visualType == 1:
            print("0x84 publish")
            for pt in ConfigGS.msgGrabList:
                msgPt = Coordinates()
                msgPt.x = round(pt['x']/10, 1)
                msgPt.y = round(pt['y']/10, 1)
                msgPt.z = round(pt['z']/10, 1)
                ResultMsg.Grab.append(msgPt)
            ResultMsg.SpindlesNum = ConfigGS.spindlesCnt
            print(ResultMsg)
            self.pub.publish(ResultMsg)
        elif cmd == 0x85:
            print("0x85 publish")
            for pt in ConfigGS.msgGrabList:
                msgPt = Coordinates()
                msgPt.x = round(pt['x']/10, 1)
                msgPt.y = round(pt['y']/10, 1)
                msgPt.z = round(pt['z']/10, 1)
                ResultMsg.Grab.append(msgPt)
            ResultMsg.SpindlesNum = ConfigGS.spindlesCnt
            print(ResultMsg)
            self.pub.publish(ResultMsg)
        elif cmd == 0x86:
            print("0x86 publish")
            for pt in ConfigGS.Location:
                msgPt = Coordinates()
                msgPt.x = round(pt['x']/10, 1)
                msgPt.y = round(pt['y']/10, 1)
                msgPt.z = round(pt['z']/10, 1)
                ResultMsg.Location.append(msgPt)
            ResultMsg.SpindlesNum = ConfigGS.spindlesCnt
            print(ResultMsg)
            self.pub.publish(ResultMsg)
        elif cmd == 0x87:
            print("0x87 send")
            if len(ConfigGS.msgCodeList) >= 1 :
                for pt in ConfigGS.msgCodeList:
                    msgPt = Coordinates()
                    msgPt.x = round(pt['x']/10, 1)
                    msgPt.y = round(pt['y']/10, 1)
                    msgPt.z = round(pt['z']/10, 1)
                    msgPt.id = pt['id']
                    ResultMsg.Code.append(msgPt)
            else:
                ResultMsg.Results = False
                ResultMsg.Exception = ConfigGS.FailNum
                ResultMsg.State = 0
            print(ResultMsg)
            self.pub.publish(ResultMsg)
        ConfigGS.visLogInfo(f"上报完成 cmd={hex(cmd)} Results={ResultMsg.Results} State={ResultMsg.State} Grab={len(ResultMsg.Grab)} Code={len(ResultMsg.Code)} UpperHook={len(ResultMsg.UpperHook)} BottomHook={len(ResultMsg.BottomHook)} Location={len(ResultMsg.Location)} SpindlesNum={ResultMsg.SpindlesNum} Exception={ResultMsg.Exception}")
        ConfigGS.realsenseMode = 0
        ConfigGS.realsenseExecEnd = False
        ConfigGS.realsenseExec = False

"""
函数名：RealsenseRun()  
Realsense主函数
"""
def RealsenseRun():
    cv2.destroyAllWindows()
    ConfigGS.realsenseStart()
    ConfigGS.visStart()
    print("ConfigGS.visStart()")
    ConfigGS.vis.start()
    print("RealsenseRun while True")
    while True:
        try:
            time.sleep(0.01)
        except Exception as e:
            ConfigGS.log.logger.info("RealsenseRun Error:" + str(e.args))
            cv2.destroyAllWindows()

def main():
    #VisulGS.testStr()
    ConfigGS.sysState()

    ConfigGS.loginit()
    rospy.init_node('visual_robot')
    defaultParam = {
        'useBag': False,
        'testSW': False,
        'testMode': 0x82,
        'testType': 0,
        'saveMode':False,
        'saveDepth':False,
        # shadow: legacy output + depth-led diagnostics; depth: use new output.
        'upperHookMode':'depth',
        'upperHookOptions':{'max_angle_deg':30.,'depth_max_mm':420.},
        'testCnt':10,
        'innerD': 120,
        'outsideD': 130,
        'objectD': 624,
        'spindlesHeight': 280,
        'dA':126.5,
        'dB':300,
        'dC':300
    }
    #defaultParam = [1,0,1]
    tempParam = rospy.get_param('~testParam', defaultParam)
    print("tempParam")
    print(tempParam)
    print("tempParam-")
    ConfigGS.testParam = {**defaultParam, **tempParam}
    print(ConfigGS.testParam)

    Thread(target=RealsenseRun, daemon=True).start()

    vgs = VisualGSNode()
    vgs.start()
    
if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        ConfigGS.log.logger.info("Main Error:" + str(e.args))
