#!/usr/bin/env python3
# coding:utf-8
import subprocess
import rospy

import copy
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
from ActionSingle_fan import *
from remoteControlRobot import JoySubscriber
#from upperConnectRCS import UpperConnectRCS
from upperConnectROS import UpperConnectROS
#from upperConnectRCS import Status
from upperConnectVisual import upperConnectVisual



class Business(threading.Thread):
    def __init__(self):
        super().__init__(name="MainRun")
        config.scaraStart()
        self.lock = threading.Lock()
        self.scara = SCARAConnect(config.ScaraHost, config.ScaraPort)
        self.scara.start()
        self.ucv = upperConnectVisual()
        self.ucv.start()
        self.singleAction = SingleAction(self.scara, self.ucv)
        self.singleAction.start()
        self.singleAction_fan = SingleAction2(self.scara, self.ucv)
        self.singleAction_fan.start()

        # === 关键修改：使用新的 UpperConnectRCS ===
        self.task_queue = queue.Queue()
        print(self.task_queue)
        #self.ucr = UpperConnectRCS(port=8888, task_queue=self.task_queue)
        self.ucr = UpperConnectROS(task_queue=self.task_queue)
        self.ucr.start()
        print("ROS启动成功")
        # ======================================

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

    def _abort_on_fault(self, project, task_name, result):
        """动作层返回失败或任何机械臂故障时的统一处理：
        上报错误并锁定 Error，保持机械臂当前故障状态，不回报任务完成，终止业务线程等人工处理。
        这样可以避免 RCS 把任务当成功完成而让 AMR 在机械臂异常状态下继续前进。"""
        if isinstance(result, dict):
            code = result.get('code', -1)
        else:
            try:
                code = result[2]
            except Exception:
                code = -1
        msg = ("{} 任务未完成: 机械臂异常/运动故障 code={}，已上报故障并锁定Error状态；机械臂保持当前故障位姿，"
               "禁止小车前进与自动回零，请现场处理机械臂报警后重启程序").format(task_name, code)
        config.log.logger.info("!!! " + msg)
        try:
            rospy.logerr(msg)
        except Exception:
            pass
        self.ucr.report_fault(code, msg, number=0)
        self.ucr.CurrentStatus = "Error"
        # 不调用 robotInit()，保留 singleAction.fault_latched / scara 报警状态，等待人工处理

    def _check_cancelled(self, task_name):
        """RCS 取消闸门：本任务因取消而终止时不报故障、不报完成，只记一行日志并结束。
        取消是正常操作，不能触发 fault_locked，否则会锁死后续任务。"""
        if getattr(self.singleAction, 'last_cancelled', False):
            config.log.logger.info("{} 已被 RCS 取消，本次任务不回报完成/故障".format(task_name))
            self.singleAction.last_cancelled = False
            self.ucr.set_idle()
            return True
        return False

    def _check_action_fault(self, project, task_name):
        """所有任务入口统一故障闸门：只要 ActionSingle 记录了运动故障或故障锁存，
        立即上报故障并终止业务线程，绝不进入后续『完成』上报流程。"""
        fault = getattr(self.singleAction, 'last_motion_fault', None)
        latched = getattr(self.singleAction, 'fault_latched', False) or getattr(self.ucr, 'fault_locked', False)
        if fault is not None or latched:
            if fault is None:
                fault = {'code': -1, 'explain': 'fault_latched', 'stage': 'unknown'}
            self._abort_on_fault(project, task_name, fault)
            return True
        return False

    """ 
    业务线程
    """
    def run(self):
        #self.stateThread.start()
        # 开机自启时机械臂 TCP 可能还没连上，先等连接就绪，避免 robotInit 发指令报错
        while not rospy.is_shutdown() and not self.scara.connected:
            config.log.logger.info('waiting before robotinit... connected={}'.format(self.scara.connected))
            time.sleep(2)
        if rospy.is_shutdown():
            return
        time.sleep(1)
        
        pos_mren = []
        poss = []
        flag = True
        config.links = []
        #robotInit()
        flag2 = 1
        link = []
        ssdds = 0
        print("业务启动")
        self.singleAction.monivisual(link)
        print("业务启动2")
        #self.singleAction.visual()
        current_vector = self.singleAction.robotInit()
        print("业务启动3")
        print("========== 程序启动, 当前版本: 12.22A ==========")
        # 控制信号改为“边沿触发”打印：RCS 取消/暂停后状态会一直保持，
        # 原来每轮循环都打印一次（取消 0.1s / 暂停 0.5s 一轮），取消后日志会无限刷屏。
        _emergency_logged = False
        _cancel_logged = False
        _pause_logged = False

        while not rospy.is_shutdown():
            # 检查控制信号（暂停/取消/急停）
            ctrl = self.ucr.get_control_flags()
            if ctrl['emergency']:
                if not _emergency_logged:
                    rospy.logerr("Emergency stop! Halting all actions.")
                    _emergency_logged = True
                # TODO: 调用机械臂急停接口
                time.sleep(1)
                continue
            _emergency_logged = False

            if ctrl['cancel']:
                if not _cancel_logged:
                    rospy.loginfo("Task canceled by RCS.")
                    _cancel_logged = True
                # 置位取消事件：正在执行的动作层会在下一个状态机检查点抛出 TaskCancelled 立即停下
                try:
                    self.singleAction.request_cancel()
                except Exception:
                    pass
                self.ucr.set_idle()
                time.sleep(0.1)
                continue
            _cancel_logged = False
            # 取消已解除：清掉取消事件，避免影响下一个任务
            try:
                if getattr(self.singleAction, 'cancel_evt', None) is not None and self.singleAction.cancel_evt.is_set():
                    self.singleAction.clear_cancel()
            except Exception:
                pass

            if ctrl['pause']:
                if not _pause_logged:
                    rospy.loginfo("Task paused, waiting...")
                    _pause_logged = True
                time.sleep(0.5)
                continue
            _pause_logged = False

            try:
                # 从新 RCS 服务器获取任务
                project = self.task_queue.get(timeout=0.1)
            except queue.Empty:
                time.sleep(0.01)
                continue

            try:
                rospy.loginfo(f"Processing task: {project['task']['TaskType']} ID: {project['number']}")
                self.singleAction.last_motion_fault = None
                try:
                    self.singleAction.clear_cancel()
                except Exception:
                    pass
                if project['task']['TaskType'] == 0:
                    kwargs = {'act_status':2,'arm_status':1,'number':0}
                    self.ucr.update_status(kwargs)
                    vector = current_vector["vector300"]
                    euler = current_vector["euler300"]
                    current_vector,ccc,number_3 =self.singleAction.tray_platform(vector,euler,project['task']['count'],250,project['task']['materialID']) 
                    if self._check_cancelled("取纱锭(QSD)"):
                        return
                    if self._check_action_fault(project, "取纱锭(QSD)"):
                        return
                    current_vector = self.singleAction.robotInit()
                    data = {
                            "result": "pass",
                            "codeList":[],
                            "count":project['task']['count'],
                            "palletInformation":project['task']['palletInformation']
                            }
                    link = {'number':project['number'],'data':data,'type':"taskStartFeedback",'typeID':"11",'buttonName':"feedback"}
                    #time.sleep(3)
                    #self.ucr.feedback(link)                        
                    if self._check_cancelled("任务完成上报前"):
                        return
                    if self._check_action_fault(project, "任务完成上报前"):
                        return
                    self.ucr.CurrentStatus = "Idle"
                    if ccc == 0:
                        kwargs = {'act_status':4,'arm_status':0,'number':number_3,'stateList':"empty"}
                    else:
                        kwargs = {'act_status':4,'arm_status':0,'number':number_3,'stateList':"half_full"}
                    self.ucr.update_status(kwargs)
                
                if project['task']['TaskType'] == 1:
                    kwargs = {'act_status':2,'arm_status':1,'number':0}
                    self.ucr.update_status(kwargs)
                    vector = current_vector["vector300"]
                    euler = current_vector["euler300"]
                    #putlist = project['task']['endAddress'][0]['buffList']
                
                    result = self.singleAction.platform_Yarn(vector,euler,3,120,project,project['task']['materialID']) 
                    if result[0] == False:
                        self._abort_on_fault(project, "挂纱(SS)", result)
                        return
                    if self._check_cancelled("挂纱(SS)"):
                        return
                    if self._check_action_fault(project, "挂纱(SS)"):
                        return
                    current_vector = result[1]
                    print(project['task']['gsMode'])
                    #current_vector = self.singleAction.robotInit()

                
                    res = "pass"
                    codeList = []
                    count = 0
                    platformCount = 0
                    if result[0] == False:
                        res = "fail"
                        codeList.append(result[2])
                    if result[0] == True:
                        res = "pass"
                        count = len(result[2])
                        platformCount = result[3]
                    pallet1 = {
                        "location" :"AMR01",
                        "number" :"AMR01",
                        "fuction":"platform",
                        "count":platformCount,
                        "stateList": ["empty"],
                        "countList":[platformCount],
                        "Lock":"false"
                        }
                    if result[0] == True and result[3] == 0:
                        pallet1['stateList'] = ["empty"]
 
                    pallet2 = {
                        "location" :"HOOK",
                        "number" :"HOOK",
                        "fuction":"hook",
                        "count":0,
                        "stateList": ["empty"],
                        "countList":[result[2]],
                        "Lock":"false"
                        }
                    if result[0] == True and len(result[2]) == 0:
                        pallet2['stateList'] = ["empty"]
                        pallet2['count'] = result[2]

                    palletList = []
                    palletList.append(pallet1)
                    palletList.append(pallet2)
                
                    data = {
                            "result": res,
                            "codeList": codeList,
                            "count":count,
                            #"palletInformation":project['task']['palletInformation']
                            "palletInformation":palletList
                            }
                    if result[0] == False:
                        data['palletInformation'] = project['task']['palletInformation']

                    print(codeList)
                    link = {'number':project['number'],'data':data,'type':"taskStartFeedback",'typeID':"11",'buttonName':"feedback"}
                    #time.sleep(3)
                
                    #self.ucr.feedback(link)                        
                    # 回零提前到“完成上报”之前：回零若发生故障，下面闸门会拦下并上报故障，不会先报完成再失败
                    current_vector = self.singleAction.robotInit()
                    if self._check_cancelled("任务完成上报前"):
                        return
                    if self._check_action_fault(project, "任务完成上报前"):
                        return
                    self.ucr.CurrentStatus = "Idle" 
                    kwargs = {'act_status':4,'arm_status':0,'number':project['task']['count']}
                    self.ucr.update_status(kwargs)
                           
                if project['task']['TaskType'] == 2:
                    kwargs = {'act_status':2,'arm_status':1,'number':0}
                    self.ucr.update_status(kwargs)
                    vector = current_vector["vector300"]
                    euler = current_vector["euler300"]
                    result =self.singleAction.Yarn_platform(vector,euler,ssdds,120,project,project['task']['materialID'])
                    if result[0] == False:
                        self._abort_on_fault(project, "下纱(XX)", result)
                        return
                    if self._check_cancelled("下纱(XX)"):
                        return
                    if self._check_action_fault(project, "下纱(XX)"):
                        return
                    current_vector = result[1]
                
                    res = "pass"
                    codeList = []
                    count = 0
                    platformCount = 0
                    if result[0] == False:
                        res = "fail"
                        codeList.append(result[2])
                    if result[0] == True:
                        res = "pass"
                        count = len(result[2])
                        platformCount = result[3]
                    pallet1 = {
                        "location" :"AMR01",
                        "number" :"AMR01",
                        "fuction":"platform",
                        "count":platformCount,
                        "stateList": ["empty"],
                        "countList":[platformCount],
                        "Lock":"false"
                        }
                    if result[0] == True and result[3] == 0:
                        pallet1['stateList'] = ["empty"]

                    pallet2 = {
                        "location" :"HOOK",
                        "number" :"HOOK",
                        "fuction":"hook",
                        "count":0,
                        "stateList": ["empty"],
                        "countList":[result[2]],
                        "Lock":"false"
                        }
                    if result[0] == True and len(result[2]) == 0:
                        pallet2['stateList'] = ["empty"]
                        pallet2['count'] = result[2]

                    palletList = []
                    palletList.append(pallet1)
                    palletList.append(pallet2)

                    current_vector = self.singleAction.robotInit()

                    data = {
                            "result": res,
                            "codeList": codeList,
                            "count":count,
                            #"palletInformation":project['task']['palletInformation']
                            "palletInformation":palletList
                            }

                    if result[0] == False:
                        data['palletInformation'] = project['task']['palletInformation']

                    link = {'number':project['number'],'data':data,'type':"taskStartFeedback",'typeID':"11",'buttonName':"feedback"}
                    time.sleep(3)
                
                    #self.ucr.feedback(link)   
                    if ssdds == 0:          
                        ssdds = result[4]   
                    else :
                        ssdds = 0
                    if self._check_cancelled("任务完成上报前"):
                        return
                    if self._check_action_fault(project, "任务完成上报前"):
                        return
                    self.ucr.CurrentStatus = "Idle"  
                    kwargs = {'act_status':4,'arm_status':0,'number':project['task']['count']}
                    self.ucr.update_status(kwargs)
                 
                if project['task']['TaskType'] == 3:
                    kwargs = {'act_status':2,'arm_status':1,'number':0}
                    self.ucr.update_status(kwargs)
                    vector = current_vector["vector300"]
                    euler = current_vector["euler300"]
                    current_vector =self.singleAction.platform_tray(vector,euler,3,200,project['task']['materialID']) 
                    if self._check_cancelled("回收纱筒(HSST)"):
                        return
                    if self._check_action_fault(project, "回收纱筒(HSST)"):
                        return
                    current_vector = self.singleAction.robotInit()
                    data = {
                            "result": "pass",
                            "codeList":[],
                            "count":project['task']['count'],
                            "palletInformation":project['task']['palletInformation']
                            }
                    link = {'number':project['number'],'data':data,'type':"taskStartFeedback",'typeID':"11",'buttonName':"feedback"}
                    time.sleep(3)
                    #self.ucr.feedback(link)                        
                    if self._check_cancelled("任务完成上报前"):
                        return
                    if self._check_action_fault(project, "任务完成上报前"):
                        return
                    self.ucr.CurrentStatus = "Idle"     
                    kwargs = {'act_status':4,'arm_status':0,'number':project['task']['count']}
                    self.ucr.update_status(kwargs)        
                                                           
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
            except Exception as e:
                try:
                    config.log.logger.info("!!! 任务未捕获异常，上报故障并终止: " + str(e))
                except Exception:
                    pass
                if self._check_cancelled("任务异常"):
                    return
                self._abort_on_fault(project, "任务异常", {"code": -1, "explain": str(e), "stage": "Business"})
                return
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
    config.log.logger.info("========== 程序启动, 当前版本: 12.22A ==========")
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
