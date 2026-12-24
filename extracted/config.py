#!/usr/bin/env python3
# coding:utf-8
#import rospy

import numpy as np
import configparser
import math
import yaml
import random
from ScaraDriver import SCARAConnect
from SetLink import SetLinks
import logging
from logging import handlers
import os
import time


"""
函数名：get_yaml_load()
功能  加载yaml文件
"""
def get_yaml_load(filename):
    with open(filename,'r', encoding='utf-8') as fp:
        file_data = fp.read()
        fp.close()
        data = yaml.load(file_data, Loader=yaml.FullLoader)
        print(data)
        return data

"""
函数名：reparam()
功能  获取参数列表
"""
# ---- 运动参数默认值（params.yaml 里没配时用这些，保持与改造前硬编码一致）----
speed = 10            # 全局速度（原 params.yaml 值）
jointSpeed = 80       # 关节速度 °/s      （原 links_action6 硬编码 80）
jointSpeedMax = 180   # 关节速度上限 °/s  （V6 4.5.4：J1~J4 上限 180，J5/J6 上限 200）
jointAcc = 360        # 关节加速度 °/s²   （原 WayPointEx2 硬编码 360）
lineSpeed = 1000      # 直线默认速度 mm/s （原 ActionSingle 调用 links_action4 传 1000）
lineAcc = 2500        # 直线加速度 mm/s²  （原 WayPointEx1 硬编码 2500）
radius = 50           # 过渡半径 mm       （原硬编码 50）
pathSpeedRatio = 1.0  # 轨迹速度比 0.01~1
pathRadius = 50       # 轨迹过渡半径 mm >0
linearMaxVel = 2000   # 控制器直线速度上限 0~2000（V6 4.5.6，默认 2000）
override = 0.3        # 全局速度比 0.01~1 （原 velocity1() 硬编码 0.3）
useNewPath = True     # True=V6 新轨迹指令集，False=旧 StartPushMovePath 流程


def reparam():
    global RCSServerHost, RCSServerPort
    global ServerHost, ServerPort
    global ScaraHost, ScaraPort
    global RobotStatus#机器人状态
    global HeartbeatCycle, DEBUG
    global speed#全局速度
    global jointSpeed, jointAcc, lineSpeed, lineAcc, radius
    global pathSpeedRatio, pathRadius, linearMaxVel, override, useNewPath
    global jointSpeedMax

    try:
        #with open('params.yaml', 'r') as file:
            #params = yaml.safe_load(file)
        params = get_yaml_load('/home/jyagv/jyznrobot_ws/src/amr_robot/src/params.yaml')
        #params = get_yaml_load('params.yaml')
        DEBUG = params['DEBUG']
        RCSServerHost = params['RcstcpServer']['host']#RCSIP
        RCSServerPort = params['RcstcpServer']['port']#RCS端口


        ServerHost = params['tcpServer']['host']#上位机IP
        ServerPort = params['tcpServer']['port']#上位机端口
        HeartbeatCycle = params['tcpServer']['heartbeat']

        ScaraHost = params['SCARAServer']['host']#机械臂IP
        ScaraPort = params['SCARAServer']['port']#机械臂端口
        speed = params['SCARAServer']['speed']#全局速度
        # 运动参数（缺省则保留模块默认值）
        scara = params.get('SCARAServer', {})
        jointSpeed = scara.get('jointSpeed', jointSpeed)
        jointSpeedMax = scara.get('jointSpeedMax', jointSpeedMax)
        jointAcc = scara.get('jointAcc', jointAcc)
        lineSpeed = scara.get('lineSpeed', lineSpeed)
        lineAcc = scara.get('lineAcc', lineAcc)
        radius = scara.get('radius', radius)
        pathSpeedRatio = scara.get('pathSpeedRatio', pathSpeedRatio)
        pathRadius = scara.get('pathRadius', pathRadius)
        linearMaxVel = scara.get('linearMaxVel', linearMaxVel)
        override = scara.get('override', override)
        useNewPath = bool(scara.get('useNewPath', useNewPath))

        RobotStatus = [params['Information']['softwareversion']]#软件版本
        print(RobotStatus)
        print(speed)
    except  Exception as e:
        print("读取参数失败，请检查配置文件" + str(e.args))

"""
函数名：scaraStart()
功能  启动机械臂线程
"""
def scaraStart():
    global grabState#夹取状态：false无动作；true夹取完成
    global stackState#码垛状态：false无动作；true码垛完成
    global moveState#移动状态：false无动作；true移动完成
    global gripState#机械臂夹爪状态：false松夹爪；true夹取
    global tranh #过渡点的默认高度
    
    global rTime#接收消息延时
    global currentPos#当前坐标
    global currentaxle#当前坐标(轴)
    global scaraState#机械臂状态：0无动作；1工作中；2停止
    global links#指令集
    global setLinks#指令集操作
    global scara#机械臂通信
    global rTimeErr#超时计数
    global recvTag#接收标志
    global manageConn
    global action#机械臂动作
    global action1#上纱动作流程
    global POS_barcode
    global POS_bearing
    global plc
    global database
    global count
    global rcs

    global camera_py    #相机偏移
    global gripper_py   #夹爪偏移
    global limitH1      #机械臂限高
    global limitH2      #机械臂限低

    global ID1        #二维码ID1
    global ID2        #二维码ID2
    global parameter  #识别上下挂钩
    global SpindleID  #纱锭ID
    global parameter1 #纱锭内径
    global parameter2 #纱锭外径
    global parameter3 #纱锭高度
    
    global recognition_QR #二维码坐标（2个）
    global Hooks_upper   #上挂钩向量
    global Hooks_lower   #下挂钩向量
    global putPos1 #挂钩有无纱
    global putPos#挂钩向量
    global spindle_coordinate#全局纱锭坐标
    global count1#识别全局纱锭的纱锭个数
    global spindle_coordinate1 #识别空位坐标
    global count2 #空位个数
    global SingleSpindle#单个纱锭
    global SingleSpindle1#下纱空纱筒
    global RotationMatrix#旋转矩阵
    
    global poss_zb
    global poss_gj #连贯动作的世界转关节
    global count6 #识别到的纱锭可放置个数
    global currentNumber  #RCS通讯

    global idantResult
    idantResult = []

    grabState = False
    stackState = False
    moveState = False
    gripState = False
    tranh=1650
    rTime = 5
    rTimeErr = 0
    currentPos = []
    currentaxle = []
    scaraState = 0

    links = list()
    
    

 
    ID1 = 0
    ID2 = 0
    SpindleID = 0
    parameter1 = 0
    parameter2 = 0
    recvTag = 0
    action = 0
    action1 = 1
    POS_barcode = {'x':0,'y':0,'z':0,'u':0,'v':0,'w':0}
    currentNumber = ""

    spindle_coordinate = []
    SingleSpindle = []
    putPos = []
    count6 = 0
    poss_zb = []
    poss_gj = ""
    
    RotationMatrix = np.array([[-0.01555374,-0.982044912,0.020722822],
                               [-0.991491222,0.012899162,0.016916471],
                               [-0.022411048,-0.007413829,-0.966730858]])


class Logger(object):
    level_relations = {
        'debug':logging.DEBUG,
        'info':logging.INFO,
        'warning':logging.WARNING,
        'error':logging.ERROR,
        'crit':logging.CRITICAL
    }#日志级别关系映射

    def __init__(self,filename,level='info',when='D',backCount=3,fmt='【%(asctime)s】  %(message)s'):#- %(pathname)s[line:%(lineno)d] - %(levelname)s:
        self.logger = logging.getLogger(filename)
        format_str = logging.Formatter(fmt)#设置日志格式
        self.logger.setLevel(self.level_relations.get(level))#设置日志级别
        sh = logging.StreamHandler()#往屏幕上输出
        sh.setFormatter(format_str) #设置屏幕上显示的格式
        th = handlers.TimedRotatingFileHandler(filename=filename,when=when,backupCount=backCount,encoding='utf-8')#往文件里写入#指定间隔时间自动生成文件的处理器
        #实例化TimedRotatingFileHandler
        #interval是时间间隔，backupCount是备份文件的个数，如果超过这个个数，就会自动删除，when是间隔的时间单位，单位有以下几种：
        # S 秒
        # M 分
        # H 小时、
        # D 天、
        # W 每星期（interval==0时代表星期一）
        # midnight 每天凌晨
        th.setFormatter(format_str)#设置文件里写入的格式
        self.logger.addHandler(sh) #把对象加到logger里
        self.logger.addHandler(th)

def loginit():
    global log
    basedir = os.path.abspath(os.path.dirname(__file__))
    log_path = os.path.join(basedir, 'logs' )  # 日志根目录 ../logs/
    if not os.path.exists(log_path):
        os.mkdir(log_path)
    log_filename = time.strftime("%F") + '.log'
    log_name = os.path.join(log_path,log_filename)
    log = Logger(log_name,level='debug')
