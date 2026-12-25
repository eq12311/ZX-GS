#!/usr/bin/env python3
# coding:utf-8
import rospy

import config
import copy
from sys import byteorder
import numpy as np
import math
from _socket import *
from threading import Thread ,Timer
import datetime
import time
import Tmodule
import threading
from ScaraDriver import *
from SetLink import *
from serialdemo import serialdemo
from calculation import calculation
#from msilib.schema import SelfReg


class SingleAction(threading.Thread):
    def __init__(self,scara,ucv):
        threading.Thread.__init__(self, name="SingleAction")
        self.lock = threading.Lock()
        self.stepEnble = True
        self.actionState = True
        self.scara = scara
        self.ucv = ucv
        self.idantResult = []
        self.links = []
        self.vector1000 = [] #纱锭放置位
        self.vector1001 = [] #挂纱过渡点
        self.euler1000 = []#挂纱姿态
        self.vector1002 = [] #挂纱点
        self.setLinks=SetLinks()

        self.camera_T = np.array([10.7265,31.01775,246.807]) # 相机偏移
        self.clamp_T1 = np.array([200,-0.2,135.39]) #夹爪偏移
        self.clamp_T2 = np.array([304.234,-0.2,180.39]) #夹爪偏移
        #self.clamp_T = np.array([187.244,-0.907,115.551]) #夹爪偏移
        self.RotationMatrix = np.array([[0.004103,-0.01881,1.012591],[-1.02598,-0.0005,-0.00259],[-0.0043,-1.01527,-0.01837]]) # 旋转矩阵
        self.cal = calculation(self.RotationMatrix)

        self.allSpindle = []
        self.singleSpindle = []

        self.upHooks = []
        self.bottomHooks = []
        self.serialdemo = serialdemo()


    def run(self):
        while not rospy.is_shutdown():
            if self.stepEnble:
                link = self.getStep()
                if link != False:
                    self.executionStep(link)        
            time.sleep(0.01)

    def getStep(self):
        try:
            if len(self.links) == 0:
                return False
            for link in self.links:
                if link['State'] == True:
                   return link
            return False
        except Exception as e:
            config.log.logger.info('SCARA Error:' + str(e.args))

    """
        函数名：SendSCARA()  
        发送指定数据和对应动作处理
    """
    def executionStep(self,link):
        if link == None:
            return
        #if link == None:
        #    return
        #0计数器确认位置；
    # 确认位置
        if link['typeID'] == 0:
            if self.scara.GetPostion():
                link['State'] = False
    #夹爪使能1
        if link['typeID'] == 1:
            if self.serialdemo.WriteHoldingRegistersk1():
                link['State'] = False
    #夹爪使能2
        if link['typeID'] == 2:
            if self.serialdemo.WriteHoldingRegistersk2():
                link['State'] = False            
    #打开夹爪
        if link['typeID'] == 3:
            if self.serialdemo.WriteHoldingRegistersk():
                link['State'] = False            
    #关闭夹爪serialdemo
        if link['typeID'] == 4:
            if self.serialdemo.WriteHoldingRegistersg():
                link['State'] = False
    #开始
        if link['typeID'] == 5:
            if self.scara.GrpEnable():
                link['State'] = False
    #结束
        if link['typeID'] == 6:
            if self.scara.GrpDisable():
                link['State'] = False            
    #世界转关节
        if link['typeID'] == 7:
            link['pos1'] = config.currentaxle
            if self.scara.WayPointEx30(link):
                link['State'] = False
    # 初始化轨迹
        if link['typeID'] == 8:
            if self.scara.WayPointEx31(link):
                link['State'] = False
    #下发坐标
        if link['typeID'] == 9:
            link['pos'] = config.poss_zb
            if self.scara.WayPointEx32(link):
                link['State'] = False
    # 开始计算轨迹
        if link['typeID'] == 10:
            if self.scara.WayPointEx33():
                link['State'] = False
    # 是否完成计算
        if link['typeID'] == 11:
            if self.scara.WayPointEx34():
                link['State'] = False           
    # 启动轨迹
        if link['typeID'] == 12:
            if self.scara.WayPointEx35():
                link['State'] = False
    # 轨迹运行状态
        if link['typeID'] == 13:
            if self.scara.ReadRobotState1():
                link['State'] = False
    # 延时
        if link['typeID'] == 14:
            if self.scara.yshi1():
                link['State'] = False
            
    # 世界坐标移动
        if link['typeID'] == 15:
            if self.scara.WayPointEx1(link):
                link['State'] = False
    # 关节坐标移动
        if link['typeID'] == 16:
            if self.scara.WayPointEx2(link):
                link['State'] = False
                
    # 设置最高速度
        if link['typeID'] == 17:
            if self.scara.velocity():
                link['State'] = False
                
   # 设置速度比
        if link['typeID'] == 18:
            if self.scara.velocity1():
                link['State'] = False
                
   # 连贯动作的世界转关节
        if link['typeID'] == 19:
            link['pos1'] = config.currentaxle
            if self.scara.WayPointEx3(link):
                link['State'] = False
                
   # 连贯动作的世界转关节 (关节坐标移动)
        if link['typeID'] == 20:
            link['pos'] = config.poss_gj
            if self.scara.WayPointEx2(link):
                link['State'] = False
                    
    #视觉识别
        if link['typeID'] == "links_visulIdent":
            resule,self.idantResult = self.ucv.vis_commuications(link)
            #resule,self.idantResult = self.monivisual(link)
            if  resule and self.idantResult.Exception == 0 :
                link['State'] = False


    def robotInit(self):
        action = 0
        while config.moveState != True:
            if self.actionState == True:
                if action == 0:  #初始化与上电回零
                    if self.getStep() == False: 
                        self.links = self.setLinks.linkstar()
                        action = 1
                        print("+---------------")
                        self.ucv.pubTest()
                        print("----------------")
                        
                
                if action == 1:#回零
                    if self.getStep() == False: 
                        vector = [-71,-636,302]
                        euler =  { 'u':0, 'v':90, 'w':-90}
                        poss = {'x':-98.727,'y':-8.816,'z':121.077,'u':-192.226,'v':39.226,'w':-170}
                        #poss = {'x':81.273,'y':8.816,'z':-121.077,'u':-13.914,'v':39.226,'w':-170}
                        vector1 = [config.currentPos[0],config.currentPos[1],config.currentPos[2]]
                        euler1 = { 'u':config.currentPos[3], 'v':config.currentPos[4], 'w':config.currentPos[5]}
                        poss2 = config.currentaxle
                        action = 2

                if action == 2:  #回初始位置
                    if self.getStep() == False: 

                        current_vector = self.Power_on_return_to_zero1(poss,vector,euler)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        action = 3
                if action == 3:
                    if self.getStep() == False: 
                        a = {"vector300":vector300,"euler300":euler300}
                        return a
    
    def stopAction(self,mode):
        if mode == 0:
            self.actionState = False
        if mode == 1:
            self.stepEnble = False
            self.actionState = False

    def continueAction(self,mode):
        if mode == 0:
            self.actionState = True
        if mode == 1:
            self.stepEnble = True
            self.actionState = True




    def visual(self,number = "VISUAL"):
        #MODE功能码 ID流水号 InnerD内径 OutsideD外径 SpindlesId纱锭类型ID SpindlesHeight识别高度 BarcodeLeft左二维编号 BarcodeRight右二维码编号
        #self.links += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 0,ID = number,InnerD = 120,OutsideD = 130,SpindlesId = 0,SpindlesHeight = 300,CameraHeight = 924)#识别全局纱锭
        #self.links += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 1,ID = number,InnerD = 120,OutsideD = 130,SpindlesId = 1,SpindlesHeight = 300,CameraHeight = 924)#识别单个纱锭
        self.links += self.setLinks.links_visulIdent(Mode = 0x82,ID = number,BarcodeLeft =25,BarcodeRight = 26)#识别二维码
        self.links += self.setLinks.links_visulIdent(Mode = 0x83,visualType = 0,ID = number)#识别识别上挂钩
        self.links += self.setLinks.links_visulIdent(Mode = 0x83,visualType = 1,ID = number)#识别下挂钩
        self.links += self.setLinks.links_visulIdent(Mode = 0x86,ID = number)#识别放置位置
        self.links += self.setLinks.links_visulIdent(Mode = 0x85,ID = number,InnerD = 70,OutsideD = 250,SpindlesId = 1)#识别纱筒

    def PalletToPlatform(self):#托盘到载台
        time.sleep(0.01)
    def PlatformToHook(self):#载台到挂钩
        time.sleep(0.01)
    def HookToPlatform(self):#挂钩到载台
        time.sleep(0.01)
    def PlatformToPallet(self):#载台到托盘
        time.sleep(0.01)

    #从托盘抓纱到载台动作组
    def tray_platform(self,vector300,euler300,project,parameter3):
        action1 = 0
        while config.moveState != True:
            if action1 == 0:#初始化
                if self.getStep() == False: 
                    number_1 = 0
                    locations = []
                    number_2 = 0
                    grabs = []
                    number_3 = 0  #放纱个数
                    action1 = 1
                    limitH1 = 9999999
                    limitH2 = parameter3+230
                
            if action1 == 1:#识别载台中的空/满（2个看点）
                if self.getStep() == False: 
                    poss2 = config.currentaxle
                    if number_1 == 0:
                        vector1 = [-45,-570,540]
                        euler1 =  { 'u':0, 'v':90, 'w':-90}
                        current_vector = self.object_empty(vector300,euler300,poss2,vector1,euler1,limitH1,limitH2,parameter3)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    else :
                        vector1 = [-45,-321,540]
                        euler1 =  { 'u':0, 'v':90, 'w':-90}
                        current_vector = self.object_empty(vector300,euler300,poss2,vector1,euler1,limitH1,limitH2,parameter3)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    number_2 = 0
                    action1 = 2
                
            if action1 == 2:#计算空位置所在坐标
                if self.getStep() == False: 
                    for i in self.idantResult.Location:
                        location_vis = np.array([i.x,i.y,i.z])
                        location_real = self.cal.GetRealPoint(vector1,location_vis,euler1,self.camera_T)
                        vector30 = [-29,-658]
                        if location_real[1]<-939:
                            continue
                        if location_real[1]>-357:
                            continue    
                       
                        if location_real[0] < -200:                                
                            continue
                        if location_real[0] > 200:
                            continue
                        locations.append(location_real)
                        config.log.logger.info("放置位置法兰盘"+":"+str(location_real)) 
                        config.log.logger.info("放置识别点与偏移"+":"+str(vector1)+str(location_vis)) 
                    if number_1 == 0:
                        action1 = 1
                        number_1 += 1
                    else :
                        locations = self.cal.GetOneList(locations,100)
                        config.log.logger.info("放置点"+":"+str(vector1)+str(locations)) 
                        action1 = 4
                    
            if action1 == 3:#看载台第一个纱锭放位
                if self.getStep() == False: 
                    poss2 = config.currentaxle
                    vector3 = [-51,-26,670]
                    euler3 =  { 'u':161, 'v':-62, 'w':-16}
                    current_vector = self.recovery(vector300,euler300,poss2,vector3,euler3,limitH1,limitH2)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    action1 = 4
                
            if action1 == 4:#托盘空满（2个看点）
                if self.getStep() == False: 
                    poss2 = config.currentaxle
                    vector4 = [181,555,540]
                    euler4 =  { 'u':-90, 'v':90, 'w':0}
                    current_vector = self.object_empty2(vector300,euler300,poss2,vector4,euler4,limitH1,limitH2)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    action1 = 5
            if action1 == 5:#计算纱锭粗略坐标
                if self.getStep() == False: 
                    for i in self.idantResult.Grab:
                        grab_vis = np.array([i.x,i.y,i.z])
                        grab_real = self.cal.GetRealPoint(vector4,grab_vis,euler4,self.camera_T)
                        grabs.append(grab_real)
                        
                    #grabs = self.cal.GetOneList( grabs,100)
                    config.log.logger.info("放纱坐标"+":"+str(len(grabs))+":"+str(grabs))
                    action1 = 6

            if action1 == 6:#识别纱锭精确位置
                if self.getStep() == False: 
                    poss2 = config.currentaxle
                    if len(grabs) > 0 and len(locations) > 0:
                        if number_3 == 0:
                            twice_euler = euler4
                            twice_point = self.cal.GetTwiceIdentPoint2(grabs[0],self.camera_T,twice_euler,np.array([0,-50,350]))
                        
                            current_vector = self.single_yarn(vector300,euler300,poss2,twice_point,twice_euler,limitH1,limitH2)
                            vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                            euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        else :
                            twice_euler = euler4
                            twice_point = self.cal.GetTwiceIdentPoint2(grabs[0],self.camera_T,twice_euler,np.array([0,-50,350]))
                        
                            current_vector = self.single_yarn3(vector300,euler300,poss2,twice_point,twice_euler,limitH1,limitH2)
                            vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                            euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    
                        action1 = 7
                    else :
                        action1 = 999
                
            if action1 == 7:#抓放纱
                if self.getStep() == False: 
                    i = self.idantResult.Grab[0]

                    get_vis = np.array([i.x,i.y,i.z])
                    get_real = self.cal.GetRealPoint(twice_point, get_vis,twice_euler,self.camera_T)
                    get_point = self.cal.GetThePinchPoint(get_real,twice_euler,self.clamp_T1)
                    get_point[2] = get_point[2] + 20
                    
                    location_put = locations[0]
                    vector30 = [-29,-648]
                    if location_put[1] > vector30[1]:
                        if location_put[0] < vector30[0]:
                            put_euler = { 'u':0, 'v':90, 'w':-180}
                        else:
                            put_euler = { 'u':0, 'v':90, 'w':0}
                    else:
                        put_euler = { 'u':0, 'v':90, 'w':-90}
                    put_point = self.cal.GetThePinchPoint(location_put,put_euler,self.clamp_T1)
                    put_point[2] = put_point[2] + 15
                        
                    grabs.remove(grabs[0])
                    locations.remove(locations[0])


                    config.log.logger.info("抓纱坐标"+str(number_3+1)+":"+str(get_point))
                    config.log.logger.info("抓纱姿态"+str(number_3+1)+":"+str(euler4))
                    config.log.logger.info("抓纱偏移"+str(number_3+1)+":"+str(get_vis))
                    config.log.logger.info("放纱坐标"+str(number_3+1)+":"+str(put_point))
                    config.log.logger.info("放纱姿态"+str(number_3+1)+":"+str(put_euler))
                
                    current_vector = self.grab2(vector300,euler300,get_point,euler4,put_point,put_euler,limitH1,limitH2)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                
                    action1 = 6
                    number_3 += 1
                
            if action1 == 8:#看载台第N个纱锭放位
                if self.getStep() == False: 
                    if number_3  < len(get_point) and number_3  < len(put_point):
                        vector3 = [0,0,0]
                        euler3 =  { 'u':0, 'v':90, 'w':0}
                        current_vector = self.platform_place(vector300,euler300,vector3,euler3,config.limitH1,359)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        action1 = 5
                    else :
                        action1 = 999

            if action1 == 999:#看载台第N个纱锭放位
                if self.getStep() == False: 
                    vector1_1 =Tmodule.Assembly(vector300,euler300)
                    a = {"vector300":vector300,"euler300":euler300}
                    return a

    #从载台抓纱到纱勾动作组
    def platform_Yarn(self,vector,euler,project,parameter3):
        action2 = 0
        while config.moveState != True:
        
            if action2 == 0:#初始化
                if self.getStep() == False: 
                    number_1 = 0
                    sc1 = []
                    number_3 = 0
                    action2 = 1
                    limitH1 = 9999999
                    limitH2 = parameter3+230
                
            if action2 == 1:#识别二维码
                if self.getStep() == False: 
                    #vector2 = [-414,-374,888]
                    vector2 = [-500,-185,841]
                    euler2 =  { 'u':0, 'v':0, 'w':0}
                    current_vector = self.QR_code(vector,euler,vector2,euler2,limitH1,limitH2,parameter3)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    vector5 = []
                    euler5 = []
                    hooks2 = 0
                    action2 = 100

            if action2 == 100:
                if self.getStep() == False:
                    codes = []
                    for i in self.idantResult.Code:
                        code_vis = np.array([i.x,i.y,i.z])
                        code_real = self.cal.GetRealPoint(vector2,code_vis,euler2,self.camera_T)
                        codes.append(code_real)

                    upHook = []
                    for i in self.idantResult.UpperHook:
                        hook_vis = np.array([i.x,i.y,i.z])
                        hook_real = self.cal.GetRealPoint(vector2,hook_vis,euler2,self.camera_T)
                        upHook.append(hook_real)

                    bottomHook = []
                    for i in self.idantResult.BottomHook:
                        hook_vis = np.array([i.x,i.y,i.z])
                        hook_real = self.cal.GetRealPoint(vector2,hook_vis,euler2,self.camera_T)
                        bottomHook.append(hook_real)

                    self.bottomHooks=self.cal.GetAllBelowVector(codes+upHook,250,0,250)
                    

                    bottomHook_twice_point = []
                    bottomHook_twice_euler = []

                    for i in range (0,int(len(self.bottomHooks)/2)):
                        hook_long = self.bottomHooks[i*2+1]
                        hook_short = self.bottomHooks[i*2+0]
                        direction = hook_short - hook_long
                        v = math.atan2(direction[2],(direction[0]**2 + direction[1]**2)**0.5)/math.pi*180-90
                        w = math.atan2(direction[1],direction[0])/math.pi*180 +180
                        twice_euler = { 'u':0, 'v':v, 'w':w}
                        real_point = (self.bottomHooks[i*2] + self.bottomHooks[i*2+1])/2
                        #twice_point = self.cal.GetTwiceIdentPoint(real_point,self.camera_T,twice_euler,350)
                        twice_point = self.cal.GetTwiceIdentPoint2(real_point,self.camera_T,twice_euler,np.array([-80,0,350]))
                        bottomHook_twice_point.append(twice_point)
                        bottomHook_twice_euler.append(twice_euler)
                        config.log.logger.info("挂钩二次识别坐标"+str(i)+":"+str(twice_point)+str(twice_euler))

                    bottomHook_vis = []
                    action2 = 2

            if action2 == 2:#识别挂钩
                if self.getStep() == False: 
                    #vector3 = [-51,-50,670],[-204,-204,670],[-435,-463,670]
                    #euler3 =  { 'u':161, 'v':-62, 'w':-16}
                    #current_vector = self.hooks_code(vector300,euler300,vector3[hooks2],euler3)
                    vector3 = bottomHook_twice_point[hooks2]
                    euler3 =  bottomHook_twice_euler[hooks2]
                    if  hooks2 == 0:            
                        if vector3[2] <=600:
                            vector3[2] = 600
                        current_vector = self.hooks_code1(vector300,euler300,vector3,euler3)
                    else:
                        current_vector = self.hooks_code(vector300,euler300,vector3,euler3)

                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    hooks2 += 1
                    action2 = 3

            if action2 == 3:#记录挂钩数据
                if self.getStep() == False: 
                    bottomHook_vis.append(self.idantResult.BottomHook[0])
                    bottomHook_vis.append(self.idantResult.BottomHook[1]) 
                    if hooks2 < 3:
                        action2 = 2
                    else :
                        action2 = 200

            if action2 == 200:
                bottomHook = []
                count = 0
                for i in bottomHook_vis:
                    hook_vis = np.array([i.x,i.y,i.z])
                    hook_real = self.cal.GetRealPoint(bottomHook_twice_point[int(count/2)],hook_vis,bottomHook_twice_euler[int(count/2)],self.camera_T)
                    bottomHook.append(hook_real)
                    count += 1
                #self.bottomHooks=self.cal.GetAllBelowVector(codes+bottomHook,300,400,130)
                self.bottomHooks=self.cal.GetAllBelowVector(codes+bottomHook,270,420,90)
                action2 = 4
                grabs = []    
                grabs1 = []
                    
            if action2 == 4:#识别载台中的空/满（2个看点）
                if self.getStep() == False: 

                    poss2 = config.currentaxle
                    if number_1 == 0:
                        vector6 = [-45,-570,540]
                        euler6 =  { 'u':0, 'v':90, 'w':-90}
                        current_vector = self.object_empty1(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    else :
                        vector6 = [-45,-321,540]
                        euler6 =  { 'u':0, 'v':90, 'w':-90}
                        current_vector = self.object_full(vector300,euler300,poss2,vector6,euler6,limitH1,limitH2,parameter3)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    number_2 = 0
                    action2 = 5
                
            if action2 == 5:#计算空位置所在坐标
                if self.getStep() == False: 
                    for i in self.idantResult.Grab:
                        grab_vis = np.array([i.x,i.y,i.z])
                        grab_real = self.cal.GetRealPoint(vector6,grab_vis,euler6,self.camera_T)
                        vector30 = [-29,-668]
                        config.log.logger.info("纱锭所在位置"+":"+str(grab_real))
                        if grab_real[1] < -939:
                            continue
                        if grab_real[1] > -357:
                            continue
                        if grab_real[0] < -200:
                            continue
                        if grab_real[0] > 200:
                            continue                                                                                 
                        
                        grabs.append(grab_real)

                    if number_1 == 0:
                        number_1 += 1
                        action2 = 4
                    else  :
                        grabs = self.cal.GetOneList(grabs,100)
                        config.log.logger.info("全局纱锭所在位置"+":"+str(grabs)+str(len(grabs)))
                        action2 = 6
                    
            if action2 == 6:#识别单个纱锭
                if self.getStep() == False: 
                    if  number_3  < len(grabs) and number_3  < 3:
                        poss2 = config.currentaxle
                        vector30 = [-29,-668]
                        if grabs[number_3][1] > vector30[1]:
                            if grabs[number_3][0] < vector30[0]:
                                euler7 = { 'u':0, 'v':90, 'w':-180}
                            else:
                                euler7 = { 'u':0, 'v':90, 'w':0}
                        else:
                            euler7 = { 'u':0, 'v':90, 'w':-90}
                            
                        vector8 = self.cal.GetTwiceIdentPoint(grabs[number_3],self.camera_T,euler7,400)

                        current_vector = self.single_yarn(vector300,euler300,poss2,vector8,euler7,limitH1,limitH2)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        action2 = 7
                    else :
                        action2 = 998

            if action2 == 7:#上纱动作
                if self.getStep() == False: 
                    poss2 = config.currentaxle
                    # if number_3  < len(sc1) and number_3  < 3: 
                    if  number_3  < 3 and len(self.idantResult.Grab) > 0: 

                        euler11 = euler7
                        i = self.idantResult.Grab[0]
                        grab_vis = np.array([i.x,i.y,i.z])
                        grab_real = self.cal.GetRealPoint(vector8,grab_vis,euler7,self.camera_T)
                        
                        grab_point = self.cal.GetThePinchPoint(grab_real,euler11,self.clamp_T1)

                         
                        hook_long = self.bottomHooks[number_3*2]
                        hook_short = self.bottomHooks[number_3*2+1]
                        direction = hook_short - hook_long
                        v = math.atan2(-direction[2],(direction[0]**2 + direction[1]**2)**0.5)/math.pi*180
                        w = math.atan2(direction[1],direction[0])/math.pi*180
                        grab_euler = { 'u':0, 'v':v, 'w':w}

                        gua_long = self.cal.GetThePinchPoint(hook_long,grab_euler,self.clamp_T2)
                        gua_short = self.cal.GetThePinchPoint(hook_short,grab_euler,self.clamp_T2)

                        config.log.logger.info("抓纱坐标"+str(number_3+1)+":"+str(grab_point))
                        config.log.logger.info("抓纱姿态"+str(number_3+1)+":"+str(euler11))
                        config.log.logger.info("过渡坐标"+str(number_3+1)+":"+str(gua_long))
                        config.log.logger.info("上挂坐标"+str(number_3+1)+":"+str(gua_short))
                        config.log.logger.info("上挂姿态"+str(number_3+1)+":"+str(grab_euler))

                        current_vector = self.grab1(vector300,euler300,poss2,grab_point,euler11,gua_long,grab_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3)
                        self.vector1000.append(grab_point)
                        self.vector1001.append(gua_long)
                        self.euler1000.append(grab_euler)
                        self.vector1002.append(gua_short)


                        config.SingleSpindle = np.array([0,0,0])
                    
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        number_3 += 1
                        action2 = 6
                    else :
                        action2 = 999

            if action2 == 998:#异常结束
                if self.getStep() == False: 
                    vector1_1 = []
                    vector1_1 =Tmodule.Assembly(vector300,euler300)
                    a = {"result":1,"vector":vector1_1}
                    return a
            
            if action2 == 999:#正常结束
                if self.getStep() == False: 
                    vector1_1 =Tmodule.Assembly(vector300,euler300)
                    a = {"vector300":vector300,"euler300":euler300}
                    return a


    #从纱架抓纱到载盘
    def Yarn_platform(self,vector300,euler300,project,parameter3):
        action3 = 0
        while config.moveState != True:

            if action3 == 0:#初始化
                if self.getStep() == False: 
                    config.log.logger.info(self.vector1000)
                    config.log.logger.info(self.vector1001)
                    config.log.logger.info(self.vector1002)
                    config.log.logger.info(self.euler1000)
                    number_1 = 0
                    grabs = []
                    number_3 = 0
                    locations = []
                    action3 = 1
                    limitH1 = 9999999
                    limitH2 = parameter3+230

            if action3 == 1:#识别载台中的空/满（2个看点）
                if self.getStep() == False: 
                    poss2 = config.currentaxle
                    if number_1 == 0:
                        vector1 = [-45,-570,540]
                        euler1 =  { 'u':0, 'v':90, 'w':-90}
                        current_vector = self.object_empty(vector300,euler300,poss2,vector1,euler1,limitH1,limitH2,parameter3)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    else :
                        vector1 = [-45,-321,540]
                        euler1 =  { 'u':0, 'v':90, 'w':-90}
                        current_vector = self.object_empty(vector300,euler300,poss2,vector1,euler1,limitH1,limitH2,parameter3)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    number_2 = 0
                    action3 = 2
                
            if action3 == 2:#计算空位置所在坐标
                if self.getStep() == False: 
                    
                    for i in self.idantResult.Location:
                        location_vis = np.array([i.x,i.y,i.z])
                        location_real = self.cal.GetRealPoint(vector1,location_vis,euler1,self.camera_T)
                        location_put = self.cal.GetThePinchPoint(location_real,euler1,self.clamp_T1)
                        locations.append(location_put)
                        config.log.logger.info("放置位置"+":"+str(location_put)+str(euler1)) 
                        config.log.logger.info("放置识别点"+":"+str(vector1)+str(location_vis)) 

                    poss2 = config.currentaxle
                    if number_1 == 0:
                        number_1 += 1
                        action3 = 1
                    else  :
                        locations = self.cal.GetOneList(locations,100)
                        action3 = 3
                
            if action3 == 3:#识别二维码
                if self.getStep() == False: 
                    vector3 = [-500,-185,841]
                    euler3 =  { 'u':0, 'v':0, 'w':0}
                    current_vector = self.QR_code(vector300,euler300,vector3,euler3,limitH1,limitH2,parameter3)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    action3 = 100

            if action3 == 100:
                if self.getStep() == False: 
                    codes = []
                    for i in self.idantResult.Code:
                        code_vis = np.array([i.x,i.y,i.z])
                        code_real = self.cal.GetRealPoint(vector3,code_vis,euler3,self.camera_T)
                        codes.append(code_real)

                    upHook = []
                    for i in self.idantResult.UpperHook:
                        hook_vis = np.array([i.x,i.y,i.z])
                        hook_real = self.cal.GetRealPoint(vector3,hook_vis,euler3,self.camera_T)
                        upHook.append(hook_real)

                    bottomHook = []
                    for i in self.idantResult.BottomHook:
                        hook_vis = np.array([i.x,i.y,i.z])
                        hook_real = self.cal.GetRealPoint(vector3,hook_vis,euler3,self.camera_T)
                        bottomHook.append(hook_real)

                    self.bottomHooks=self.cal.GetAllBelowVector(codes+upHook,250,85,400)
                    

                    bottomHook_twice_point = []
                    bottomHook_twice_euler = []

                    for i in range (0,int(len(self.bottomHooks)/2)):
                        hook_long = self.bottomHooks[i*2+1]
                        hook_short = self.bottomHooks[i*2+0]
                        direction = hook_short - hook_long
                        v = math.atan2(-direction[2],(direction[0]**2 + direction[1]**2)**0.5)/math.pi*180
                        w = math.atan2(direction[1],direction[0])/math.pi*180
                        twice_euler = { 'u':0, 'v':v, 'w':w}
                        real_point = self.bottomHooks[i*2+1]
                        twice_point = self.cal.GetTwiceIdentPoint2(hook_short,self.camera_T,twice_euler,np.array([0,-50,340]))
                        bottomHook_twice_point.append(twice_point)
                        bottomHook_twice_euler.append(twice_euler)
                        config.log.logger.info("抓纱精定位"+str(i)+":"+str(twice_point)+str(twice_euler))                    

                    action3 = 4

            if action3 == 4:#识别空纱抓取点
                if self.getStep() == False: 

                    vector4 = bottomHook_twice_point[number_3] #抓纱精定位位置
                    euler4 =  bottomHook_twice_euler[number_3] #抓纱精定位姿态


                    poss2 = config.currentaxle
                    #vector4 = self.vector1001[number_3]
                    #euler4 =  self.euler1000[number_3]
                    current_vector = self.single_yarn2(vector4,euler4)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    action3 = 5
                
            if action3 == 5:#抓放动作
                if self.getStep() == False: 

                    #self.idantResult.Grab[0].x = 0
                    #self.idantResult.Grab[0].y = 0
                    #self.idantResult.Grab[0].z = 350

                    i = self.idantResult.Grab[0]
                    grab_vis = np.array([i.x,i.y,i.z])
                    grab_real = self.cal.GetRealPoint(vector4,grab_vis,euler4,self.camera_T)
                    grab_point1 = self.cal.GetThePinchPoint(grab_real,euler4,self.clamp_T1+np.array([335,0,0]))
                    grab_point2 = self.cal.GetThePinchPoint(grab_real,euler4,self.clamp_T1+np.array([30,0,0]))

                    vector_put = locations[number_3]
                    vector_put[2] = vector_put[2] + 30
                    poss2 = config.currentaxle
                    euler2 = { 'u':0, 'v':90, 'w':-90}
                    vector10 = [-230.6,-636.0,93]
                    
                    


                    config.log.logger.info("放纱坐标"+str(number_3+1)+":"+str(vector_put))
                    config.log.logger.info("放纱姿态"+str(number_3+1)+":"+str(euler2 ))
                    config.log.logger.info("过渡坐标"+str(number_3+1)+":"+str(grab_point1))
                    config.log.logger.info("取纱坐标"+str(number_3+1)+":"+str(grab_point2))
                    config.log.logger.info("取纱姿态"+str(number_3+1)+":"+str(euler4))

                    current_vector = self.discharge1(grab_point1,euler4,poss2,grab_point2,euler4,vector_put,euler2,vector10,euler2,vector_put,euler2,limitH1,limitH2,parameter3)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    number_3 += 1
                    action3 = 7
                
            if action3 == 6:#识别下一个放置位
                if self.getStep() == False: 
                    poss2 = config.currentaxle
                    if number_3  < len(self.vector1001) and number_3  <= 3:
                        #vector6 = [0,0,0]
                        #euler6 =  { 'u':0, 'v':90, 'w':0}
                        #current_vector = self.recovery(vector300,euler300,poss2,vector6,euler6,limitH1,limitH2)
                        #vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        #euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        action3 = 7
                    else :
                        action3 = 999
                    
            if action3 == 7:#识别下一个抓纱点
                if self.getStep() == False: 
                  print(len(self.vector1001))
                  if number_3-1  < len(vector_put) and number_3  < 3:
                      poss2 = config.currentaxle
                      #vector7 = self.vector1001[number_3]
                      #euler7 =  self.euler1000[number_3]
                      vector4 = bottomHook_twice_point[number_3] #抓纱精定位位置
                      euler4 =  bottomHook_twice_euler[number_3] #抓纱精定位姿态                      
                      
                      current_vector = self.single_yarn1(vector300,euler300,poss2,vector4,euler4,limitH1,limitH2,parameter3)
                      vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                      euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                      action3 = 5
                  else :
                      action3 = 999
                    
            if action3 == 999:#结束动作组
                if self.getStep() == False: 
                    vector1_1 =Tmodule.Assembly(vector300,euler300)
                    a = {"vector300":vector300,"euler300":euler300}
                    print("结束动作组")
                    return a
            
    #从载盘抓纱到托盘
    def platform_tray(self,vector300,euler300,project,parameter3):
        action4 = 0
        while config.moveState != True:

            if action4 == 0:#初始化
                if self.getStep() == False: 
                    number_1 = 0
                    grabs = [] 
                    number_3 = 0
                    number_2 = 0
                    locations = []
                    action4 = 1
                    limitH1 = 9999999
                    limitH2 = parameter3+230

            if action4 == 1:#识别载台中的满（2个看点）
                if self.getStep() == False: 
                    poss2 = config.currentaxle
                    if number_1 == 0:
                        vector1 = [-45,-570,540]
                        euler1 =  { 'u':0, 'v':90, 'w':-90}
                        current_vector = self.object_full(vector300,euler300,poss2,vector1,euler1,limitH1,limitH2,parameter3)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    else :
                        vector1 = [-45,-321,540]
                        euler1 =  { 'u':0, 'v':90, 'w':-90}
                        current_vector = self.object_full(vector300,euler300,poss2,vector1,euler1,limitH1,limitH2,parameter3)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    action4 = 2
                
            if action4 == 2:#计算满位置所在坐标
                if self.getStep() == False: 
                    for i in self.idantResult.Grab:
                        grab_vis = np.array([i.x,i.y,i.z])
                        grab_real = self.cal.GetRealPoint(vector1,grab_vis,euler1,self.camera_T)
                        grabs.append(grab_real)
                        config.log.logger.info("夹取位置"+":"+str(grabs)+str(euler1)) 
                        config.log.logger.info("夹取识别点"+":"+str(vector1)+str(grab_vis)) 
                    if number_1 == 0:
                        action4 = 1
                        number_1 += 1
                    else :
                        grabs = self.cal.GetOneList(grabs,100)
                        config.log.logger.info("夹取点"+":"+str(vector1)+str(grabs)) 
                        action4 = 3
                    
            if action4 == 3:#识别载台中的空（2个看点）
                if self.getStep() == False: 
                    poss2 = config.currentaxle
                    vector2 = [181,555,540]
                    euler2 =  { 'u':-90, 'v':90, 'w':0}
                    current_vector = self.object_empty3(vector300,euler300,poss2,vector2,euler2,limitH1,limitH2)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    action4 = 4
                
            if action4 == 4:#计算空位置所在坐标
                if self.getStep() == False: 
                    for i in self.idantResult.Location:
                        location_vis = np.array([i.x,i.y,i.z])
                        location_real = self.cal.GetRealPoint(vector2,location_vis,euler2,self.camera_T)
                        location_put = self.cal.GetThePinchPoint(location_real,euler2,self.clamp_T1)
                        locations.append(location_put)
                        config.log.logger.info("放纱坐标"+":"+str(len(grabs))+":"+str(grabs))
                        action4 = 5
            if action4 == 5:#识别纱锭精确位置
                if self.getStep() == False: 
                    poss2 = config.currentaxle
                    if len(grabs) > 0 and len(locations) > 0:
                        twice_euler = euler1
                        twice_point = self.cal.GetTwiceIdentPoint2(grabs[0],self.camera_T,twice_euler,np.array([0,-50,350]))
                        
                        current_vector = self.single_yarn3(vector300,euler300,poss2,twice_point,twice_euler,limitH1,limitH2)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        action4 = 6
                    else :
                        action4 = 9999
                        
            if action4 == 6:#抓放纱
                if self.getStep() == False: 
                    i = self.idantResult.Grab[0]

                    get_vis = np.array([i.x,i.y,i.z])
                    get_real = self.cal.GetRealPoint(twice_point, get_vis,twice_euler,self.camera_T)
                    get_point = self.cal.GetThePinchPoint(get_real,twice_euler,self.clamp_T1)
                    get_point[2] = get_point[2] + 36
                    
                    put_point = locations[0]
                    put_point[2] = put_point[2]
                    grabs.remove(grabs[0])
                    locations.remove(locations[0])


                    config.log.logger.info("抓纱坐标"+str(number_3+1)+":"+str(get_point))
                    config.log.logger.info("抓纱姿态"+str(number_3+1)+":"+str(euler1))
                    config.log.logger.info("抓纱偏移"+str(number_3+1)+":"+str(get_vis))
                    config.log.logger.info("放纱坐标"+str(number_3+1)+":"+str(put_point))
                    config.log.logger.info("放纱姿态"+str(number_3+1)+":"+str(euler2))
                
                    current_vector = self.grab2(vector300,euler300,get_point,euler1,put_point,euler2,limitH1,limitH2)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                
                    action4 = 5
                    number_3 += 1
                
            if action4 == 7:#看载台第N个纱锭放位
                if self.getStep() == False: 
                    if number_3  < len(sc2):
                        vector3 = [0,0,0]
                        euler3 =  { 'u':0, 'v':90, 'w':0}
                        current_vector = self.platform_place(vector300,euler300,vector3,euler3,config.limitH1,359)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        action4 = 5
                    else :
                        action4 = 9999

            if action4 == 9999:  #动作组结束
                if self.getStep() == False: 
                    vector1_1 =Tmodule.Assembly(vector300,euler300)
                    a = {"vector300":vector300,"euler300":euler300}
                    return a
                



    #门字型动作
    def recognition(self,vector,euler,vector1,euler1,limitH1,limitH2):

        hight =0
        hight = Tmodule.Hcontrast(vector[2],vector1[2],limitH1,limitH2)
        vector_1 =Tmodule.Assembly(vector,euler)
        vector1_1 =Tmodule.Assembly(vector1,euler1)

        poss = []
        #poss.append(vector_1)
        poss1 = Tmodule.route_planning3(vector_1,vector1_1,hight)
        poss += poss1[1]
        poss.append(vector1_1)
        a = {"poss":poss,"vector1_1":vector1_1}
        return a
       
    #门字型动作
    def recognition3(self,vector,euler,vector1,euler1,limitH1,limitH2):

        hight =0
        hight = Tmodule.Hcontrast(vector[2],vector1[2],limitH1,limitH2)
        vector_1 =Tmodule.Assembly(vector,euler)
        vector1_1 =Tmodule.Assembly(vector1,euler1)

        poss = []
        #poss.append(vector_1)
        poss1 = Tmodule.route_planning4(vector_1,vector1_1,hight)
        poss += poss1[1]
        poss.append(vector1_1)
        a = {"poss":poss,"vector1_1":vector1_1}
        return a
    
    #下纱型动作
    def recognition1(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):

        poss = []
        # vector_1 =Tmodule.Assembly(vector,euler)
        # poss.append(vector_1)
    
        hight =0
        vector1_1 =Tmodule.Assembly(vector1,euler1)
        vector2 = [-714,-615,211 + parameter3 + 100]
        euler2 = { 'u':45, 'v':88, 'w':-90}
        hight = Tmodule.Hcontrast(vector2[2],vector1[2],limitH1,limitH2)
        vector2_1 =Tmodule.Assembly(vector2,euler2)

        poss1 = Tmodule.route_planning3(vector2_1,vector1_1,hight)
        poss += poss1[1]
        poss.append(vector1_1)
    
        a = {"poss":poss,"vector1_1":vector1_1}
        return a

    #上纱型动作
    def recognition2(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):

        hight =0
        vector2 = copy.deepcopy(vector)
        vector2[1] = -800
        vector2[2] = 211 + parameter3 + 100
        euler2 = euler
        hight = Tmodule.Hcontrast(vector[2],vector2[2],limitH1,limitH2)
        vector_1 =Tmodule.Assembly(vector,euler)
        vector2_1 =Tmodule.Assembly(vector2,euler2)

        poss = []
        poss1 = Tmodule.route_planning3(vector_1,vector2_1,hight)
        poss = poss1[1]
        # poss.append(vector2_1)
   
        vector3 = [-714,-615,vector2[2]]
        euler3 = { 'u':45, 'v':88, 'w':-90}
        hight = Tmodule.Hcontrast(vector2[2],vector3[2],limitH1,limitH2)
        vector3_1 =Tmodule.Assembly(vector3,euler3)

        #poss1 = Tmodule.route_planning3(vector2_1,vector3_1,hight)
        #poss += poss1[1]
        poss.append(vector3_1)
        
        vector4 = [-689,-148,843]
        euler4 = { 'u':0, 'v':0, 'w':0}
        vector4_1 =Tmodule.Assembly(vector4,euler4)
        poss.append(vector4_1)

        vector1_1 =Tmodule.Assembly(vector1,euler1)
        poss.append(vector1_1)
    

        a = {"poss":poss,"vector1_1":vector1_1}
        return a

    #直接到点位（世界）
    def Straight_to_the_point(self,vector,euler):
        vector_1 =Tmodule.Assembly(vector,euler)
        poss = []
        poss.append(vector_1)
        
        links1 = []
        links1 = self.setLinks.links_action4(poss) 
        links1 += self.setLinks.links_action7() 
    
        self.links = links1
        return vector_1
    #直接到点位（关节）
    def Straight_to_the_point1(self,vector):
        poss = []
        poss.append(vector)
        
        links1 = []
        links1 = self.setLinks.links_action6(poss) 
        links1 += self.setLinks.links_action7() 
    
        self.links = links1
        return 
        
    #回零点
    def Power_on_return_to_zero1(self,poss2,vector1,euler1):

        current_vector = self.Straight_to_the_point1(poss2)
        vector_1 =Tmodule.Assembly(vector1,euler1)
        vector100_1 = vector_1
    
        return vector100_1

    #识别同一侧纱锭放置位置（门字/空）
    def object_empty(self,vector,euler,poss2,vector1,euler1,limitH1,limitH2,parameter3):
    
        current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,limitH2)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        links1 = self.setLinks.links_action1(poss,poss2)
        links1 += self.setLinks.links_visulIdent(Mode = 0x86,visualType = 0,ID = "VISUAL",InnerD = 135,OutsideD = 145,SpindlesId = 0,SpindlesHeight = 130,CameraHeight = 780)#放置位
    
        self.links = links1
        return vector100_1
    
    #识别不同侧纱锭放置位置（满）
    def object_empty3(self,vector,euler,poss2,vector1,euler1,limitH1,limitH2):
    
        poss = []
        vector = [-45,-570,540]
        euler =  { 'u':0, 'v':90, 'w':-90}
        vector_1 = Tmodule.Assembly(vector,euler)
        poss.append(vector_1)
        
        current_vector = self.recognition3(vector,euler,vector1,euler1,limitH1,limitH2)
        poss += current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        links1 = self.setLinks.links_action4(poss)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_visulIdent(Mode = 0x86,visualType = 0,ID = "VISUAL",InnerD = 135,OutsideD = 145,SpindlesId = 0,SpindlesHeight = 130,CameraHeight = 960)#放置位
    
        self.links = links1
        return vector100_1
    

    #识别不同侧纱锭放置位置（满）
    def object_empty2(self,vector,euler,poss2,vector1,euler1,limitH1,limitH2):
    
        poss = []
        vector = [-45,-570,540]
        euler =  { 'u':0, 'v':90, 'w':-90}
        vector_1 = Tmodule.Assembly(vector,euler)
        poss.append(vector_1)
        
        current_vector = self.recognition3(vector,euler,vector1,euler1,limitH1,limitH2)
        poss += current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        links1 = self.setLinks.links_action4(poss)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5()
        links1 += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 0,ID = "VISUAL",InnerD = 135,OutsideD = 145,SpindlesId = 0,SpindlesHeight = 130,CameraHeight = 960)#识别全局纱锭
    
        self.links = links1
        return vector100_1
        
    #识别物体满（门字）
    def object_full(self,vector,euler,poss2,vector1,euler1,limitH1,limitH2,parameter3):
    
        current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,limitH2)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        links1 = self.setLinks.links_action1(poss,poss2)
        links1 += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 0,ID = "VISUAL",InnerD = 135,OutsideD = 145,SpindlesId = 0,SpindlesHeight = 130,CameraHeight = 785)#识别全局纱锭
    
        self.links = links1
        return vector100_1
    
    #识别二维码
    def QR_code(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):
        links1 = []
        current_vector = self.recognition2(vector,euler,vector1,euler1,limitH1,limitH2,parameter3)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        vector1_1 =Tmodule.Assembly(vector1,euler1)
                
        links1 = self.setLinks.links_action4(poss)
        links1 += self.setLinks.links_action5() 
        links1 += self.setLinks.links_visulIdent(Mode = 0x82,ID = "VISUAL",BarcodeLeft =20,BarcodeRight = 20)#识别二维码
    
        self.links = links1
        return vector100_1

    #识别物体满（下沙动作）
    def object_empty1(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):
    
        links1 = []
        vector3_1 = {'x':-142.680,'y':-8.592,'z':109.631,'u':-174.804,'v':33.634,'w':-184.475}
        poss = []
        poss.append(vector3_1)
        links1 += self.setLinks.links_action6(poss) 
        
        poss = []
        current_vector =  self.recognition1(vector,euler,vector1,euler1,limitH1,limitH2,parameter3)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
        poss.append(vector100_1)
                
        links1 += self.setLinks.links_action4(poss)
        links1 += self.setLinks.links_action7()
        links1 += self.setLinks.links_action5()
        #links1 += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 0,ID = "VISUAL",InnerD = 125,OutsideD = 250,SpindlesId = 0,SpindlesHeight = 300)#识别全局纱锭
        links1 += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 0,ID = "VISUAL",InnerD = 135,OutsideD = 145,SpindlesId = 0,SpindlesHeight = 130,CameraHeight = 785)
        self.links = links1

        return vector100_1

    #精确识别上挂钩
    def hooks_code2(self,vector,euler,vector1,euler1):
        links1 = []
        poss = []
        poss = []
        vector2 = [vector[0],vector[1],650]
        vector3 = [vector1[0],vector1[1],650]

        vector_1 = Tmodule.Assembly(vector2,euler)#下降
        vector_2 = Tmodule.Assembly(vector3,euler1)#平移
        vector_3 = Tmodule.Assembly(vector1,euler1)#上升

        poss.append(vector_1)
        poss.append(vector_2)
        poss.append(vector_3)
        vector100_1 = vector_3
                
        links1 = self.setLinks.links_action4(poss)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5() 
        links1 += self.setLinks.links_visulIdent(Mode = 0x83,visualType = 0,ID = "VISUAL")#识别上挂钩
        #links1 += self.setLinks.links_action5() 
    
        self.links = links1
        return vector100_1
        
    #精确识别挂钩（初始运动）
    def hooks_code1(self,vector,euler,vector1,euler1):
        links1 = []
        poss = []
        
        vector2 = [vector[0],vector[1],vector1[2]]
        euler2 = euler
        
        vector3_1 = {'x':-159.828,'y':-89.573,'z':-69.553,'u':-192.223,'v':108.702,'w':-184.475}
        
        vector_1 = Tmodule.Assembly(vector,euler)
        vector1_1 = Tmodule.Assembly(vector1,euler1)
        vector2_1 = Tmodule.Assembly(vector2,euler2)
        
        poss.append(vector_1)
        poss.append(vector2_1)
        links1 = self.setLinks.links_action4(poss)
        poss = []
        poss.append(vector3_1)
        links1 += self.setLinks.links_action6(poss)
        poss = []
        poss.append(vector1_1)
        vector100_1 = vector1_1
                
        links1 += self.setLinks.links_action4(poss)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5() 
        links1 += self.setLinks.links_visulIdent(Mode = 0x83,visualType = 1,ID = "VISUAL")#识别下挂钩
        #links1 += self.setLinks.links_action5() 
    
        self.links = links1
        return vector100_1

    #精确识别挂钩
    def hooks_code(self,vector,euler,vector1,euler1):
        links1 = []
        poss = []
        poss = []
        vector2 = [vector[0],vector[1],vector1[2]]
        euler2 = euler1
        vector_1 = Tmodule.Assembly(vector,euler)
        vector1_1 = Tmodule.Assembly(vector1,euler1)
        vector2_1 = Tmodule.Assembly(vector2,euler2)
        poss.append(vector_1)
        poss.append(vector2_1)
        poss.append(vector1_1)
        vector100_1 = vector1_1
                
        links1 = self.setLinks.links_action4(poss)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5() 
        links1 += self.setLinks.links_visulIdent(Mode = 0x83,visualType = 1,ID = "VISUAL")#识别下挂钩
        #links1 += self.setLinks.links_action5() 
    
        self.links = links1
        return vector100_1
        
    #识别单个纱锭 （门字）
    def single_yarn(self,vector,euler,poss2,vector1,euler1,limitH1,limitH2):
    
        links1 = []
        vector[2] = vector[2]-30
        current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,limitH2)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        links1 = self.setLinks.links_action9() 
        links1 += self.setLinks.links_action8(poss)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5() 
        links1 += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 1,ID = "VISUAL",InnerD = 135,OutsideD = 145,SpindlesId = 0,SpindlesHeight = 130,CameraHeight = 530)#识别单个纱锭
        self.links = links1

        return vector100_1

    #识别不同侧单个纱锭 
    def single_yarn3(self,vector,euler,poss2,vector1,euler1,limitH1,limitH2):
    
        links1 = []
        current_vector = self.recognition3(vector,euler,vector1,euler1,limitH1,limitH2)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        links1 = self.setLinks.links_action4(poss)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5() 
        links1 += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 1,ID = "VISUAL",InnerD = 135,OutsideD = 145,SpindlesId = 0,SpindlesHeight = 130,CameraHeight = 530)#识别单个纱锭
        self.links = links1

        return vector100_1
        
    #识别纱勾上的单个纱锭 （直接到点）
    def single_yarn2(self,vector,euler):
        
        vector_1 =Tmodule.Assembly(vector,euler)
        poss = []
        poss.append(vector_1)
        
        links1 = []
        links1 = self.setLinks.links_action4(poss) 
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5() 
        links1 += self.setLinks.links_visulIdent(Mode = 0x85,visualType = 1,ID = "VISUAL",InnerD = 135,OutsideD = 145,SpindlesId = 0,SpindlesHeight = 125,CameraHeight = 440)#识别单个纱锭
    
        self.links = links1

        return vector_1
    
    #识别纱勾上的单个纱锭 （上纱）
    def single_yarn1(self,vector,euler,poss2,vector1,euler1,limitH1,limitH2,parameter3):
    
        vector2 = [-408,-163,841]
        euler2 =  { 'u':0, 'v':0, 'w':-35}

        vector1_1 =Tmodule.Assembly(vector1,euler1)
        links1 = []
        current_vector = self.recognition2(vector,euler,vector2,euler2,limitH1,limitH2,parameter3)
        poss = current_vector["poss"]
        poss.append(vector1_1)
        vector100_1 = vector1_1
    
        links1 = self.setLinks.links_action4(poss)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5() 
        links1 += self.setLinks.links_visulIdent(Mode = 0x85,visualType = 1,ID = "VISUAL",InnerD = 135,OutsideD = 145,SpindlesId = 0,SpindlesHeight = 125,CameraHeight = 450)#识别单个纱锭
    
        self.links = links1

        return vector100_1

    #识别回收纱放置位置（细看 门字）
    def recovery(self,vector,euler,poss2,vector1,euler1,limitH1,limitH2):

        links1 = []
        current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,limitH2)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        links1 = self.setLinks.links_action1(poss,poss2)
        links1 += self.setLinks.links_visulIdent(Mode = 0x86,visualType = 0,ID = "VISUAL",InnerD = 120,OutsideD = 145,SpindlesId = 0,SpindlesHeight = 130,CameraHeight = 530)#
        self.links = links1

        return vector100_1

    """
    上纱动作小组
    vector,euler  起始点
    poss2 起始点关节坐标
    vector1,euler1  夹取点
    vector2,euler2  放置点前方
    vector3,euler3  放置点
    vector4,euler4  回点
    limit1 限高
    limit2 限低
    parameter3 纱锭高度
    """
    def grab1 (self,vector,euler,poss2,vector1,euler1,vector2,euler2,vector3,euler3,vector4,euler4,limitH1,limitH2,parameter3):
        action = 0
        while config.moveState != True:
            if action == 0:
                if self.getStep() == False: 
                    poss = []
                    current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,limitH2)
                    poss = current_vector["poss"]
                    vector100_1 = current_vector["vector1_1"]

                    links1 = []
                    links1 = self.setLinks.links_action4(poss) 
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action2() 
                    links1 += self.setLinks.links_action5() 
    
                    self.links = links1
                    action = 1
                
            if action == 1:
                if self.getStep() == False: 
                    vector5 = copy.deepcopy(vector2)
                    euler5 = euler2
                    poss2 = config.currentaxle
                    links1 = []
                    poss = []
                    current_vector =  self.recognition2(vector1,euler1,vector2,euler2,limitH1,limitH2,parameter3)
                    poss = current_vector["poss"]
                    vector100_1 = current_vector["vector1_1"]
                    links1 = self.setLinks.links_action9() 
                    links1 += self.setLinks.links_action8(poss)
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action5() 
                    links1 += self.setLinks.links_action9() 
                    
                    poss = []
                    vector3_1 =Tmodule.Assembly(vector3,euler3)
                    poss.append(vector3_1)
                
                    links1 += self.setLinks.links_action4(poss)
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action3()
                    links1 += self.setLinks.links_action5() 
                
                    self.links = links1
                    action = 2
                
            if action == 2:
                if self.getStep() == False: 
                    vector15 = copy.deepcopy(config.currentaxle)
                    vector15_1 = {'x':vector15[0],'y':vector15[1],'z':vector15[2],'u':vector15[3],'v':vector15[4],'w':vector15[5]}
                    config.log.logger.info("过渡点关节坐标"+":"+str(vector15_1))
                   
                    vector6 = copy.deepcopy(vector3)
                    vector6[2] = vector6[2]
                    euler6 = euler3
                   
                    vector9 = (vector6+vector2)/2
                    vector8 = (vector6+vector9)/2

                    config.log.logger.info("过渡坐标"+":"+str(vector8))
                    vector6_1 = Tmodule.Assembly(vector6,euler6)
                    vector8_1 = Tmodule.Assembly(vector8,euler6)
                    vector9_1 = Tmodule.Assembly(vector9,euler6)
                    vector2_1 = Tmodule.Assembly(vector2,euler2)
                   
                    links1 = []
                    poss = []
                    poss.append(vector6_1)
                    links1 += self.setLinks.links_action4(poss)
                   
                    poss = []
                    poss.append(vector8_1)
                    poss.append(vector9_1)
                   
                    config.currentaxle = copy.deepcopy(vector15)
                    #links1 += self.setLinks.links_action9() 
                    links1 += self.setLinks.links_action8(poss)
                   
                    poss = []
                    poss.append(vector15_1)
                   
                    links1 += self.setLinks.links_action6(poss)
                    links1 += self.setLinks.links_action7() 
                   
                    poss = []
                   
                    links1 += self.setLinks.links_action4(poss)
                    links1 += self.setLinks.links_action7() 
                   
                    poss = []
                    current_vector =  self.recognition1(vector2,euler2,vector4,euler4,limitH1,limitH2,parameter3)
                    poss.append(vector2_1)
                    poss += current_vector["poss"]
                    vector100_1 = current_vector["vector1_1"]
               
                    links1 += self.setLinks.links_action4(poss)
                    links1 += self.setLinks.links_action7() 
                    self.links = links1
                    action = 3
                
            if action == 3:
                if self.getStep() == False: 
                    return  vector100_1

    """
    下纱动作小组
    vector,euler  起始点
    poss2 起始点关节坐标
    vector1,euler1  夹取点
    vector2,euler2  放置点
    vector3,euler3  放置点
    vector4,euler4  回点
    limit1 限高
    limit2 限低
    parameter3 纱锭高度
    """
    def discharge1 (self,vector,euler,poss2,vector1,euler1,vector2,euler2,vector3,euler3,vector4,euler4,limitH1,limitH2,parameter3):
        action = 0
        while config.moveState != True:
            if action == 0:
                if self.getStep() == False: 
                    vector_1 = Tmodule.Assembly(vector,euler)
                    vector1[2] = vector1[2]
                    vector1_1 = Tmodule.Assembly(vector1,euler1)
                    poss = []
                    poss.append(vector_1)
                    poss.append(vector1_1)
                    vector100_1 = vector1_1

                    links1 = []
                    links1 = self.setLinks.links_action4(poss) 
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action2() 
                    links1 += self.setLinks.links_action5() 
    
                    self.links = links1
                    action = 1
                
            if action == 1:
                if self.getStep() == False: 
                    poss2 = config.currentaxle
                    vector1[2] = vector1[2]
                    vector1_1 = Tmodule.Assembly(vector1,euler1)
                    vector3 = copy.deepcopy(vector)
                    vector3[2] = vector3[2]+20
                    vector3_1 = Tmodule.Assembly(vector3,euler)
                    links1 = []
                    poss = []
                    poss.append(vector1_1)
                    poss.append(vector3_1)
                    vector2[2] = vector2[2]+35
                    current_vector =  self.recognition1(vector1,euler1,vector2,euler2,limitH1,limitH2,parameter3)
                    poss += current_vector["poss"]
                    vector100_1 = current_vector["vector1_1"]
                    # vector2_1 =Tmodule.Assembly(vector2,vector2)
                    # poss.append(vector2_1)
                
                    links1 = self.setLinks.links_action4(poss)
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action3()
                    links1 += self.setLinks.links_action5() 
                
                    self.links = links1
                    action = 2
            if action == 2:
                if self.getStep() == False: 
                    vector6 = [vector2[0],vector2[1],vector2[2]+400]
                    euler6 = euler2
                    poss = []
                    vector6_1 = Tmodule.Assembly(vector6,euler6)
                    poss.append(vector6_1)

                    links1 = self.setLinks.links_action4(poss)
                    
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action2() 
                    
                    links1 += self.setLinks.links_action5() 
                    links1 += self.setLinks.links_action3()
                    
                    self.links = links1
                    action = 3
                    
            if action == 3:
                if self.getStep() == False: 
                    return  vector100_1
              

    #从托盘或者载台抓纱
    def grab2 (self,vector,euler,vector1,euler1,vector2,euler2,limitH1,limitH2):
                  #   起始点，       夹取点，         放置点
        action = 0
        while config.moveState != True:
            if action == 0:
                if self.getStep() == False: 
                    poss = []
                    current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,-9999)
                    poss = current_vector["poss"]
                    vector100_1 = current_vector["vector1_1"]

                    links1 = []
                    links1 = self.setLinks.links_action4(poss) 
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action2() 
                    links1 += self.setLinks.links_action5() 
    
                    self.links = links1
                    action = 1
                
            if action == 1:
                if self.getStep() == False: 
                    poss = []
                    current_vector = self.recognition3(vector1,euler1,vector2,euler2,limitH1,limitH2)
                    poss = current_vector["poss"]
                    vector100_1 = current_vector["vector1_1"]
        
                    links1 = self.setLinks.links_action4(poss)
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action3()
                    #links1 += self.setLinks.links_action5() 
                   
                    self.links = links1
                    action = 2
                    
            if action == 2:
                if self.getStep() == False: 
                    vector6 = [vector2[0],vector2[1],vector2[2]+300]
                    euler6 = euler2
                    poss = []
                    vector6_1 = Tmodule.Assembly(vector6,euler6)
                    poss.append(vector6_1)

                    links1 = self.setLinks.links_action4(poss)
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action2() 
                    links1 += self.setLinks.links_action3()
                    
                    self.links = links1
                    action = 3
            if action == 3:
                if self.getStep() == False: 
                    return  vector100_1



















    def monivisual(self,link):
        print(link)
        time.sleep(0.1)
        point1 = Coordinate(1,2,3)
        point2 = Coordinate(4,5,6)
        point3 = Coordinate(7,8,9)
        ident = identRuseult()
        ident.Grab.append(point1)
        ident.Code.append(point2)
        ident.Code.append(point3)
        ident.UpperHook.append(point1)
        ident.UpperHook.append(point2)
        ident.UpperHook.append(point3)
        ident.BottomHook.append(point1)
        ident.BottomHook.append(point2)
        ident.BottomHook.append(point3)
        ident.Location.append(point1)
        ident.Location.append(point2)
        ident.Location.append(point3)

        print(ident.Results)
        print(ident.SpindlesNum)
        print(ident.Grab[0].x)
        print(ident.Grab[0].y)
        print(ident.Grab[0].z)
        print(ident.UpperHook[1].x)

        return True,ident




class Coordinate:
    def __init__(self,x,y,z):
        self.x = x
        self.y = y
        self.z = z

class identRuseult:
    def __init__(self):
        self.Mode = 0x83 #功能码
        self.Grab = [] #抓取坐标（纱锭坐标）
        self.Code = [] #二维码坐标
        self.UpperHook =[] #上挂钩
        self.BottomHook = [] #下挂钩
        self.Location = [] #放置位置
        self.Exception = 0 #异常代码
        self.Results = True #识别结果
        self.SpindlesNum = 3 #纱锭个数
        self.ID = "VISUAL"  #流水号
        self.State = 0 #状态（暂时没用）

