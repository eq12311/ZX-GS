#!/usr/bin/env python3
# coding:utf-8
import rospy

import Sdatabase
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
from calculation import calculation
from barcode import DataMatrix

# 上挂钩首次识别位 Y 修正：配置在各自 xxx大圆机信息.txt 的第18列（单位 mm，正数=+Y）
# 例：K45 的 64 号上挂钩那一行末尾加 ",30"
from serialdemo import serialdemo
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
        self.grabs30 = 0 #载台内纱锭个数
        self.setLinks=SetLinks()
        self.sopso = []
        self.grabs50 = []#上一次全局识别后剩余的纱锭位置
        self.grabs51 = []#载台内纱锭所在位置
        self.grabs52 = []
        self.ssqq01 = 0
        self.number_30 = 0#上一次全局识别后剩余的纱锭数量

        # ===== 标定参数(2026-12-17 现场标定, y 两侧各三档) =====
        # 视觉标定姿态为 u=90,v=90,w_cal; 现场抓取/放纱姿态为 u=0,v=90,w(下表 w 均指现场值)
        # 现场 w 与标定档的对应(现场实测映射):
        #   y>0 且 w= 90 或 -90 -> 标定(90,90,-180)   y_pos_w90
        #   y>0 且 w=-180       -> 标定(90,90,-90)    y_pos_w-180
        #   y>0 且 w=0          -> 标定(90,90,90)     y_pos_w0
        #   y<0 且 w=0          -> 标定(90,90,90)     y_neg_w0
        #   y<0 且 w=-180       -> 标定(90,90,-90)    y_neg_w-180
        #   y<0 且 w=-90        -> 标定(90,90,0)      y_neg_w-90
        self.CALIB_SETS = {
            # ---------------- y > 0 ----------------
            'y_pos_w90': {          # 对标定 (90,90,-180)
                'camera_T': np.array([38.4637, 35.6691, 198.082]),
                'rotation': np.array([[ 0.0009, -0.0087,  0.9937],
                                      [-1.0110,  0.0291, -0.0095],
                                      [-0.0316, -1.0290,  0.0460]]),
                'clamp_T1': np.array([140.310, 0, 143.135]),
            },
            'y_pos_w-180': {        # 对标定 (90,90,-90)
                'camera_T': np.array([37.6717, 32.3619, 214.0594]),
                'rotation': np.array([[ 0.00325,  0.00920,  0.98522],
                                      [-1.00540,  0.02383, -0.00281],
                                      [-0.03449, -1.02828,  0.00914]]),
                'clamp_T1': np.array([140.310, 0, 143.135]),
            },
            'y_pos_w0': {           # 对标定 (90,90,90)
                'camera_T': np.array([39.138, 37.207, 215.349]),
                'rotation': np.array([[-0.003,  0.013,  0.985],
                                      [-1.005,  0.003, -0.012],
                                      [-0.011, -1.019,  0.007]]),
                'clamp_T1': np.array([140.310, 0, 143.135]),
            },
            # ---------------- y < 0 ----------------
            'y_neg_w0': {           # 对标定 (90,90,90)
                'camera_T': np.array([29.451, 37.977, 217.110]),
                'rotation': np.array([[ 0.0066,  0.0225,  1.0179],
                                      [-1.0117,  0.0097, -0.0097],
                                      [ 0.0049, -1.0157, -0.0014]]),
                'clamp_T1': np.array([140.310, 0, 143.135]),
            },
            'y_neg_w-180': {        # 对标定 (90,90,-90)
                'camera_T': np.array([33.482, 31.317, 219.510]),
                'rotation': np.array([[-0.0010,  0.0185,  1.0065],
                                      [-1.0086,  0.0269, -0.0181],
                                      [-0.0347, -1.0198,  0.0049]]),
                'clamp_T1': np.array([140.310, 0, 143.135]),
            },
            'y_neg_w-90': {         # 对标定 (90,90,0)
                'camera_T': np.array([35.431, 33.780, 223.218]),
                'rotation': np.array([[ 0.0006,  0.0106,  1.0084],
                                      [-1.0327,  0.0048, -0.0037],
                                      [-0.0146, -1.0165, -0.0144]]),
                'clamp_T1': np.array([140.310, 0, 143.135]),
            },
        }
        self.DEFAULT_CALIB = 'y_neg_w0'   # y 未知时先用它估, 再按实际 y 重选
        self.camera_T = copy.deepcopy(self.CALIB_SETS[self.DEFAULT_CALIB]['camera_T'])
        self.clamp_T1 = copy.deepcopy(self.CALIB_SETS[self.DEFAULT_CALIB]['clamp_T1'])
        #self.clamp_T2 = np.array([372.37762647, 10.5084193 , 126.37275631]) #夹爪偏移
        # self.clamp_T2 = np.array([322.37762647, 30.5084193 , 116.37275631]) #挂钩偏移(本次未标定, 保持原值)
        self.RotationMatrix = copy.deepcopy(self.CALIB_SETS[self.DEFAULT_CALIB]['rotation'])
        self.cal = calculation(self.RotationMatrix)
        self._last_calib_pick = {'euler': {'u':0,'v':90,'w':0}, 'y':0.0,
                                 'w0':0.0, 'exact':True, 'anchor':None,
                                 'name':self.DEFAULT_CALIB}

        self.allSpindle = []
        self.singleSpindle = []

        self.upHooks = []
        self.bottomHooks = []
        self.serialdemo = serialdemo()

    @staticmethod
    def _normalize_w(w):
        """w 归一化到 [-180,180), 使 -270 与 +90 等价"""
        w = ((float(w) + 180.0) % 360.0) - 180.0
        return 180.0 if abs(w + 180.0) < 1e-9 else w

    @staticmethod
    def _ang_dist(a, b):
        """两个角度的最小夹角(度), 范围 [0,180]"""
        return abs(((float(a) - float(b) + 180.0) % 360.0) - 180.0)

    def std_w(self, euler):
        """把任意姿态换算成等价的标准姿态 (0,90,w0), 返回 (w0, exact)
        推导: R(u,90,w) = Rz(w)·Ry(90)·Rx(u) = Rz(w-u)·Ry(90) = R(0,90,w-u)
        因此 v=90 时 w0 = w-u 是严格等价; v≠90 时只做同样的平移近似, exact=False
        """
        u = float(euler['u'])
        v = float(euler['v'])
        w = float(euler['w'])
        w0 = self._normalize_w(w - u)
        exact = self._ang_dist(v, 90.0) < 1e-6
        return w0, exact

    def pick_calib_name(self, world_y, euler):
        """按 物体世界y + 归一化姿态w0 就近选标定组(两侧各三档)
        y>0: w0=0 -> y_pos_w0(标定90,90,90)
             w0=-180 -> y_pos_w-180(标定90,90,-90)
             w0=±90 -> y_pos_w90(标定90,90,-180)
        y<0: w0=0 -> y_neg_w0(标定90,90,90)
             w0=-180 -> y_neg_w-180(标定90,90,-90)
             w0=-90 -> y_neg_w-90(标定90,90,0)
        """
        w0, exact = self.std_w(euler)
        if world_y > 0:
            cand = {0.0: 'y_pos_w0', -180.0: 'y_pos_w-180',
                    90.0: 'y_pos_w90', -90.0: 'y_pos_w90'}
            default = 'y_pos_w0'
        else:
            cand = {0.0: 'y_neg_w0', -180.0: 'y_neg_w-180', -90.0: 'y_neg_w-90'}
            default = self.DEFAULT_CALIB
        anchor = min(cand.keys(), key=lambda a: self._ang_dist(w0, a))
        name = cand[anchor] if self._ang_dist(w0, anchor) <= 45.0 else default
        self._last_calib_pick = {
            'euler': dict(euler), 'y': float(world_y), 'w0': w0,
            'exact': exact, 'anchor': anchor, 'name': name,
        }
        return name

    def apply_calib(self, world_y, euler):
        """按 y/w 选中一组标定并生效(同步 camera_T / clamp_T1 / 旋转矩阵)"""
        name = self.pick_calib_name(world_y, euler)
        c = self.CALIB_SETS[name]
        self.camera_T = copy.deepcopy(c['camera_T'])
        self.clamp_T1 = copy.deepcopy(c['clamp_T1'])
        self.RotationMatrix = copy.deepcopy(c['rotation'])
        self.cal.RotationMatrix = self.RotationMatrix
        info = self._last_calib_pick
        config.log.logger.info(
            "标定选组: 姿态(u=%.3f,v=%.3f,w=%.3f) -> 标准(0,90,%.3f) 严格等价=%s | "
            "物体y=%.2f -> %s | camera_T=%s clamp_T1=%s | 旋转矩阵=%s"
            % (info['euler']['u'], info['euler']['v'], info['euler']['w'], info['w0'],
               info['exact'], info['y'], name,
               np.round(self.camera_T, 3).tolist(),
               np.round(self.clamp_T1, 3).tolist(),
               np.round(self.RotationMatrix, 4).tolist()))
        return name

    def get_real_point(self, ident_point, visual_coordinate, euler):
        """按物体y自动选组: 先用默认组估y, 再按 y/w 重算一次(两组差几mm, 一次即收敛)"""
        base = self.CALIB_SETS[self.DEFAULT_CALIB]
        p = self.cal.GetRealPoint(ident_point, visual_coordinate, euler,
                                  base['camera_T'], base['rotation'])
        name = self.pick_calib_name(p[1], euler)
        if name != self.DEFAULT_CALIB:
            c = self.CALIB_SETS[name]
            p = self.cal.GetRealPoint(ident_point, visual_coordinate, euler,
                                      c['camera_T'], c['rotation'])
        self.apply_calib(p[1], euler)
        return p

    def get_pinch_point(self, real_point, clamp_euler, use_hook=False):
        """按 real_point.y / clamp_euler.w 选组后算夹取点; use_hook=True 用挂钩偏移(未标定)"""
        self.apply_calib(real_point[1], clamp_euler)
        clamp_T = self.clamp_T2 if use_hook else self.clamp_T1
        return self.cal.GetThePinchPoint(real_point, clamp_euler, clamp_T)

    def get_twice_point(self, real_point, euler, hight):
        """按 real_point.y / euler.w 选组后算二次识别点"""
        self.apply_calib(real_point[1], euler)
        return self.cal.GetTwiceIdentPoint(real_point, self.camera_T, euler, hight,
                                           self.RotationMatrix)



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
    #打开夹爪（默认开到 75mm 开口；要指定行程：WriteHoldingRegistersk(gap_mm=70)）
        if link['typeID'] == 3:
            if self.serialdemo.WriteHoldingRegistersk():
                link['State'] = False            
    #关闭夹爪（默认夹到 10mm 开口；要指定行程：WriteHoldingRegistersg(gap_mm=60)）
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
            if link.get('pos') is None:
                link['pos'] = config.poss_zb
            if self.scara.WayPointEx32(link):
                link['State'] = False
    # 开始计算轨迹
        if link['typeID'] == 10:
            if self.scara.WayPointEx33(link):
                link['State'] = False
    # 是否完成计算
        if link['typeID'] == 11:
            if self.scara.WayPointEx34(link):
                link['State'] = False           
    # 启动轨迹
        if link['typeID'] == 12:
            if self.scara.WayPointEx35(link):
                link['State'] = False
    # 轨迹运行状态
        if link['typeID'] == 13:
            if self.scara.ReadRobotState1():
                link['State'] = False
    # 延时
        if link['typeID'] == 14:
            if self.scara.yshi1(link):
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
            if self.scara.WayPointEx4(link):
                link['State'] = False
                    
                
    #视觉识别
        if link['typeID'] == "links_visulIdent":
            resule,self.idantResult = self.ucv.vis_commuications(link)
            config.log.logger.info("执行中")
            self.ssqq01 += 1
            #resule,self.idantResult = self.monivisual(link)
            if  resule and self.idantResult.Exception == 0 :
                link['State'] = False
            if self.ssqq01 >= 5:
                link['State'] = None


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
                        vector = [-92,-920,396]
                        euler =  { 'u':0, 'v':90, 'w':-90}
                        poss = {'x':-97.034,'y':-38.785,'z':86.744,'u':-191.987,'v':36.127,'w':-170.269}
                        #{'x':-98.727,'y':-8.816,'z':121.077,'u':-192.226,'v':39.226,'w':-170}
                        #config.currentaxle = [81.273,8.816,121.077,-13.914,39.226,-170]
                        vector1 = [config.currentPos[0],config.currentPos[1],config.currentPos[2]]
                        euler1 = { 'u':config.currentPos[3], 'v':config.currentPos[4], 'w':config.currentPos[5]}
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
    def tray_platform(self,vector300,euler300,yarn1,parameter3,materialID):
        action1 = 0
        while config.moveState != True:
            if action1 == 0:#初始化
                if self.getStep() == False: 
                    number_1 = 0
                    locations = []
                    grab_vissss_21s = []
                    grab_vissss_20 = []
                    number_2 = 0
                    grabs = []
                    twice_euler = []
                    twice_euler10 = []
                    self.grabs50 = []
                    self.number_30 = 0
                    if self.grabs30 == 0:
                        self.grabs51 = []
                        self.grabs52 = []
                    number_3 = 0  #放纱个数
                    action1 = 4
                    limitH1 = 9999999
                    limitH2 = parameter3+300
                    ss12124 = 0
                    #links1 = []
                    #links1 += self.setLinks.links_action2()
                    #self.links = links1
                    self.sopso,locations = Sdatabase.Sdatabase(materialID)
                    del locations[:min(self.grabs30, len(locations))]
                    
                    
            if action1 == 1:#识别载台中的空/满（2个看点）
                if self.getStep() == False: 
                    
                    if number_1 == 0:
                        vector1 = [-65,-590,570]
                        euler1 =  { 'u':0, 'v':90, 'w':-90}
                        current_vector = self.object_empty(vector300,euler300,vector1,euler1,limitH1,limitH2,parameter3)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    else :
                        vector1 = [-55,-241,580]
                        euler1 =  { 'u':0, 'v':90, 'w':-90}
                        current_vector = self.object_empty(vector300,euler300,vector1,euler1,limitH1,limitH2,parameter3)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    number_2 = 0
                    action1 = 2
                
            if action1 == 2:#计算空位置所在坐标
                if self.getStep() == False:  
                    for i in self.idantResult.Location:
                        location_vis = np.array([i.x,i.y,i.z])
                        location_real = self.get_real_point(vector1, location_vis, euler1)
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
                        
            if action1 == 4:#托盘空满（2个看点）
                if self.getStep() == False: 
                    #time.sleep(10000000.01)
                    
                    if number_1 == 0:
                        vector4 = [-60,341,730]
                        euler4 =  { 'u':-90, 'v':90, 'w':0}
                        current_vector = self.object_empty2(vector300,euler300,vector4,euler4,limitH1,limitH2)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    else :
                        vector4 = [-60,531,730]
                        euler4 =  { 'u':-90, 'v':90, 'w':0}
                        current_vector = self.object_full(vector300,euler300,vector4,euler4,limitH1,limitH2,parameter3,960)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    number_2 = 0
                    action1 = 5
                    
            if action1 == 5:#计算纱锭粗略坐标
                if self.getStep() == False: 
                    for i in self.idantResult.Grab:
                        grab_vis_20 = np.array([i.x,i.y,i.z])
                        grab_real_20 = self.get_real_point(vector4, grab_vis_20, euler4)
                        grab_vissss_20.append(grab_real_20)
                    if number_1 == 0:
                        action1 = 4
                        number_1 += 1
                    else :
                        grab_vissss_21s = self.cal.GetOneList(grab_vissss_20,50)
                        config.log.logger.info("放纱坐标2020"+":"+str(len(grab_vissss_20))+":"+str(grab_vissss_20))
                        config.log.logger.info("放纱坐标2021"+":"+str(len(grab_vissss_21s))+":"+str(grab_vissss_21s))
                        for i in range(len(grab_vissss_21s)):
                            grab_real = grab_vissss_21s[i]
                            vector30 = [0,660]
                            if grab_real[1] < vector30[1]:
                                if grab_real[0] < vector30[0]:
                                    twice_euler_1 = { 'u':2, 'v':90, 'w':-180}
                                    # 相机偏移由 apply_calib/get_real_point 按 y/w 选组, 不再按象限改写
                                    if self.sopso["type"] == 1:
                                        twice_euler10_1 = { 'u':90, 'v':0, 'w':-90}
                                    else:
                                        twice_euler10_1 = { 'u':0, 'v':90, 'w':-180}
                                else:
                                    twice_euler_1 = { 'u':2, 'v':90, 'w':0}
                                    # 相机偏移由 apply_calib/get_real_point 按 y/w 选组, 不再按象限改写
                                    if self.sopso["type"] == 1:
                                        twice_euler10_1 = { 'u':90, 'v':0, 'w':90}
                                    else:
                                        twice_euler10_1 = { 'u':0, 'v':90, 'w':0}
                            else:
                                twice_euler_1 = { 'u':2, 'v':90, 'w':90}
                                # 相机偏移由 apply_calib/get_real_point 按 y/w 选组, 不再按象限改写
                                if self.sopso["type"] == 1:
                                    twice_euler10_1 = { 'u':90, 'v':0, 'w':180}
                                else:
                                    twice_euler10_1 = { 'u':0, 'v':90, 'w':90}
                                    
                            grabs.append(grab_real)
                            twice_euler.append(twice_euler_1)
                            twice_euler10.append(twice_euler10_1)
                            
                        #grabs = self.cal.GetOneList( grabs,100)
                        config.log.logger.info("放纱坐标"+":"+str(len(grabs))+":"+str(grabs))
                        action1 = 6

            if action1 == 6:#识别纱锭精确位置
                if self.getStep() == False: 
                    if len(grabs) > 0 and len(locations) > 0 and number_3 < yarn1:
                        if number_3 == 0:
                            # 光轴对准纱锭中心(hight), 不用 vispoint 偏置, 否则纱锭不在画面中心
                            twice_point = self.cal.GetTwiceIdentPoint(grabs[0],self.camera_T,twice_euler[0],350)
                            twice_point[2] = 500
                            config.log.logger.info("识别纱锭详细位置同侧"+":"+str(twice_point)+":"+str(twice_euler[0]))
                            current_vector = self.single_yarn(vector300,euler300,twice_point,twice_euler[0],limitH1,limitH2)
                            vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                            euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        else :
                            # 光轴对准纱锭中心(hight), 不用 vispoint 偏置
                            twice_point = self.cal.GetTwiceIdentPoint(grabs[0],self.camera_T,twice_euler[0],350)
                            twice_point[2] = 500
                            config.log.logger.info("识别纱锭详细位置不同侧"+":"+str(twice_point)+":"+str(twice_euler[0]))
                            current_vector = self.single_yarn3(vector300,euler300,twice_point,twice_euler[0],limitH1,limitH2)
                            vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                            euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    
                        action1 = 71
                    else :
                        if len(grabs) <= 0 :
                            ccc = 0
                        else:
                            ccc = 1
                        if ss12124 == 0:
                            action1 = 999
                        else:
                            number_1 = 0
                            action1 = 41
                            
            if action1 == 41:#识别载台中的空/满（2个看点）
                if self.getStep() == False: 
                    ss12124 = 0
                    if number_1 == 0:
                        vector4 = [-60,391,730]
                        euler4 =  { 'u':-90, 'v':90, 'w':0}
                        if vector300[1] > 0:
                            current_vector = self.object_full(vector300,euler300,vector4,euler4,limitH1,limitH2,parameter3,960)
                        else:
                            current_vector = self.object_empty2(vector300,euler300,vector4,euler4,limitH1,limitH2)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    else :
                        vector4 = [-60,531,730]
                        euler4 =  { 'u':-90, 'v':90, 'w':0}
                        current_vector = self.object_full(vector300,euler300,vector4,euler4,limitH1,limitH2,parameter3,960)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    number_2 = 0
                    action1 = 5
                    
            if action1 == 71:#识别纱锭精确位置
                if self.getStep() == False: 
                    if len(self.idantResult.Grab) > 0:
                        action1 = 7
                    else:
                        ss12124 = 1
                        grabs.remove(grabs[0])
                        twice_euler.remove(twice_euler[0])
                        twice_euler10.remove(twice_euler10[0])
                        action1 = 61
                        
            if action1 == 61:#识别纱锭精确位置
                if self.getStep() == False: 
                    if len(grabs) > 0 and len(locations) > 0 and number_3 < yarn1:
                        # 光轴对准纱锭中心(hight), 不用 vispoint 偏置
                        twice_point = self.cal.GetTwiceIdentPoint(grabs[0],self.camera_T,twice_euler[0],350)
                        twice_point[2] = 500
                        config.log.logger.info("识别纱锭详细位置同侧"+":"+str(twice_point)+":"+str(twice_euler[0]))
                        current_vector = self.single_yarn_12(vector300,euler300,twice_point,twice_euler[0],limitH1,limitH2)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        action1 = 71
                    else :
                        if len(grabs) <= 0 :
                            ccc = 0
                        else:
                            ccc = 1
                        if ss12124 == 0:
                            action1 = 999
                        else:
                            number_1 = 0
                            action1 = 41
                
            if action1 == 7:#抓放纱
                if self.getStep() == False: 
                    i = self.idantResult.Grab[0]

                    get_vis = np.array([i.x,i.y,i.z])
                    # 视觉是在二次识别姿态(u=2)下拍的, 必须用该姿态换算, 否则 2° 差会带来约 8mm 偏移
                    get_real = self.get_real_point(twice_point, get_vis, twice_euler[0])
                    # 夹爪偏移按 y/w 选组, 不再按 w 临时改写
                    get_point = self.get_pinch_point(get_real, twice_euler10[0])
                    # 取纱高度: 夹爪偏移z改为154后, 若用计算值会比原标定低约34mm, 故仍固定为21
                    get_point[2] = 30
                    #get_point[2] = 145
                    
                    location_put5 = locations.pop(0)   # 取出并前移, 保证每次用不同放置位
                    location_put = [location_put5[0],location_put5[1],location_put5[2]]
                    vector30 = [-29,-648]
                    if location_put[1] > vector30[1]:
                        if location_put[0] < vector30[0]:
                            put_euler = { 'u':0, 'v':90, 'w':-180}
                        else:
                            put_euler = { 'u':0, 'v':90, 'w':0}
                    else:
                        put_euler = { 'u':0, 'v':90, 'w':-90}
                    put_point = self.get_pinch_point(location_put, put_euler)
                    put_point[2] = put_point[2] + 0
                        
                    grabs.pop(0)
                    self.grabs30 += 1

                    config.log.logger.info("抓纱坐标"+str(number_3+1)+":"+str(get_point))
                    config.log.logger.info("抓纱姿态"+str(number_3+1)+":"+str(twice_euler10[0]))
                    config.log.logger.info("抓纱偏移"+str(number_3+1)+":"+str(get_vis))
                    config.log.logger.info("放纱坐标"+str(number_3+1)+":"+str(put_point))
                    config.log.logger.info("放纱姿态"+str(number_3+1)+":"+str(put_euler))
                
                    current_vector = self.grab2(vector300,euler300,get_point,twice_euler10[0],put_point,put_euler,limitH1,limitH2)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                
                    action1 = 6
                    twice_euler.remove(twice_euler[0])
                    twice_euler10.remove(twice_euler10[0])
                    put_point[2] = put_point[2] - 20
                    SS102 = [put_point,put_euler]
                    self.grabs51.append(SS102)
                    location_put[2] = location_put[2]+187
                    self.grabs52.append(location_put)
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
                        ccc = 0
                        action1 = 32

            if action1 == 32:
                if self.getStep() == False: 
                    if len(grabs) <= 0 :
                        ccc = 0
                    else:
                        ccc = 1
                    action1 = 999

            if action1 == 999:#看载台第N个纱锭放位
                if self.getStep() == False: 
                    if len(grabs) <= 0 :
                        ccc = 0
                    else:
                        ccc = 1
                    vector1_1 =Tmodule.Assembly(vector300,euler300)
                    a = {"vector300":vector300,"euler300":euler300}
                    # 相机偏移由 apply_calib/get_real_point 按 y/w 选组, 不再按象限改写
                    return a,ccc,number_3

    #从载台抓纱到纱勾动作组
    def platform_Yarn(self,vector,euler,yarn1,parameter3,project,materialID):
        action2 = 0
        while config.moveState != True:
        
            if action2 == 0:#初始化
                if self.getStep() == False: 
                    number_1 = 0
                    sc1 = []
                    number_3 = 0
                    number_5 = 0
                    number_5_1 = 0
                    number_5_2 = 0
                    number_5_3 = 0              # 上挂钩同位置重复识别次数
                    upperHook_samples = []      # 上挂钩多次识别结果缓存
                    action2 = 1
                    limitH1 = 9999999
                    limitH2 = parameter3+400
                    ssaoao = 0
                    self.sopso,locations = Sdatabase.Sdatabase(materialID)
                
            if action2 == 1:#识别二维码
                if self.getStep() == False: 
                    #vector2 = [-414,-374,888]
                    if number_5 == 0:
                        vector2 = [-500,-185,940]
                        config.log.logger.info("第1次识别二维码")   
                    elif number_5 == 1:
                        vector2 = [-450,-175,940]
                        config.log.logger.info("第2次识别二维码")   
                    else:
                        vector2 = [-550,-145,940]
                        config.log.logger.info("第3次识别二维码")   
                    euler2 =  { 'u':0, 'v':0, 'w':0}
                    if project['task']['endAddress'][0]['buffList'][0] not in [26, 27, 28, 29,30,31]:
                        current_vector = self.QR_code(vector,euler,vector2,euler2,limitH1,limitH2,parameter3)
                        print("QR_code")
                        print(project['task']['endAddress'][0]['buffList'])
                    else:
                        current_vector = self.QR_code_ts(vector,euler,vector2,euler2,limitH1,limitH2,parameter3)
                        print("QR_code_ts")
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    vector5 = []
                    euler5 = []
                    hooks2 = 0
                    hooks3 = 0
                    action2 = 100


            if action2 == 100:    #确认8个挂钩的位置
                if self.getStep() == False:
                    codes = []
                    errorCode = 0
                    for i in self.idantResult.Code:
                        code_vis = np.array([i.x,i.y,i.z])
                        code_real = self.cal.GetRealPoint(vector2,code_vis,euler2,self.camera_T)
                        codes.append(code_real)

                    bottomHook_twice_point = []
                    bottomHook_twice_euler = []
                    bottomHook_twice_1 = []
                    upperHook_twice_point = []
                    upperHook_twice_euler = []

                    fileName = '/home/jyagv/jyznrobot_ws/src/amr_robot/src/'+project['task']['endAddress'][0]['location']+'大圆机信息.txt'
                    #fileName = project['task']['endAddress'][0]['location']+'大圆机信息.txt'
                    code = DataMatrix()
                    result = code.readfile(fileName)
                    #print(result)

                    if result[0] == True:
                        print(result[1])
                    else: 
                        errorCode = result[1]
                        vector1_1 =Tmodule.Assembly(vector300,euler300)
                        a = {"vector300":vector300,"euler300":euler300}
                        return False,a,errorCode

                    DataMatrixInfo = result[1]
                    config.log.logger.info("数据参数"+":"+str(DataMatrixInfo))
                    DataMatrixLocation = self.idantResult.Code
                    targetHook = project['task']['endAddress'][0]['buffList']
                    result = code.getHookNumber(DataMatrixInfo,DataMatrixLocation,targetHook)
                    
                    print(DataMatrixInfo)
                    print(DataMatrixLocation)
                    print(targetHook)
                    config.log.logger.info("参数"+":"+str(result))

                    if result[0] == True:
                        print(result[0])
                        print(str(result[1]))
                        print(result[2])
                        print(result[3])                       
                        #useHook = result[3]
                    else:                    
                        errorCode = result[1]
                        vector1_1 =Tmodule.Assembly(vector300,euler300)
                        a = {"vector300":vector300,"euler300":euler300}
                        return False,a,errorCode

                    useHook = result[2]
                    #hookLoc = code.getFirstLocation(result[1],result[2])                    
                    #for i in result[3]:
                    #    useHook.append((i-1)%6)

                    self.upperHooks = []
                    self.bottomHooks = []
                    for i in result[3]:
                        hook_vis = np.array([i[0],i[1],i[2]])
                        hook_real = self.cal.GetRealPoint(vector2,hook_vis,euler2,self.camera_T)
                        self.bottomHooks.append(hook_real)

                    for i in result[4]:
                        hook_vis = np.array([i[0],i[1],i[2]])
                        hook_real = self.cal.GetRealPoint(vector2,hook_vis,euler2,self.camera_T)
                        self.upperHooks.append(hook_real)
                        print("参数253502020222")
                        print(self.upperHooks)
                    # 下挂钩按 hookList 里 slanting 挂钩的顺序一一对应，用于取文件第18列的Y修正
                    slantingHooks = [h for h in result[1] if h['hootHype'] == 'slanting']
                    for i in range (0,int(len(self.bottomHooks)/2)):
                        hook_long = self.bottomHooks[i*2+1]
                        hook_short = self.bottomHooks[i*2+0]
                        direction = hook_short - hook_long
                        v = math.atan2(direction[2],(direction[0]**2 + direction[1]**2)**0.5)/math.pi*180-90
                        w = math.atan2(direction[1],direction[0])/math.pi*180 +180
                        #w = math.atan2(direction[1],direction[0])/math.pi*180 
                        twice_euler = { 'u':0, 'v':v, 'w':w}
                        real_point = (self.bottomHooks[i*2] + self.bottomHooks[i*2+1])/2
                        #twice_point = self.cal.GetTwiceIdentPoint(real_point,self.camera_T,twice_euler,350)
                        twice_point = self.cal.GetTwiceIdentPoint2(real_point,self.camera_T,twice_euler,np.array([-70,0,370]))
                        yAdjust = slantingHooks[i].get('yAdjust', 0.0) if i < len(slantingHooks) else 0.0
                        if yAdjust:
                            twice_point[1] += yAdjust
                            config.log.logger.info(
                                "下挂钩{}首次识别位Y修正{:+.1f}(文件第18列) -> {}".format(
                                    slantingHooks[i]['id'], yAdjust, twice_point))
                        
                        bottomHook_twice_point.append(twice_point)
                        bottomHook_twice_euler.append(twice_euler)
                        bottomHook_twice_1.append(direction)
                        
                        vector13 = copy.deepcopy(twice_point)
                        euler13 = copy.deepcopy(twice_euler)
                        config.log.logger.info("挂钩二次识别坐标"+str(i)+":"+str(twice_point)+str(twice_euler))

                    # 上挂钩按 hookList 里 level 挂钩的顺序一一对应，用于取文件第18列的Y修正
                    levelHooks = [h for h in result[1] if h['hootHype'] == 'level']
                    for i in range (0,int(len(self.upperHooks)/2)):
                        hook_long = self.upperHooks[i*2+1]
                        hook_short = self.upperHooks[i*2+0]
                        direction = hook_short - hook_long
                        v = math.atan2(direction[2],(direction[0]**2 + direction[1]**2)**0.5)/math.pi*180-90
                        w = math.atan2(direction[1],direction[0])/math.pi*180 +180
                        twice_euler = { 'u':0, 'v':v, 'w':w}
                        real_point = (self.upperHooks[i*2] + self.upperHooks[i*2+1])/2
                        #twice_point = self.cal.GetTwiceIdentPoint(real_point,self.camera_T,twice_euler,350)
                        twice_point = self.cal.GetTwiceIdentPoint2(real_point,self.camera_T,twice_euler,np.array([-70,0,370]))
                        yAdjust = levelHooks[i].get('yAdjust', 0.0) if i < len(levelHooks) else 0.0
                        if yAdjust:
                            twice_point[1] += yAdjust
                            config.log.logger.info(
                                "上挂钩{}首次识别位Y修正{:+.1f}(文件第18列) -> {}".format(
                                    levelHooks[i]['id'], yAdjust, twice_point))
                        upperHook_twice_point.append(twice_point)
                        upperHook_twice_euler.append(twice_euler)
                        
                        vector13 = copy.deepcopy(twice_point)
                        euler13 = copy.deepcopy(twice_euler)
                        config.log.logger.info("挂钩二次识别坐标"+str(i)+":"+str(twice_point)+str(twice_euler))


                    bottomHook_vis = []
                    upperHook = []
                    action2 = 2
                    bottomHook = []

            if action2 == 2:#识别下方3个斜挂钩
                if self.getStep() == False: 
                    print("参数0000000000000")
                    print(bottomHook_twice_point)
                    print(bottomHook_twice_euler)
                    config.log.logger.info("挂钩二次识别坐标"+":"+str(bottomHook_twice_point)+str(bottomHook_twice_euler)) 
                    if bottomHook_twice_point == []:
                        action2 = 200
                    else :
                        if number_5_1 == 0:
                            vector3 = bottomHook_twice_point[hooks2]
                            euler3 =  bottomHook_twice_euler[hooks2]
                            vector3_2021 = copy.deepcopy(vector3)
                            euler3_2021 = copy.deepcopy(euler3)
                            #direction2 = bottomHook_twice_1[0]
                            #vector3,euler3,ss00s101 = self.cal.orbit_ident_point(direction2/2,self.camera_T,euler3, vector3,direction2,3)
                            config.log.logger.info("第1次识别斜挂钩")   
                        elif number_5_1 == 1:
                            direction2 = bottomHook_twice_1[0]
                            #vector3,euler3,ss00s101 = self.cal.orbit_ident_point(direction2/2,self.camera_T,euler3, vector3,direction2,3)
                            vector3[1] = vector3_2021[1] + 50
                            config.log.logger.info("第2次识别斜挂钩")   
                        else:
                            direction2 = bottomHook_twice_1[0]
                            vector3[1] = vector3_2021[1] + 20
                            #vector3,euler3,ss00s101 = self.cal.orbit_ident_point(direction2/2,self.camera_T,euler3, vector3,direction2,-3)
                            config.log.logger.info("第3次识别斜挂钩")  
                        
                        config.log.logger.info("挂钩二次识别坐标200"":"+str(vector3)+str(euler3))
                        vector3_2021 = copy.deepcopy(vector3)
                        euler3_2021 = copy.deepcopy(euler3)
                        if 'v' in euler3 and math.isnan(euler3['v']):  
                            if number_5 < 3: 
                                number_5 += 1
                                hookList = [] 
                                grabs = []
                                action2 = 1
                                print("参数11111111111111")
                            else:
                                hookList = [] 
                                grabs = []
                                bottomHook_twice_point = []
                                bottomHook_twice_euler = []
                                upperHook_twice_point = []
                                upperHook_twice_euler = []
                                bottomHook_twice_point.append(([-224.21552371, -152.21878957,  669.28195915]))
                                bottomHook_twice_euler.append({'u': 0, 'v': -118.70720388686294, 'w': 188.1301656574744})
                                upperHook_twice_point.append(([-40.23514044, 178.38787883, 800.28879715]))
                                upperHook_twice_euler.append({'u': 0, 'v': -94.5857796335916, 'w': 176.83357726723506})
                                action2 = 2
                                print("参数222222222222222222222")
                        else:
                            print("参数66666666666666666666666666666")
                            if  hooks2 == 0:                
                                if vector3[2] <=580:
                                    vector3[2] = 580 
                                current_vector = self.hooks_code1(vector300,euler300,vector3,euler3)
                                vector3_3 = copy.deepcopy(vector3)
                                print("参数333333333333333333")
                                #onfig.log.logger.info("上挂钩识别点位"+":"+str(vector3)+str(euler3))
                            else:
                                if vector3[2] <=580:
                                    vector3[2] = 580   
                                current_vector = self.hooks_code(vector300,euler300,vector3,euler3)
                                print("参数444444444444444444444444")

                            vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                            euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                            print("参数555555555555555555555555")
                            hooks2 += 1
                            hooks3 += 1
                            action2 = 3

            if action2 == 3:#记录3个挂钩数据
                if self.getStep() == False: 
                    for i in self.idantResult.BottomHook:
                        vis_hook = np.array([i.x,i.y,i.z])
                        hook_real = self.get_real_point(vector3, vis_hook, euler3)
                        bottomHook.append(hook_real)                   
                    if hooks2 < len(bottomHook_twice_point):
                        action2 = 2
                    elif len(bottomHook) == 0:
                        if number_5_1 < 3: 
                            number_5_1 += 1
                            action2 = 2
                        else:
                            config.log.logger.info("异常结束"+":"+str(project['task']['endAddress'][0]['buffList']))
                            ssaoao = 1
                            action2 = 203
                    else :
                        print(bottomHook)
                        action2 = 200
                        hooks2 = 0

            if action2 == 200:#识别2个水平上挂钩
                if self.getStep() == False: 
                    config.log.logger.info("挂钩二次识别坐标"+":"+str(upperHook_twice_point)+str(upperHook_twice_euler)) 
                    if upperHook_twice_point == []:
                        action2 = 202
                    else :
                        if number_5_2 == 0:
                            vector3 = upperHook_twice_point[hooks2]
                            euler3 =  upperHook_twice_euler[hooks2]
                            config.log.logger.info("第1次识别上挂钩")   
                        elif number_5_2 == 1:
                            vector3[1] = vector3[1] + 30
                            config.log.logger.info("第2次识别上挂钩")   
                        else:
                            vector3[1] = vector3[1] - 30
                            config.log.logger.info("第3次识别上挂钩") 

                        if  hooks3 == 0:     
                            if vector3[2] <=670:
                                vector3[2] = 670   
                            current_vector = self.hooks_code3(vector300,euler300,vector3,euler3)
                        else:
                            if vector3[2] <=670:
                                vector3[2] = 670   
                            current_vector = self.hooks_code2(vector300,euler300,vector3,euler3)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        hooks2 += 1
                        action2 = 201

            if action2 == 201:#记录相应上挂钩数据（同位置识别3次取平均）
                if self.getStep() == False: 
                    if len(self.idantResult.UpperHook) > 0:
                        sample = []
                        for i in self.idantResult.UpperHook:
                            vis_hook = np.array([i.x,i.y,i.z])
                            sample.append(self.get_real_point(vector3, vis_hook, euler3))
                        upperHook_samples.append(sample)
                        number_5_3 += 1

                    if 0 < number_5_3 < 3:
                        # 机器人不动，在同一位置再识别一次，累计3次
                        config.log.logger.info("上挂钩同位置重复识别第{}次".format(number_5_3 + 1))
                        self.ssqq01 = 0     # 防累计5次后视觉指令被置None而跳过
                        self.links = self.setLinks.links_visulIdent(Mode = 0x83,visualType = 0,ID = "VISUAL")
                        action2 = 201
                    else:
                        # 3次识别成功结果取平均
                        if len(upperHook_samples) > 0:
                            n = min(len(s) for s in upperHook_samples)
                            for k in range(n):
                                avg_point = np.mean([s[k] for s in upperHook_samples], axis=0)
                                upperHook.append(avg_point)
                            config.log.logger.info("上挂钩{}次识别平均坐标:{} -> {}".format(
                                len(upperHook_samples),
                                [s[0].tolist() for s in upperHook_samples],
                                np.array(upperHook[-n:]).tolist()))
                        number_5_3 = 0
                        upperHook_samples = []

                        if hooks2 < len(upperHook_twice_point):
                            action2 = 200
                            config.log.logger.info("上挂钩坐标"+":"+str(upperHook[-1]))
                        elif len(upperHook) == 0:
                            if number_5_2 < 3: 
                                number_5_2 += 1
                                action2 = 200
                            else:
                                config.log.logger.info("异常结束"+":"+str(project['task']['endAddress'][0]['buffList']))
                                ssaoao = 1
                                action2 = 203
                        else:
                            action2 = 202
                            config.log.logger.info("全部上挂钩坐标"+":"+str(upperHook))
                        
            if action2 == 202:
                code2 = [codes[0],codes[len(codes)-1]]
                self.bottomHooks2=self.cal.GetAllBelowVector(code2+bottomHook,280,300,90)
                siai1 = [1]
                if len(self.bottomHooks2) >= 2:
                    self.bottomHooks2 = self.bottomHooks2 + siai1
                self.bottomHooks = []
                hookList = []

                self.uppermHooks=self.cal.GetAllAboveVector(code2+upperHook,255,90)
                siai1 = [0]
                if len(self.uppermHooks) >= 2:
                    self.uppermHooks = self.uppermHooks + siai1
                self.bottomHooks = self.uppermHooks + self.bottomHooks2
                config.log.logger.info("全部挂纱坐标"+":"+str(self.bottomHooks))
                action2 = 203
                grabs = []    
                grabs1 = []
                    
            if action2 == 203:#有识别上纱锭时的额外过渡点
                if self.getStep() == False: 
                    poss = []
                    vector3_3 = {'x':-159.828,'y':-89.573,'z':-69.553,'u':-192.223,'v':108.702,'w':-184.475}
                    current_vector = self.Straight_to_the_point1(vector3_3)
                    vector300 = np.array([-446,-200,754])
                    euler300 = { 'u':19, 'v':-89, 'w':169}
                    if ssaoao == 0:
                        action2 = 4
                    else :
                        grabs = [] 
                        hookList = []
                        action2 = 996
                   
            if action2 == 4:#识别载台中的空/满（2个看点）
                if self.getStep() == False: 
                    if self.number_30  >= len(self.grabs50):
                        s20130 = 0
                        if len(self.grabs51) == 0:  #判断载台内是否有预识别的纱锭
                            if number_1 == 0:
                                vector6 = [-45,-650,540]
                                euler6 =  { 'u':0, 'v':90, 'w':-90}
                                if project['task']['endAddress'][0]['buffList'][0] not in [26, 27, 28, 29,30,31]:
                                    current_vector = self.object_empty1(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3,730)
                                else:
                                    current_vector = self.object_empty1_ts(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3,730)
                                vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                                euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                            elif number_1 == 1:
                                vector6 = [-45,-500,540]
                                euler6 =  { 'u':0, 'v':90, 'w':-90}
                                current_vector = self.object_full(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3,730)
                                vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                                euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                            else :
                                vector6 = [-45,-259,540]
                                euler6 =  { 'u':0, 'v':90, 'w':-90}
                                current_vector = self.object_full(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3,730)
                                vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                                euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                            number_2 = 0
                            config.log.logger.info("全局纱锭所在位置sss1015"+":")
                            action2 = 5
                        else:
                            vector6 = [-45,-650,540]
                            euler6 =  { 'u':0, 'v':90, 'w':-90}
                            if project['task']['endAddress'][0]['buffList'][0] not in [26, 27, 28, 29,30,31]:
                                current_vector = self.object_empty100(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3)
                            else:
                                current_vector = self.object_empty100_ts(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3)
                            vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                            euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                            self.grabs50 = self.grabs52[::-1]
                            config.log.logger.info("全局纱锭所在位置sss1010"+":"+str(self.grabs50)+str(len(self.grabs50)))
                            config.log.logger.info("全局纱锭所在位置sss1012"+":"+str(self.grabs51)+str(len(self.grabs51)))
                            config.log.logger.info("全局纱锭所在位置sss1013"+":"+str(self.grabs52)+str(len(self.grabs52)))
                            action2 = 6
                    else :
                        vector6 = [-45,-650,540]
                        euler6 =  { 'u':0, 'v':90, 'w':-90}
                        if project['task']['endAddress'][0]['buffList'][0] not in [26, 27, 28, 29,30,31]:
                            current_vector = self.object_empty100(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3)
                        else:
                            current_vector = self.object_empty100_ts(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        s20130 = 1
                        action2 = 6
                
            if action2 == 5:#计算空位置所在坐标
                if self.getStep() == False: 
                    for i in self.idantResult.Grab:
                        grab_vis = np.array([i.x,i.y,i.z])
                        grab_real = self.get_real_point(vector6, grab_vis, euler6)
                        vector30 = [-29,-668]
                        config.log.logger.info("纱锭所在位置"+":"+str(grab_real))                                                                           
                        grabs.append(grab_real)

                    if number_1 < 2:
                        number_1 += 1
                        action2 = 4
                    else  :
                        self.grabs50 = self.cal.GetOneList(grabs,100)
                        self.number_30 = 0
                        vector3_3 = {'x':-97.034,'y':-38.785,'z':86.744,'u':-191.987,'v':36.127,'w':-170.269}
                        poss.append
                        current_vector = self.Straight_to_the_point1(vector3_3)
                        vector300 = np.array([-92,-920,396])
                        euler300 = { 'u':0, 'v':90, 'w':-90}
                        config.log.logger.info("全局纱锭所在位置"+":"+str(self.grabs50)+str(len(self.grabs50)))
                        action2 = 6
                    
            if action2 == 40:#识别载台中的空/满（2个看点）
                if self.getStep() == False: 
                    if number_1 == 0:
                        vector6 = [-45,-650,540]
                        euler6 =  { 'u':0, 'v':90, 'w':-90}
                        current_vector = self.object_full(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3,782)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    elif number_1 == 1:
                        vector6 = [-45,-450,540]
                        euler6 =  { 'u':0, 'v':90, 'w':-90}
                        current_vector = self.object_full(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3,782)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        
                    else :
                        vector6 = [-45,-259,540]
                        euler6 =  { 'u':0, 'v':90, 'w':-90}
                        current_vector = self.object_full(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3,782)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    number_2 = 0
                    action2 = 50
                
            if action2 == 50:#计算空位置所在坐标
                if self.getStep() == False: 
                    for i in self.idantResult.Grab:
                        grab_vis = np.array([i.x,i.y,i.z])
                        grab_real = self.get_real_point(vector6, grab_vis, euler6)
                        vector30 = [-29,-668]
                        config.log.logger.info("纱锭所在位置"+":"+str(grab_real))                                                                           
                        
                        grabs.append(grab_real)

                    if number_1 < 2:
                        number_1 += 1
                        action2 = 40
                    else  :
                        self.grabs50 = self.cal.GetOneList(grabs,100)
                        self.number_30 = 0
                        vector3_3 = {'x':-97.034,'y':-38.785,'z':86.744,'u':-191.987,'v':36.127,'w':-170.269}
                        poss.append
                        current_vector = self.Straight_to_the_point1(vector3_3)
                        vector300 = np.array([-92,-920,396])
                        euler300 = { 'u':0, 'v':90, 'w':-90}
                        config.log.logger.info("全局纱锭所在位置"+":"+str(self.grabs50)+str(len(self.grabs50)))
                        action2 = 60
                    
            if action2 == 6:#识别单个纱锭
                if self.getStep() == False: 
                    if number_3  < len(useHook):
                        if self.number_30  < len(self.grabs50):
                            vector30 = [-29,-668]
                            
                            if self.grabs50[self.number_30][1] > vector30[1]:
                                if self.grabs50[self.number_30][0] < vector30[0]:
                                    euler7 = { 'u':0, 'v':90, 'w':-180}
                                else:
                                    euler7 = { 'u':0, 'v':90, 'w':0}
                            else:
                                euler7 = { 'u':0, 'v':90, 'w':-90}
                                
                            vector8 = self.get_twice_point(self.grabs50[self.number_30], euler7, 400)
                            config.log.logger.info("纱锭识别位置"+":"+str(vector8))
                            config.log.logger.info("纱锭识别位置集群"+":"+str(self.grabs50))
                            if self.sopso["type"] == 1:
                                vector8[0] = vector8[0]
                                vector8[2] = vector8[2] +250
                                vector8[1] = vector8[1] - 30

                            current_vector = self.single_yarn(vector300,euler300,vector8,euler7,limitH1,limitH2)
                            vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                            euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                            action2 = 7
                        else:
                            number_1 = 0
                            action2 = 40
                    else :
                        action2 = 998

            if action2 == 60:#识别单个纱锭
                if self.getStep() == False: 
                    if number_3  < len(useHook):
                        if self.number_30  < len(self.grabs50):
                            vector30 = [-29,-668]
                            if self.grabs50[self.number_30][1] > vector30[1]:
                                if self.grabs50[self.number_30][0] < vector30[0]:
                                    euler7 = { 'u':0, 'v':90, 'w':-180}
                                else:
                                    euler7 = { 'u':0, 'v':90, 'w':0}
                            else:
                                euler7 = { 'u':0, 'v':90, 'w':-90}
                                
                            vector8 = self.get_twice_point(self.grabs50[self.number_30], euler7, 400)
                            config.log.logger.info("纱锭识别位置"+":"+str(vector8))
                            config.log.logger.info("纱锭识别位置集群"+":"+str(self.grabs50))
                            vector8[2] = vector8[2] +80

                            current_vector = self.single_yarn(vector300,euler300,vector8,euler7,limitH1,limitH2)
                            vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                            euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                            action2 = 7
                        else:
                            number_1 = 0
                            action2 = 998
                    else :
                        action2 = 998
                        
            if action2 == 7:#上纱动作
                if self.getStep() == False: 
                    if  number_3  < len(useHook) and len(self.idantResult.Grab) > -1: 
                        if len(self.bottomHooks) > number_3*3:

                            euler11 = euler7
                            i = self.idantResult.Grab[0]
                            grab_vis = np.array([i.x,i.y,i.z])
                            grab_real = self.get_real_point(vector8, grab_vis, euler7)
                            if self.sopso["type"] == 1:
                                euler11['v'] = euler11['v'] - 90
                            # 夹爪偏移按 y/w 选组, 不再按 w 临时改写
                            grab_point = self.get_pinch_point(grab_real, euler11)
                            if len(self.grabs51) > 0:
                                grab_point[2] = self.grabs51[len(self.grabs51) - 1][0][2]
                                del self.grabs51[-1]
                                del self.grabs52[-1]
                                self.grabs30 -= 1
                            #grab_point[2] = 220
                            grab_point[2] = 110
                            #grab_point[2] = 142

                            hook_long = self.bottomHooks[number_3*3]
                            hook_short = self.bottomHooks[number_3*3+1]
                            direction = hook_short - hook_long
                            v = math.atan2(-direction[2],(direction[0]**2 + direction[1]**2)**0.5)/math.pi*180
                            w = math.atan2(direction[1],direction[0])/math.pi*180
                            if self.sopso["type"] == 1:
                                grab_euler = { 'u':0, 'v':v, 'w':w+90}
                            else:
                                grab_euler = { 'u':0, 'v':v, 'w':w}

                            if project['task']['endAddress'][0]['buffList'][0] not in [26, 27, 28, 29,30,31]:
                                self.clamp_T2 = np.array([342.37762647, 0.5084193 , 115.37275631]) #夹爪偏移（x,y,z(上减下加)）
                                # self.clamp_T2 = np.array([342.37762647, -0.5084193 , 115.37275631]) #夹爪偏移（x,y,z(上减下加)）gui
                                gua_long = self.cal.GetThePinchPoint(hook_long,grab_euler,self.clamp_T2)
                                self.clamp_T2 = np.array([312.37762647, 0.5084193 , 115.37275631]) #夹爪偏移
                                # self.clamp_T2 = np.array([302.37762647, -1.5084193 , 115.37275631]) #夹爪偏移 gui
                                gua_short = self.cal.GetThePinchPoint(hook_short,grab_euler,self.clamp_T2)
                            else:
                                self.clamp_T2 = np.array([352.37762647, 0.5084193 , 115.37275631]) #夹爪偏移
                                gua_long = self.cal.GetThePinchPoint(hook_long,grab_euler,self.clamp_T2)
                                self.clamp_T2 = np.array([342.37762647, 0.5084193 , 115.37275631]) #夹爪偏移
                                gua_short = self.cal.GetThePinchPoint(hook_short,grab_euler,self.clamp_T2)
                                
                            # 上挂前过渡点(长端)X左移40mm（现场调整）
                            gua_long[0] -= 55
                            config.log.logger.info("抓纱坐标"+str(number_3)+":"+str(grab_point))
                            config.log.logger.info("抓纱姿态"+str(number_3)+":"+str(euler11))
                            config.log.logger.info("过渡坐标"+str(number_3)+":"+str(gua_long))
                            config.log.logger.info("上挂坐标"+str(number_3)+":"+str(gua_short))
                            config.log.logger.info("上挂姿态"+str(number_3)+":"+str(grab_euler))
                            
                            if self.bottomHooks[number_3*3+2] == 0:
                                 if project['task']['endAddress'][0]['buffList'][0] in [26, 27, 28, 29,30,31]:
                                      current_vector = self.grab1_ts(vector300,euler300,grab_point,euler11,gua_long,grab_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3)
                                 else:
                                      current_vector = self.grab1(vector300,euler300,grab_point,euler11,gua_long,grab_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3)
                            else:
                                 if project['task']['endAddress'][0]['buffList'][0] in [3,5,21,23,39,41,57,59]:
                                      current_vector = self.grab1_ts2(vector300,euler300,grab_point,euler11,gua_long,grab_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3)
                                 else:
                                      current_vector = self.grab1_ts1(vector300,euler300,grab_point,euler11,gua_long,grab_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3)
                            derVector =np.array(((np.mat(self.RotationMatrix)).I)@(hook_long - hook_short))[0]
                            #code.saveAangle(fileName,derVector,useHook[number_3])#记录挂钩数据                        
                            self.vector1000.append(grab_point)
                            self.vector1001.append(gua_long)
                            self.euler1000.append(grab_euler)
                            self.vector1002.append(gua_short)
                            

                            config.SingleSpindle = np.array([0,0,0])
                        
                            vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                            euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                            hookList.append(useHook[number_3])
                            self.number_30 += 1
                            number_3 += 1
                            
                            action2 = 6
                        else :
                            action2 = 999
                    else :
                        action2 = 999
                        
            if action2 == 71:#上纱动作
                if self.getStep() == False: 
                    if  number_3  < len(useHook) and len(self.grabs51)> 0: 
                        if len(self.bottomHooks) > number_3*2:

                            s0101 = self.grabs51[len(self.grabs51) - 1]
                            euler11 = s0101[1]
                            grab_point = s0101[0]
                            

                            hook_long = self.bottomHooks[number_3*2]
                            hook_short = self.bottomHooks[number_3*2+1]
                            direction = hook_short - hook_long
                            v = math.atan2(-direction[2],(direction[0]**2 + direction[1]**2)**0.5)/math.pi*180
                            w = math.atan2(direction[1],direction[0])/math.pi*180
                            if self.sopso["type"] == 1:
                                grab_euler = { 'u':0, 'v':v, 'w':w+90}
                            else:
                                grab_euler = { 'u':0, 'v':v, 'w':w}

                            if project['task']['endAddress'][0]['buffList'][0] not in [34,35]:
                                self.clamp_T2 = np.array([322.37762647, 10.5084193 , 116.37275631]) #夹爪偏移
                            else:
                                self.clamp_T2 = np.array([322.37762647, 45.5084193 , 116.37275631]) #夹爪偏移
                            gua_long = self.cal.GetThePinchPoint(hook_long,grab_euler,self.clamp_T2)
                            gua_short = self.cal.GetThePinchPoint(hook_short,grab_euler,self.clamp_T2)

                            # 上挂前过渡点(长端)X左移40mm（现场调整）
                            gua_long[0] -= 55
                            config.log.logger.info("抓纱坐标"+str(number_3)+":"+str(grab_point))
                            config.log.logger.info("抓纱姿态"+str(number_3)+":"+str(euler11))
                            config.log.logger.info("过渡坐标"+str(number_3)+":"+str(gua_long))
                            config.log.logger.info("上挂坐标"+str(number_3)+":"+str(gua_short))
                            config.log.logger.info("上挂姿态"+str(number_3)+":"+str(grab_euler))

                            if project['task']['endAddress'][0]['buffList'][0] not in [26, 27, 28, 29,30,31]:
                                current_vector = self.grab1(vector300,euler300,grab_point,euler11,gua_long,grab_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3)
                            else:
                                current_vector = self.grab1_ts(vector300,euler300,grab_point,euler11,gua_long,grab_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3)
                            derVector =np.array(((np.mat(self.RotationMatrix)).I)@(hook_long - hook_short))[0]
                            #code.saveAangle(fileName,derVector,useHook[number_3])#记录挂钩数据                        
                            self.vector1000.append(grab_point)
                            self.vector1001.append(gua_long)
                            self.euler1000.append(grab_euler)
                            self.vector1002.append(gua_short)
                            self.grabs30 -= 1
                            
                            config.SingleSpindle = np.array([0,0,0])
                        
                            vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                            euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                            hookList.append(useHook[number_3])
                            self.number_30 += 1
                            number_3 += 1
                            
                            del self.grabs51[-1]
                            config.log.logger.info("上纱剩余纱锭"+":"+str(self.grabs51))
                            action2 = 72
                        else :
                            action2 = 999
                    else :
                        action2 = 999
                        
            if action2 == 72:#识别单个纱锭
                if self.getStep() == False: 
                    if number_3  < len(useHook):
                        s01012 = copy.deepcopy(self.grabs51[len(self.grabs51) - 1])
                        euler7 = s01012[1]
                        vector8 = s01012[0]
                        vector8[2] = 400
                        config.log.logger.info("纱锭识别位置"+":"+str(vector8))
                        config.log.logger.info("纱锭识别位置集群"+":"+str(self.grabs50))
                        current_vector = self.Straight_to_the_point(vector8,euler7)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        action2 = 71
                    else:
                        action2 = 999

            if action2 == 997:#识别载台中的空/满（2个看点）
                if self.getStep() == False: 
                    vector6 = [-45,-650,540]
                    euler6 =  { 'u':0, 'v':90, 'w':-90}
                    if project['task']['endAddress'][0]['buffList'][0] not in [26, 27, 28, 29,30,31]:
                        current_vector = self.object_empty100(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3)
                    else:
                        current_vector = self.object_empty100_ts(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    action2 = 998
                    
            if action2 == 996:#识别载台中的空/满（2个看点）
                if self.getStep() == False: 
                    vector6 = [-45,-650,540]
                    euler6 =  { 'u':0, 'v':90, 'w':-90}
                    if project['task']['endAddress'][0]['buffList'][0] not in [26, 27, 28, 29,30,31]:
                        current_vector = self.object_empty100(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3)
                    else:
                        current_vector = self.object_empty100_ts(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    action2 = 999

            if action2 == 998:#异常结束
                if self.getStep() == False: 
                    vector1_1 = []
                    vector1_1 =Tmodule.Assembly(vector300,euler300)
                    a = {"vector300":vector300,"euler300":euler300}
                    hookList2 = sorted(hookList)
                    return True,a,hookList2,len(grabs)-len(hookList2)
                    config.log.logger.info("异常结束")
            
            if action2 == 999:#正常结束
                if self.getStep() == False: 
                    vector1_1 =Tmodule.Assembly(vector300,euler300)
                    a = {"vector300":vector300,"euler300":euler300}
                    hookList2 = sorted(hookList)
                    return True,a,hookList2,len(grabs)-len(hookList2)
                    config.log.logger.info("正常结束")


    #从纱架抓纱到载盘
    def Yarn_platform(self,vector300,euler300,yarn1,parameter3,project,materialID):
        action3 = 0
        while config.moveState != True:

            if action3 == 0:#初始化
                if self.getStep() == False: 
                    number_1 = 0
                    grabs = []
                    number_3 = 0
                    number_4 = yarn1
                    locations = []
                    action3 = 1
                    limitH1 = 9999999
                    limitH2 = parameter3+250
                    self.sopso,locations = Sdatabase.Sdatabase(materialID)

            if action3 == 1:#识别载台中的空/满（2个看点）
                if self.getStep() == False: 
                    if number_1 == 0:
                        vector1 = [-45,-570,540]
                        euler1 =  { 'u':0, 'v':90, 'w':-90}
                        current_vector = self.object_empty(vector300,euler300,vector1,euler1,limitH1,limitH2,parameter3)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    else :
                        vector1 = [-45,-321,540]
                        euler1 =  { 'u':0, 'v':90, 'w':-90}
                        current_vector = self.object_empty(vector300,euler300,vector1,euler1,limitH1,limitH2,parameter3)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    number_2 = 0
                    action3 = 2
                
            if action3 == 2:#计算空位置所在坐标
                if self.getStep() == False: 
                    
                    for i in self.idantResult.Location:
                        location_vis = np.array([i.x,i.y,i.z])
                        location_real = self.get_real_point(vector1, location_vis, euler1)
                        locations.append(location_real)
                        config.log.logger.info("放置位置法兰盘"+":"+str(location_real)) 
                        config.log.logger.info("放置识别点与偏移"+":"+str(vector1)+str(location_vis)) 
                    if number_1 == 0:
                        action3 = 1
                        number_1 += 1
                    else :
                        locations = self.cal.GetOneList(locations,100)
                        config.log.logger.info("放置点"+":"+str(vector1)+str(locations)) 
                        action3 = 3
                
            if action3 == 3:#识别二维码
                if self.getStep() == False: 
                    vector3 = [-500,46,841]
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
                        code_real = self.get_real_point(vector3, code_vis, euler3)
                        codes.append(code_real)

                    #upHook = []
                    #for i in self.idantResult.UpperHook:
                    #    hook_vis = np.array([i.x,i.y,i.z])
                    #    hook_real = self.get_real_point(vector3, hook_vis, euler3)
                    #    upHook.append(hook_real)

                    #bottomHook = []
                    #for i in self.idantResult.BottomHook:
                    #    hook_vis = np.array([i.x,i.y,i.z])
                    #    hook_real = self.get_real_point(vector3, hook_vis, euler3)
                    #    bottomHook.append(hook_real)

                    #self.bottomHooks=self.cal.GetAllBelowVector(codes+upHook,250,85,400)
                    

                    #bottomHook_twice_point = []
                    #bottomHook_twice_euler = []

                    bottomHook_twice_point = []
                    bottomHook_twice_euler = []
                    fileName = '/home/jyagv/jyznrobot_ws/src/amr_robot/src/'+project['task']['startAddress'][0]['location']+'大圆机信息.txt'
                    #fileName = project['task']['startAddress'][0]['location']+'大圆机信息.txt'
                    code = DataMatrix()
                    result = code.readfile(fileName)
                    #print(result)

                    if result[0] == True:
                        print(result[1])
                    else: 
                        errorCode = result[1]
                        vector1_1 =Tmodule.Assembly(vector300,euler300)
                        a = {"vector300":vector300,"euler300":euler300}
                        return False,a,errorCode

                    DataMatrixInfo = result[1]
                    DataMatrixLocation = self.idantResult.Code
                    targetHook = project['task']['startAddress'][0]['buffList']
                    result = code.getHookNumber(DataMatrixInfo,DataMatrixLocation,targetHook)

                    if result[0] == True:
                        print(result[0])
                        print(str(result[1]))
                        print(result[2])
                        print(result[3])                       
                        #useHook = result[3]
                    else:                    
                        errorCode = result[1]
                        vector1_1 =Tmodule.Assembly(vector300,euler300)
                        a = {"vector300":vector300,"euler300":euler300}
                        return False,a,errorCode

                    #hookLoc = code.getFirstLocation(result[1],result[2])


                    useHook = result[2]
                    #for i in result[3]:
                    #    useHook.append((i-1)%6)

                    self.bottomHooks = []

                    for i in result[4]+result[3]:
                        hook_vis = np.array([i[0],i[1],i[2]])
                        hook_real = self.get_real_point(vector3, hook_vis, euler3)
                        self.bottomHooks.append(hook_real)

                    for i in range (0,int(len(self.bottomHooks)/2)):
                        hook_long = self.bottomHooks[i*2+1]
                        hook_short = self.bottomHooks[i*2+0]
                        direction = hook_short - hook_long
                        v = math.atan2(-direction[2],(direction[0]**2 + direction[1]**2)**0.5)/math.pi*180
                        w = math.atan2(direction[1],direction[0])/math.pi*180
                        twice_euler = { 'u':0, 'v':v, 'w':w}
                        real_point = self.bottomHooks[i*2+1]
                        twice_point = self.cal.GetTwiceIdentPoint2(hook_short,self.camera_T,twice_euler,np.array([0,-50,580]))
                        bottomHook_twice_point.append(twice_point)
                        bottomHook_twice_euler.append(twice_euler)
                        config.log.logger.info("抓纱精定位"+str(i)+":"+str(twice_point)+str(twice_euler))                    
                    hookList =[]
                    action3 = 4

            if action3 == 4:#识别空纱抓取点
                if self.getStep() == False: 

                    vector4 = bottomHook_twice_point[number_3] #抓纱精定位位置
                    euler4 =  bottomHook_twice_euler[number_3] #抓纱精定位姿态

                    current_vector = self.single_yarn2(vector4,euler4)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    action3 = 5
                
            if action3 == 5:#抓放动作
                if self.getStep() == False: 

                    i = self.idantResult.Grab[0]
                    grab_vis = np.array([i.x,i.y,i.z])
                    grab_real = self.get_real_point(vector4, grab_vis, euler4)
                    self.apply_calib(grab_real[1], euler4)
                    grab_point1 = self.cal.GetThePinchPoint(grab_real,euler4,self.clamp_T1)
                    grab_point2 = self.cal.GetThePinchPoint(grab_real,euler4,self.clamp_T1)

                    vector_put = locations[number_4]
                    vector30 = [-29,-648]
                    if vector_put[1] > vector30[1]:
                        if vector_put[0] < vector30[0]:
                            put_euler = { 'u':0, 'v':90, 'w':-180}
                        else:
                            put_euler = { 'u':0, 'v':90, 'w':0}
                    else:
                        put_euler = { 'u':0, 'v':90, 'w':-90}
                            
                    put_point = self.get_pinch_point(vector_put, put_euler)
                    put_point[2] = put_point[2] + 15
                    
                    vector10 = [-230.6,-636.0,93]
                    euler2 = { 'u':0, 'v':90, 'w':0}
                    

                    config.log.logger.info("放纱坐标"+str(number_3+1)+":"+str(put_point))
                    config.log.logger.info("放纱姿态"+str(number_3+1)+":"+str(put_euler))
                    config.log.logger.info("过渡坐标"+str(number_3+1)+":"+str(grab_point1))
                    config.log.logger.info("取纱坐标"+str(number_3+1)+":"+str(grab_point2))
                    config.log.logger.info("取纱姿态"+str(number_3+1)+":"+str(euler4))

                    current_vector = self.discharge1(grab_point1,euler4,grab_point2,euler4,put_point,put_euler,vector10,euler2,put_point,euler2,limitH1,limitH2,parameter3)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    hookList.append(useHook[number_3])
                    number_3 += 1
                    number_4 += 1
                    action3 = 7
                
            if action3 == 6:#识别下一个放置位
                if self.getStep() == False: 
                    if number_3  < len(self.vector1001) and number_3  <= len(useHook):
                        #vector6 = [0,0,0]
                        #euler6 =  { 'u':0, 'v':90, 'w':0}
                        #current_vector = self.recovery(vector300,euler300,vector6,euler6,limitH1,limitH2)
                        #vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        #euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        action3 = 7
                    else :
                        action3 = 999
                    
            if action3 == 7:#识别下一个抓纱点
                if self.getStep() == False: 
                  print(len(self.vector1001))
                  if number_3-1  < len(vector_put) and number_3  < len(useHook):
                      vector4 = bottomHook_twice_point[number_3] #抓纱精定位位置
                      euler4 =  bottomHook_twice_euler[number_3] #抓纱精定位姿态                      
                      
                      current_vector = self.single_yarn1(vector300,euler300,vector4,euler4,limitH1,limitH2,parameter3)
                      vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                      euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                      action3 = 5
                  else :
                      action3 = 999
                    
            if action3 == 999:#结束动作组
                if self.getStep() == False: 
                    #vector1_1 =Tmodule.Assembly(vector300,euler300)
                    #a = {"vector300":vector300,"euler300":euler300}
                    #print("结束动作组")
                    #return a
                    a = {"vector300":vector300,"euler300":euler300}
                    hookList2 = sorted(hookList)
                    #for i in targetHook:
                    #    for j in hookList:
                    #        if (i-1) % 6 == j:
                    #            hookList2.append(i)
                    return True,a,hookList2,len(hookList2),number_4
            
    #从载盘抓纱到托盘
    def platform_tray(self,vector300,euler300,yarn1,parameter3,materialID):
        action4 = 0
        while config.moveState != True:

            if action4 == 0:#初始化
                if self.getStep() == False: 
                    number_1 = 0
                    grabs = [] 
                    number_3 = 0
                    number_2 = 0
                    locations = []
                    put_euler = []
                    twice_euler=[]
                    location_vis_1 = []
                    action4 = 1
                    limitH1 = 9999999
                    limitH2 = parameter3+300
                    self.sopso,locations = Sdatabase.Sdatabase(materialID)

            if action4 == 1:#识别载台中的满（2个看点）
                if self.getStep() == False: 
                    if number_1 == 0:
                        vector1 = [-45,-570,540]
                        euler1 =  { 'u':0, 'v':90, 'w':-90}
                        current_vector = self.object_full(vector300,euler300,vector1,euler1,limitH1,limitH2,parameter3,782)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    else :
                        vector1 = [-45,-321,540]
                        euler1 =  { 'u':0, 'v':90, 'w':-90}
                        current_vector = self.object_full(vector300,euler300,vector1,euler1,limitH1,limitH2,parameter3,782)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    action4 = 2
                
            if action4 == 2:#计算满位置所在坐标
                if self.getStep() == False: 
                    for i in self.idantResult.Grab:
                        grab_vis = np.array([i.x,i.y,i.z])
                        grab_real = self.get_real_point(vector1, grab_vis, euler1)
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
                    vector2 = [0,380,540]
                    euler2 =  { 'u':-90, 'v':90, 'w':0}
                    current_vector = self.object_empty3(vector300,euler300,vector2,euler2,limitH1,limitH2)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    location_vis_1.append(np.array([-250,-100,900]))
                    location_vis_1.append(np.array([-40,-100,900]))
                    location_vis_1.append(np.array([140,-100,900]))
                    location_vis_1.append(np.array([340,-100,900]))
                    location_vis_1.append(np.array([-250,100,900]))
                    location_vis_1.append(np.array([-40,100,900]))
                    location_vis_1.append(np.array([140,100,900]))
                    location_vis_1.append(np.array([340,100,900]))
                    action4 = 4
                
            if action4 == 4:#计算空位置所在坐标
                if self.getStep() == False: 
                    for i in range(len(location_vis_1)):
                        location_vis = location_vis_1[i]
                        location_real = self.get_real_point(vector2, location_vis, euler2)
                        vector30 = [0,724]
                        if location_real[1] < vector30[1]:
                            if location_real[0] < vector30[0]:
                                put_euler_1 = { 'u':0, 'v':90, 'w':-180}
                            else:
                                put_euler_1 = { 'u':0, 'v':90, 'w':0}
                        else:
                            put_euler_1 = { 'u':0, 'v':90, 'w':90}
                        location_put = self.get_pinch_point(location_real, put_euler_1)
                        locations.append(location_put)
                        put_euler.append(put_euler_1)
                    config.log.logger.info("抓纱坐标"+":"+str(len(grabs))+":"+str(grabs))
                    config.log.logger.info("放纱坐标"+":"+str(len(locations))+":"+str(locations))
                    action4 = 5
            if action4 == 5:#识别纱锭精确位置
                if self.getStep() == False: 
                    if len(grabs) > 0 and len(locations) > 0:
                        vector30 = [-29,-668]
                        if grabs[0][1] > vector30[1]:
                            if grabs[0][0] < vector30[0]:
                                twice_euler = { 'u':0, 'v':90, 'w':-180}
                            else:
                                twice_euler = { 'u':0, 'v':90, 'w':0}
                        else:
                            twice_euler = { 'u':0, 'v':90, 'w':-90}
                        twice_point = self.cal.GetTwiceIdentPoint2(grabs[0],self.camera_T,twice_euler,np.array([0,-50,350]))
                        
                        current_vector = self.single_yarn4(vector300,euler300,twice_point,twice_euler,limitH1,limitH2)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        action4 = 6
                    else :
                        action4 = 8
                        
            if action4 == 6:#抓放纱
                if self.getStep() == False: 
                    i = self.idantResult.Grab[0]

                    get_vis = np.array([i.x,i.y,i.z])
                    get_real = self.get_real_point(twice_point, get_vis, twice_euler)
                    get_point = self.get_pinch_point(get_real, twice_euler)
                    get_point[2] = get_point[2] + 36
                    
                    put_point = locations.pop(0)   # 取出并前移, 保证每次用不同放置位
                    put_point[2] = put_point[2]
                    grabs.pop(0)
                    


                    config.log.logger.info("抓纱坐标"+str(number_3+1)+":"+str(get_point))
                    config.log.logger.info("抓纱姿态"+str(number_3+1)+":"+str(twice_euler))
                    config.log.logger.info("抓纱偏移"+str(number_3+1)+":"+str(get_vis))
                    config.log.logger.info("放纱坐标"+str(number_3+1)+":"+str(put_point))
                    config.log.logger.info("放纱姿态"+str(number_3+1)+":"+str(put_euler[0]))
                
                    current_vector = self.grab3(vector300,euler300,get_point,twice_euler,put_point,put_euler[0],limitH1,limitH2)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                
                    action4 = 5
                    put_euler.remove(put_euler[0])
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

            if action4 == 8:#
                if self.getStep() == False: 
                    vector5 = [0,-795,400]
                    euler5 =  { 'u':0, 'v':90, 'w':-90}
                    current_vector = self.single_yarn4_1(vector300,euler300,vector5,euler5,limitH1,limitH2)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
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
    
    def recognition3_121(self,vector,euler,vector1,euler1,limitH1,limitH2):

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
    
    
    
    def recognition3_1(self,vector,euler,vector1,euler1,limitH1,limitH2):

        hight =0
        hight = Tmodule.Hcontrast(vector[2],vector1[2],limitH1,limitH2)
        vector_1 =Tmodule.Assembly(vector,euler)
        vector1_1 =Tmodule.Assembly(vector1,euler1)

        poss = []
        #poss.append(vector_1)
        poss1 = Tmodule.route_planning4(vector_1,vector1_1,vector[2])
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
        #vector2 = [-45,-650,540]
        #euler2 = { 'u':0, 'v':90, 'w':-90}
        hight = Tmodule.Hcontrast(vector2[2],vector1[2],limitH1,limitH2)
        vector2_1 =Tmodule.Assembly(vector2,euler2)

        poss1 = Tmodule.route_planning3(vector2_1,vector1_1,hight)
        poss += poss1[1]
        poss.append(vector1_1)
    
        a = {"poss":poss,"vector1_1":vector1_1}
        return a

    def recognition1_ts(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):

        poss = []
        # vector_1 =Tmodule.Assembly(vector,euler)
        # poss.append(vector_1)
    
        hight =0
        vector1_1 =Tmodule.Assembly(vector1,euler1)
        #vector2 = [-714,-615,211 + parameter3 + 100]
        #euler2 = { 'u':45, 'v':88, 'w':-90}
        vector2 = [-345,-675,540]
        euler2 = { 'u':0, 'v':90, 'w':-90}
        hight = Tmodule.Hcontrast(vector2[2],vector1[2],limitH1,limitH2)
        vector2_1 =Tmodule.Assembly(vector2,euler2)

        poss1 = Tmodule.route_planning3(vector2_1,vector1_1,hight)
        poss += poss1[1]
        poss.append(vector1_1)
    
        a = {"poss":poss,"vector1_1":vector1_1}
        return a
        
    def recognition1_ts1(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):

        poss = []
        # vector_1 =Tmodule.Assembly(vector,euler)
        # poss.append(vector_1)
    
        hight =0
        vector1_1 =Tmodule.Assembly(vector1,euler1)
        vector2 = [-714,-615,211 + parameter3 + 100]
        euler2 = { 'u':45, 'v':88, 'w':-90}
        #vector2 = [-45,-650,540]
        #euler2 = { 'u':0, 'v':90, 'w':-90}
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
        vector2[0] = -160
        vector2[1] = -800
        vector2[2] = 211 + parameter3 + 150
        euler2 = euler
        hight = Tmodule.Hcontrast(vector[2],vector2[2],limitH1,limitH2)
        vector_1 =Tmodule.Assembly(vector,euler)
        vector2_1 =Tmodule.Assembly(vector2,euler2)

        poss = []
        poss1 = Tmodule.route_planning3(vector_1,vector2_1,hight)
        poss = poss1[1]
        # poss.append(vector2_1)
   
        vector3 = [-792,-523,vector2[2]]
        euler3 = { 'u':45, 'v':88, 'w':-94}
        
        #vector3 = [-443,-700,vector2[2]]
        #euler3 = { 'u':180, 'v':90, 'w':90}
        
        hight = Tmodule.Hcontrast(vector2[2],vector3[2],limitH1,limitH2)
        vector3_1 =Tmodule.Assembly(vector3,euler3)
        #vector5_1 =Tmodule.Assembly(vector3,euler5)

        poss.append(vector3_1)
        #poss.append(vector5_1)
        
        vector4 = [-443,-148,944]
        euler4 = { 'u':0, 'v':0, 'w':0}
        vector4_1 =Tmodule.Assembly(vector4,euler4)
        poss.append(vector4_1)

        vector1_1 =Tmodule.Assembly(vector1,euler1)
        poss.append(vector1_1)
    
        a = {"poss":poss,"vector1_1":vector1_1}
        return a


    #上纱型动作
    def recognition2_ts(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):

        hight =0
        vector2 = copy.deepcopy(vector)
        vector2[0] = -160
        vector2[1] = -800
        vector2[2] = 211 + parameter3 + 150
        euler2 = euler
        hight = Tmodule.Hcontrast(vector[2],vector2[2],limitH1,limitH2)
        vector_1 =Tmodule.Assembly(vector,euler)
        vector2_1 =Tmodule.Assembly(vector2,euler2)

        poss = []
        poss1 = Tmodule.route_planning3(vector_1,vector2_1,hight)
        poss = poss1[1]
        # poss.append(vector2_1)
   
        vector3 = [-443,-700,570]
        euler3 = { 'u':180, 'v':90, 'w':90}
        hight = Tmodule.Hcontrast(vector2[2],vector3[2],limitH1,limitH2)
        vector3_1 =Tmodule.Assembly(vector3,euler3)

        poss1 = Tmodule.route_planning3(vector2_1,vector3_1,hight)
        poss += poss1[1]
        poss.append(vector3_1)
        
        vector4 = [-373.397,-124.056,944]
        euler4 = { 'u':5, 'v':8, 'w':-50}
        vector4_1 =Tmodule.Assembly(vector4,euler4)
        poss.append(vector4_1)

        vector5 = [-327.397,180.056,1000]
        euler5 = { 'u':0, 'v':0, 'w':0}
        vector5_1 =Tmodule.Assembly(vector5,euler5)
        poss.append(vector4_1)

        vector6 = [-317.397,180.056,1150]
        euler6 = { 'u':0, 'v':0, 'w':0}
        vector6_1 =Tmodule.Assembly(vector6,euler6)
        poss.append(vector6_1)

        vector1_1 =Tmodule.Assembly(vector1,euler1)
        poss.append(vector1_1)
    
        a = {"poss":poss,"vector1_1":vector1_1}
        return a
        
    def recognition2_ts1(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):

        hight =0
        vector2 = copy.deepcopy(vector)
        vector2[0] = -160
        vector2[1] = -800
        vector2[2] = 211 + parameter3 + 150
        euler2 = euler
        hight = Tmodule.Hcontrast(vector[2],vector2[2],limitH1,limitH2)
        vector_1 =Tmodule.Assembly(vector,euler)
        vector2_1 =Tmodule.Assembly(vector2,euler2)

        poss = []
        poss1 = Tmodule.route_planning3(vector_1,vector2_1,hight)
        poss = poss1[1]
        # poss.append(vector2_1)
   
        vector3 = [-443,-700,570]
        euler3 = { 'u':180, 'v':90, 'w':90}
        hight = Tmodule.Hcontrast(vector2[2],vector3[2],limitH1,limitH2)
        vector3_1 =Tmodule.Assembly(vector3,euler3)

        poss1 = Tmodule.route_planning3(vector2_1,vector3_1,hight)
        poss += poss1[1]
        poss.append(vector3_1)
        
        vector4 = [-403.397,-124.056,944]
        euler4 = { 'u':5, 'v':8, 'w':-50}
        
        vector4_1 =Tmodule.Assembly(vector4,euler4)
        poss.append(vector4_1)

        vector1_1 =Tmodule.Assembly(vector1,euler1)
        poss.append(vector1_1)
    
        a = {"poss":poss,"vector1_1":vector1_1}
        return a
        
        
    def recognition2_ts2(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):

        hight =0
        vector2 = copy.deepcopy(vector)
        vector2[0] = -160
        vector2[1] = -800
        vector2[2] = 211 + parameter3 + 150
        euler2 = euler
        hight = Tmodule.Hcontrast(vector[2],vector2[2],limitH1,limitH2)
        vector_1 =Tmodule.Assembly(vector,euler)
        vector2_1 =Tmodule.Assembly(vector2,euler2)

        poss = []
        poss1 = Tmodule.route_planning3(vector_1,vector2_1,hight)
        poss = poss1[1]
        # poss.append(vector2_1)
   
        #vector3 = [-443,-700,570]
        #euler3 = { 'u':180, 'v':90, 'w':90}
        vector3 = [-792,-523,vector2[2]]
        euler3 = { 'u':45, 'v':88, 'w':-94}
        hight = Tmodule.Hcontrast(vector2[2],vector3[2],limitH1,limitH2)
        vector3_1 =Tmodule.Assembly(vector3,euler3)

        poss1 = Tmodule.route_planning3(vector2_1,vector3_1,hight)
        poss += poss1[1]
        poss.append(vector3_1)
        
        vector4 = [-403.397,-124.056,944]
        euler4 = { 'u':5, 'v':8, 'w':-50}
        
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
        links1 = self.setLinks.links_action4(poss,1000) 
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

    #一次走多个关节点（连续轨迹，中途不逐点等停）
    def straight_to_point_path(self,joints,speedRatio=None,radius=None):
        self.links = self.setLinks.links_joint_path(joints,speedRatio,radius)
        return 
        
    #回零点
    def Power_on_return_to_zero1(self,vector,vector1,euler1):

        current_vector = self.Straight_to_the_point1(vector)
        vector_1 =Tmodule.Assembly(vector1,euler1)
        vector100_1 = vector_1
    
        return vector100_1

    #识别同一侧纱锭放置位置（门字/空）
    def object_empty(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):
    
        current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,limitH2)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        links1 = []
        links1 = []
        links1 += self.setLinks.links_action9()
        links1 += self.setLinks.links_action8(poss)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1)        
        links1 += self.setLinks.links_visulIdent(Mode = 0x86,visualType = 0,ID = "VISUAL",InnerD = 135,OutsideD = self.sopso["parameter1"] + 80,SpindlesId = 0,SpindlesHeight = 300,CameraHeight = 780)#放置位
    
        self.links = links1
        return vector100_1
    
    def object_empty_2323(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):
    
        current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,limitH2)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        links1 = []
        links1 = []
        links1 += self.setLinks.links_action9()
        links1 += self.setLinks.links_action8(poss)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1)  
    
        self.links = links1
        return vector100_1
    
    #识别不同侧纱锭放置位置（满）
    def object_empty3(self,vector,euler,vector1,euler1,limitH1,limitH2):
    
        poss = []
        vector = [-45,-570,540]
        euler =  { 'u':0, 'v':90, 'w':-90}
        vector_1 = Tmodule.Assembly(vector,euler)
        poss.append(vector_1)
        
        current_vector = self.recognition3(vector,euler,vector1,euler1,limitH1,limitH2)
        poss += current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        links1 = self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1)
        
        links1 += self.setLinks.links_visulIdent(Mode = 0x86,visualType = 0,ID = "VISUAL",InnerD = 135,OutsideD = self.sopso["parameter1"],SpindlesId = 0,SpindlesHeight = 300,CameraHeight = 960)#放置位
    
        self.links = links1
        return vector100_1
    

    #识别不同侧纱锭放置位置（满）
    def object_empty2(self,vector,euler,vector1,euler1,limitH1,limitH2):
    
        poss = []
        vector = [-45,-570,540]
        euler =  { 'u':0, 'v':90, 'w':-90}
        links1 = []
        vector1_1 =Tmodule.Assembly(vector1,euler1)
        current_vector = self.recognition3_121(vector,euler,vector1,euler1,limitH1,limitH2)
        poss.append(current_vector["poss"][0])
        links1 += self.setLinks.links_action4(poss,1000)
        poss = []
        poss.append(current_vector["poss"][4])
        poss.append(current_vector["poss"][5])
        poss.append(vector1_1)
        vector100_1 = vector1_1
        vector3 = [54.788,-37.400,86.149,-192.845,26.824,-167]
        config.currentaxle = copy.deepcopy(vector3)
    
        links1 += self.setLinks.links_action8(poss)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1) 
        links1 += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 0,ID = "VISUAL",InnerD = 135,OutsideD = self.sopso["parameter1"],SpindlesId = 0,SpindlesHeight = 300,CameraHeight = 960)#识别全局纱锭
    
        self.links = links1
        return vector100_1
        
    #识别物体满（门字）
    def object_full(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3,ssaa):
    
        current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,limitH2)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        links1 = []
        links1 += self.setLinks.links_action9()
        links1 += self.setLinks.links_action8(poss)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1)        
        links1 += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 0,ID = "VISUAL",InnerD = 135,OutsideD = self.sopso["parameter1"],SpindlesId = 0,SpindlesHeight = 300,CameraHeight = ssaa)#识别全局纱锭
    
        self.links = links1
        return vector100_1
    
    #识别二维码
    def QR_code(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):
        links1 = []
        current_vector = self.recognition2(vector,euler,vector1,euler1,limitH1,limitH2,parameter3)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        vector1_1 =Tmodule.Assembly(vector1,euler1)
                
        links1 = self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1)
        links1 += self.setLinks.links_visulIdent(Mode = 0x87,ID = "VISUAL",BarcodeLeft =25,BarcodeRight = 26)#识别二维码
    
        self.links = links1
        return vector100_1

    #识别二维码
    def QR_code_ts(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):
        links1 = []
        current_vector = self.recognition2_ts1(vector,euler,vector1,euler1,limitH1,limitH2,parameter3)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        vector1_1 =Tmodule.Assembly(vector1,euler1)
                
        links1 = self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1)
        links1 += self.setLinks.links_visulIdent(Mode = 0x87,ID = "VISUAL",BarcodeLeft =25,BarcodeRight = 26)#识别二维码
    
        self.links = links1
        return vector100_1
      
    #识别物体满（下沙动作）
    def object_empty100(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):
    
        links1 = []
        #vector3_1 = {'x':-114.729,'y':-89.573,'z':-69.553,'u':-192.223,'v':108.702,'w':-184.475}
        vector3_1 = {'x':-142.680,'y':-8.592,'z':109.631,'u':-174.804,'v':33.634,'w':-184.475}
        poss = []
        poss.append(vector3_1)
        links1 += self.setLinks.links_action6(poss) 
        
        #vector3_1 = {'x':-95.395,'y':0.165,'z':112.784,'u':-193.795,'v':23.223,'w':-167.285}
        #poss = []
        #poss.append(vector3_1)
        #links1 += self.setLinks.links_action6(poss) 
        
        poss = []
        current_vector =  self.recognition1(vector,euler,vector1,euler1,limitH1,limitH2,parameter3)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
        poss.append(vector100_1)
                
        links1 += self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7()
        self.links = links1

        return vector100_1
        
    #识别物体满（下沙动作）
    def object_empty100_ts(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):
    
        links1 = []
        vector3_1 = {'x':-134.729,'y':-89.573,'z':-69.554,'u':-192.223,'v':108.702,'w':-184.000}
        #vector3_1 = {'x':-142.680,'y':-8.592,'z':109.631,'u':-174.804,'v':33.634,'w':-184.475}
        poss = []
        poss.append(vector3_1)
        links1 += self.setLinks.links_action6(poss) 
        
        vector3_1 = {'x':-124.235,'y':-15.283,'z':95.324,'u':-242.650,'v':39.300,'w':-123.759}
        poss = []
        poss.append(vector3_1)
        links1 += self.setLinks.links_action6(poss) 
        
        poss = []
        current_vector =  self.recognition1_ts(vector,euler,vector1,euler1,limitH1,limitH2,parameter3)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
        poss.append(vector100_1)
                
        links1 += self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7()
        self.links = links1
        
        return vector100_1
        
    #识别物体满（下沙动作）
    def object_empty1(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3,ssaa):
    
        links1 = []
        #vector3_1 = {'x':-114.729,'y':-89.573,'z':-69.553,'u':-192.223,'v':108.702,'w':-184.475}
        vector3_1 = {'x':-142.680,'y':-8.592,'z':109.631,'u':-174.804,'v':33.634,'w':-184.475}
        poss = []
        poss.append(vector3_1)
        links1 += self.setLinks.links_action6(poss) 
        
        #vector3_1 = {'x':-95.395,'y':0.165,'z':112.784,'u':-193.795,'v':23.223,'w':-167.285}
        #poss = []
        #poss.append(vector3_1)
        #links1 += self.setLinks.links_action6(poss) 
        
        poss = []
        current_vector =  self.recognition1(vector,euler,vector1,euler1,limitH1,limitH2,parameter3)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
        poss.append(vector100_1)
                
        links1 += self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7()
        links1 += self.setLinks.links_action5(1)
        #links1 += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 0,ID = "VISUAL",InnerD = 125,OutsideD = 250,SpindlesId = 0,SpindlesHeight = 300)#识别全局纱锭
        links1 += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 0,ID = "VISUAL",InnerD = 135,OutsideD = self.sopso["parameter1"],SpindlesId = 0,SpindlesHeight = 300,CameraHeight = ssaa)
        self.links = links1

        return vector100_1

    def object_empty1_ts(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3,ssaa):
    
        links1 = []
        vector3_1 = {'x':-134.729,'y':-89.573,'z':-69.554,'u':-192.223,'v':108.702,'w':-184.000}
        #vector3_1 = {'x':-142.680,'y':-8.592,'z':109.631,'u':-174.804,'v':33.634,'w':-184.475}
        poss = []
        poss.append(vector3_1)
        links1 += self.setLinks.links_action6(poss) 
        
        vector3_1 = {'x':-124.235,'y':-15.283,'z':95.324,'u':-242.650,'v':39.300,'w':-123.759}
        poss = []
        poss.append(vector3_1)
        links1 += self.setLinks.links_action6(poss) 
        
        poss = []
        current_vector =  self.recognition1_ts(vector,euler,vector1,euler1,limitH1,limitH2,parameter3)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
        poss.append(vector100_1)
                
        links1 += self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7()
        links1 += self.setLinks.links_action5(1)
        links1 += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 0,ID = "VISUAL",InnerD = 135,OutsideD = self.sopso["parameter1"],SpindlesId = 0,SpindlesHeight = 300,CameraHeight = ssaa)
        self.links = links1

        return vector100_1
        
    #精确识别挂钩（初始运动）
    def hooks_code3(self,vector,euler,vector1,euler1):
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
        links1 = self.setLinks.links_action4(poss,1000)
        poss = []
        poss.append(vector3_1)
        links1 += self.setLinks.links_action6(poss)
        poss = []
        poss.append(vector1_1)
        vector100_1 = vector1_1
                
        links1 += self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1) 
        links1 += self.setLinks.links_visulIdent(Mode = 0x83,visualType = 0,ID = "VISUAL")#识别下挂钩
        #links1 += self.setLinks.links_action5(1) 
    
        self.links = links1
        return vector100_1
        
    #精确识别上挂钩
    def hooks_code2(self,vector,euler,vector1,euler1):
        links1 = []
        poss = []
        poss = []
        vector2 = [vector[0],vector[1],600]
        vector3 = [vector1[0],vector1[1],600]

        vector_1 = Tmodule.Assembly(vector2,euler)#下降
        vector_2 = Tmodule.Assembly(vector3,euler1)#平移
        vector_3 = Tmodule.Assembly(vector1,euler1)#上升

        poss.append(vector_1)
        poss.append(vector_2)
        poss.append(vector_3)
        vector100_1 = vector_3
                
        links1 = self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1) 
        links1 += self.setLinks.links_visulIdent(Mode = 0x83,visualType = 0,ID = "VISUAL")#识别上挂钩
        #links1 += self.setLinks.links_action5(1) 
    
        self.links = links1
        return vector100_1



    #精确识别挂钩（初始运动）
    def hooks_code1(self,vector,euler,vector1,euler1):
        links1 = []
        poss = []
        
        vector2 = [vector[0],vector[1],841]
        euler2 = euler
        
        vector3_1 = {'x':-166.060,'y':-90.450,'z':-72.945,'u':-185.568,'v':106.529,'w':-181.990}
        
        vector_1 = Tmodule.Assembly(vector,euler)
        vector1_1 = Tmodule.Assembly(vector1,euler1)
        vector2_1 = Tmodule.Assembly(vector2,euler2)
        
        poss.append(vector_1)
        poss.append(vector2_1)
        links1 = self.setLinks.links_action4(poss,1000)
        poss = []
        poss.append(vector3_1)
        links1 += self.setLinks.links_action6(poss)
        poss = []
        poss.append(vector1_1)
        vector100_1 = vector1_1
                
        links1 += self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1) 
        links1 += self.setLinks.links_visulIdent(Mode = 0x83,visualType = 1,ID = "VISUAL")#识别下挂钩
        config.log.logger.info("识别下挂钩")
        #links1 += self.setLinks.links_action5(1) 
    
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
                
        links1 = self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1) 
        links1 += self.setLinks.links_visulIdent(Mode = 0x83,visualType = 1,ID = "VISUAL")#识别下挂钩
        #links1 += self.setLinks.links_action5(1) 
    
        self.links = links1
        return vector100_1
        
    #识别单个纱锭 （门字）
    def single_yarn(self,vector,euler,vector1,euler1,limitH1,limitH2):
    
        links1 = []
        vector[2] = vector[2]-20
        current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,limitH2)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        links1 = self.setLinks.links_action9() 
        links1 += self.setLinks.links_action8(poss)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1) 
        links1 += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 1,ID = "VISUAL",InnerD = self.sopso["parameter2"],OutsideD = self.sopso["parameter1"],SpindlesId = 0,SpindlesHeight = 300,CameraHeight = 680)#识别单个纱锭
        #links1 += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 1,ID = "VISUAL",InnerD = 80,OutsideD = 150,SpindlesId = 0,SpindlesHeight = 125,CameraHeight = 530)#识别单个纱锭
        self.links = links1

        return vector100_1


    def single_yarn_12(self,vector,euler,vector1,euler1,limitH1,limitH2):
    
        links1 = []
        vector = np.array([58,609,331])
        euler = { 'u':0, 'v':90, 'w':90}
        current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,limitH2)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
        
        vector3 = [82.302,-12.588,127.261,-190.028,50.284,-173.554]
        config.currentaxle = copy.deepcopy(vector3)
        
        links1 = self.setLinks.links_action9() 
        links1 += self.setLinks.links_action8(poss)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1) 
        links1 += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 1,ID = "VISUAL",InnerD = self.sopso["parameter2"],OutsideD = self.sopso["parameter1"],SpindlesId = 0,SpindlesHeight = 300,CameraHeight = 680)#识别单个纱锭
        self.links = links1

        return vector100_1
        
    #识别不同侧单个纱锭 
    def single_yarn3(self,vector,euler,vector1,euler1,limitH1,limitH2):
    
        links1 = []
        poss = []
        euler2 = { 'u':0, 'v':90, 'w':90}
        vector1_1 =Tmodule.Assembly(vector1,euler1)
        vector112 = copy.deepcopy(vector1)
        if vector112[1] < 400:
            vector112[1] = 400
        current_vector = self.recognition3_121(vector,euler,vector112,euler2,limitH1,limitH2)
        poss.append(current_vector["poss"][0])
        #links1 = self.setLinks.links_action9() 
        links1 = self.setLinks.links_action4(poss,1000)
        config.log.logger.info("识别纱锭详细位置不同侧移动轨迹1"+":"+str(poss))
        poss = []
        poss.append(current_vector["poss"][4])
        #poss.append(current_vector["poss"][5])
        poss.append(vector1_1)
        config.log.logger.info("识别纱锭详细位置不同侧移动轨迹2"+":"+str(poss))
        vector100_1 = vector1_1
        vector3 = [54.788,-37.400,86.149,-192.845,26.824,-167]
        config.currentaxle = copy.deepcopy(vector3)
    
        links1 += self.setLinks.links_action8(poss)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1) 
        links1 += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 1,ID = "VISUAL",InnerD = self.sopso["parameter2"],OutsideD = self.sopso["parameter1"],SpindlesId = 0,SpindlesHeight = 300,CameraHeight = 680)#识别单个纱锭
        self.links = links1

        return vector100_1
        
        
    #识别不同侧单个纱锭 
    def single_yarn4(self,vector,euler,vector1,euler1,limitH1,limitH2):
    
        links1 = []
        poss = []
        current_vector = self.recognition3(vector,euler,vector1,euler1,limitH1,limitH2)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        vector3 = [87,-37.400,86.149,-192.845,26.824,-167]
        config.currentaxle = copy.deepcopy(vector3)
    
        links1 += self.setLinks.links_action8(poss)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1) 
        links1 += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 1,ID = "VISUAL",InnerD = 135,OutsideD = self.sopso["parameter1"],SpindlesId = 0,SpindlesHeight = 300,CameraHeight = 530)#识别单个纱锭
        self.links = links1

        return vector100_1
  
    #识别不同侧单个纱锭 
    def single_yarn4_1(self,vector,euler,vector1,euler1,limitH1,limitH2):
    
        links1 = []
        poss = []
        current_vector = self.recognition3(vector,euler,vector1,euler1,limitH1,limitH2)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        vector3 = [87,-37.400,86.149,-192.845,26.824,-167]
        config.currentaxle = copy.deepcopy(vector3)
    
        links1 += self.setLinks.links_action8(poss)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1) 
        self.links = links1

        return vector100_1
              
    #识别纱勾上的单个纱锭 （直接到点）
    def single_yarn2(self,vector,euler):
        
        vector_1 =Tmodule.Assembly(vector,euler)
        poss = []
        poss.append(vector_1)
        
        links1 = []
        links1 = self.setLinks.links_action4(poss,1000) 
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1) 
        links1 += self.setLinks.links_visulIdent(Mode = 0x85,visualType = 1,ID = "VISUAL",InnerD = 135,OutsideD = self.sopso["parameter1"],SpindlesId = 0,SpindlesHeight = 125,CameraHeight = 580)#识别单个纱锭
    
        self.links = links1

        return vector_1
    
    #识别纱勾上的单个纱锭 （上纱）
    def single_yarn1(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):

        vector2 = [-408,-163,841]
        euler2 =  { 'u':0, 'v':0, 'w':-35}

        vector1_1 =Tmodule.Assembly(vector1,euler1)
        links1 = []
        current_vector = self.recognition2(vector,euler,vector2,euler2,limitH1,limitH2,parameter3)
        poss = current_vector["poss"]
        poss.append(vector1_1)
        vector100_1 = vector1_1
    
        links1 = self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1) 
        links1 += self.setLinks.links_visulIdent(Mode = 0x85,visualType = 1,ID = "VISUAL",InnerD = 135,OutsideD = self.sopso["parameter1"],SpindlesId = 0,SpindlesHeight = 300,CameraHeight = 580)#识别单个纱锭
    
        self.links = links1

        return vector100_1

    #识别回收纱放置位置（细看 门字）
    def recovery(self,vector,euler,vector1,euler1,limitH1,limitH2):

        links1 = []
        current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,limitH2)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        links1 = self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1)        
        links1 += self.setLinks.links_visulIdent(Mode = 0x86,visualType = 0,ID = "VISUAL",InnerD = 135,OutsideD = self.sopso["parameter1"],SpindlesId = 0,SpindlesHeight = 300,CameraHeight = 530)#
        self.links = links1

        return vector100_1

    """
    上纱动作小组
    vector,euler  起始点
    vector1,euler1  夹取点
    vector2,euler2  放置点前方
    vector3,euler3  放置点
    vector4,euler4  回点
    limit1 限高
    limit2 限低
    parameter3 纱锭高度
    """
    def grab1 (self,vector,euler,vector1,euler1,vector2,euler2,vector3,euler3,vector4,euler4,limitH1,limitH2,parameter3):
        action = 0
        while config.moveState != True:
            if action == 0:
                if self.getStep() == False: 
                    poss = []
                    vector1[2] = vector1[2]
                    current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,0)
                    poss = current_vector["poss"]
                    vector100_1 = current_vector["vector1_1"]

                    links1 = []
                    links1 = self.setLinks.links_action4(poss,1000) 
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action2() 
                    links1 += self.setLinks.links_action5(1) 
    
                    self.links = links1
                    action = 1
                
            if action == 1:
                if self.getStep() == False: 
                    vector5 = copy.deepcopy(vector2)
                    euler5 = euler2
                    links1 = []
                    poss = []
                    current_vector =  self.recognition2(vector1,euler1,vector2,euler2,limitH1,limitH2,parameter3)
                    poss.append(current_vector["poss"][0])
                    poss.append(current_vector["poss"][1])
                    vector100_1 = current_vector["vector1_1"]
                    links1 = self.setLinks.links_action4(poss,1000)
                    
                    poss = []
                    poss.append(current_vector["poss"][2])
                    poss.append(current_vector["poss"][3])
                    poss.append(current_vector["poss"][4])
                    links1 += self.setLinks.links_action9() 
                    links1 += self.setLinks.links_action8(poss)
                    links1 += self.setLinks.links_action7() 
                    #links1 += self.setLinks.links_action5(1) 
                    links1 += self.setLinks.links_action9() 
                    
                    poss = []
                    vector3_1 =Tmodule.Assembly(vector3,euler3)
                    poss.append(vector3_1)
                
                    links1 += self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7()
                    links1 += self.setLinks.links_action3()
                    links1 += self.setLinks.links_action5(1)
                
                    self.links = links1
                    action = 2
                
            if action == 2:
                if self.getStep() == False: 
                    vector15 = copy.deepcopy(config.currentaxle)
                    vector15_1 = {'x':vector15[0],'y':vector15[1],'z':vector15[2],'u':vector15[3],'v':vector15[4],'w':vector15[5]}
                    config.log.logger.info("过渡点关节坐标"+":"+str(vector15_1))
                    
                    vector6 = copy.deepcopy(vector3)
                    vector6[2] = vector6[2]-20-10
                    euler6 = euler3
                    
                    vector9 = (vector6+vector2)/2
                    vector9[2] = vector9[2] -10 -10
                    vector8 = (vector6+vector9)/2
                    vector8[2] = vector8[2] -40 -10

                    config.log.logger.info("过渡坐标"+":"+str(vector8))
                    vector6_1 = Tmodule.Assembly(vector6,euler6)
                    vector8_1 = Tmodule.Assembly(vector8,euler6)
                    vector9_1 = Tmodule.Assembly(vector9,euler6)
                    
                    vector2_1 = Tmodule.Assembly(vector2,euler2)
                    
                    links1 = []
                    poss = []
                    poss.append(vector6_1)
                    links1 += self.setLinks.links_action4(poss,1000)
                    
                    
                    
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
                    #links1 += self.setLinks.links_action2() 
                    
                    vector20 = [-606,-428,395]
                    euler20 = { 'u':-148, 'v':87, 'w':69}
                    poss = []
                    current_vector =  self.recognition1(vector20,euler20,vector4,euler4,limitH1,limitH2,parameter3)
                    poss.append(vector2_1)
                    poss += current_vector["poss"]
                    vector100_1 = current_vector["vector1_1"]
                
                    links1 += self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action3() 
                    
                    self.links = links1
                    action = 3
                
            if action == 3:
                if self.getStep() == False: 
                    return  vector100_1

    def grab1_ts (self,vector,euler,vector1,euler1,vector2,euler2,vector3,euler3,vector4,euler4,limitH1,limitH2,parameter3):
        action = 0
        while config.moveState != True:
            if action == 0:
                if self.getStep() == False: 
                    poss = []
                    vector1[2] = vector1[2]
                    current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,limitH2)
                    poss = current_vector["poss"]
                    vector100_1 = current_vector["vector1_1"]

                    links1 = []
                    links1 = self.setLinks.links_action4(poss,1000) 
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action2() 
                    links1 += self.setLinks.links_action5(1) 
    
                    self.links = links1
                    action = 1
                
            if action == 1:
                if self.getStep() == False: 
                    vector5 = copy.deepcopy(vector2)
                    euler5 = euler2
                    links1 = []
                    poss = []
                    current_vector =  self.recognition2_ts(vector1,euler1,vector2,euler2,limitH1,limitH2,parameter3)
                    poss.append(current_vector["poss"][0])
                    vector100_1 = current_vector["vector1_1"]
                    links1 = self.setLinks.links_action4(poss,1000)
                    poss = []
                    poss = current_vector["poss"]
                    links1 += self.setLinks.links_action9() 
                    links1 += self.setLinks.links_action8(poss)
                    links1 += self.setLinks.links_action7() 
                    #links1 += self.setLinks.links_action5(1) 
                    links1 += self.setLinks.links_action9() 
                    
                    poss = []
                    vector3_1 =Tmodule.Assembly(vector3,euler3)
                    poss.append(vector3_1)
                
                    links1 += self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7()
                    links1 += self.setLinks.links_action3()
                    links1 += self.setLinks.links_action5(1)
                
                    self.links = links1
                    action = 2
                
            if action == 2:
                if self.getStep() == False: 
                    vector15 = copy.deepcopy(config.currentaxle)
                    vector15_1 = {'x':vector15[0],'y':vector15[1],'z':vector15[2],'u':vector15[3],'v':vector15[4],'w':vector15[5]}
                    config.log.logger.info("过渡点关节坐标"+":"+str(vector15_1))
                    
                    vector6 = copy.deepcopy(vector3)
                    vector6[2] = vector6[2]-20-10
                    euler6 = euler3
                    
                    vector9 = (vector6+vector2)/2
                    vector9[2] = vector9[2] -10 -10
                    vector8 = (vector6+vector9)/2
                    vector8[2] = vector8[2] -40 -10

                    config.log.logger.info("过渡坐标"+":"+str(vector8))
                    vector6_1 = Tmodule.Assembly(vector6,euler6)
                    vector8_1 = Tmodule.Assembly(vector8,euler6)
                    vector9_1 = Tmodule.Assembly(vector9,euler6)
                    
                    vector2_1 = Tmodule.Assembly(vector2,euler2)
                    
                    links1 = []
                    poss = []
                    poss.append(vector6_1)
                    links1 += self.setLinks.links_action4(poss,1000)
                    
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
                    #links1 += self.setLinks.links_action2() 
                    
                    vector20 = [-606,-428,395]
                    euler20 = { 'u':-148, 'v':87, 'w':69}
                    poss = []
                    current_vector =  self.recognition1_ts(vector20,euler20,vector4,euler4,limitH1,limitH2,parameter3)
                    poss.append(vector2_1)
                    poss += current_vector["poss"]
                    vector100_1 = current_vector["vector1_1"]
                
                    links1 += self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action3() 
                    self.links = links1
                    action = 3
                
            if action == 3:
                if self.getStep() == False: 
                    return  vector100_1
                    
    def grab1_ts1 (self,vector,euler,vector1,euler1,vector2,euler2,vector3,euler3,vector4,euler4,limitH1,limitH2,parameter3):
        action = 0
        while config.moveState != True:
            if action == 0:
                if self.getStep() == False: 
                    poss = []
                    vector1[2] = vector1[2]
                    current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,limitH2)
                    poss = current_vector["poss"]
                    vector100_1 = current_vector["vector1_1"]

                    links1 = []
                    links1 = self.setLinks.links_action4(poss,1000) 
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action2() 
                    links1 += self.setLinks.links_action5(1) 
    
                    self.links = links1
                    action = 1
                
            if action == 1:
                if self.getStep() == False: 
                    vector5 = copy.deepcopy(vector2)
                    euler5 = euler2
                    links1 = []
                    poss = []
                    current_vector =  self.recognition2_ts1(vector1,euler1,vector2,euler2,limitH1,limitH2,parameter3)
                    poss.append(current_vector["poss"][0])
                    vector100_1 = current_vector["vector1_1"]
                    links1 = self.setLinks.links_action4(poss,1000)
                    poss = []
                    poss = current_vector["poss"]
                    links1 += self.setLinks.links_action9() 
                    links1 += self.setLinks.links_action8(poss)
                    links1 += self.setLinks.links_action7() 
                    #links1 += self.setLinks.links_action5(1) 
                    links1 += self.setLinks.links_action9() 
                    
                    poss = []
                    vector3_1 =Tmodule.Assembly(vector3,euler3)
                    poss.append(vector3_1)
                
                    links1 += self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7()
                    links1 += self.setLinks.links_action3()
                    links1 += self.setLinks.links_action5(1)
                
                    self.links = links1
                    action = 2
                
            if action == 2:
                if self.getStep() == False: 
                    vector15 = copy.deepcopy(config.currentaxle)
                    vector15_1 = {'x':vector15[0],'y':vector15[1],'z':vector15[2],'u':vector15[3],'v':vector15[4],'w':vector15[5]}
                    config.log.logger.info("过渡点关节坐标"+":"+str(vector15_1))
                    
                    vector6 = copy.deepcopy(vector3)
                    vector6[2] = vector6[2]-35 -20
                    euler6 = euler3
                    
                    vector9 = (vector6+vector2)/2
                    vector9[2] = vector9[2] -20 -20
                    vector8 = (vector6+vector9)/2
                    vector8[2] = vector8[2] -40 -20

                    config.log.logger.info("过渡坐标"+":"+str(vector8))
                    vector6_1 = Tmodule.Assembly(vector6,euler6)
                    vector8_1 = Tmodule.Assembly(vector8,euler6)
                    vector9_1 = Tmodule.Assembly(vector9,euler6)
                    
                    vector2_1 = Tmodule.Assembly(vector2,euler2)
                    
                    links1 = []
                    poss = []
                    poss.append(vector6_1)
                    links1 += self.setLinks.links_action4(poss,1000)
                    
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
                    #links1 += self.setLinks.links_action2() 
                    
                    vector20 = [-606,-428,395]
                    euler20 = { 'u':-148, 'v':87, 'w':69}
                    poss = []
                    current_vector =  self.recognition1_ts(vector20,euler20,vector4,euler4,limitH1,limitH2,parameter3)
                    poss.append(vector2_1)
                    poss += current_vector["poss"]
                    vector100_1 = current_vector["vector1_1"]
                
                    links1 += self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action3() 
                    self.links = links1
                    action = 3
                
            if action == 3:
                if self.getStep() == False: 
                    return  vector100_1
            
    def grab1_ts2 (self,vector,euler,vector1,euler1,vector2,euler2,vector3,euler3,vector4,euler4,limitH1,limitH2,parameter3):
        action = 0
        while config.moveState != True:
            if action == 0:
                if self.getStep() == False: 
                    poss = []
                    vector1[2] = vector1[2]
                    current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,limitH2)
                    poss = current_vector["poss"]
                    vector100_1 = current_vector["vector1_1"]

                    links1 = []
                    links1 = self.setLinks.links_action4(poss,1000) 
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action2() 
                    links1 += self.setLinks.links_action5(1) 
    
                    self.links = links1
                    action = 1
                
            if action == 1:
                if self.getStep() == False: 
                    vector5 = copy.deepcopy(vector2)
                    euler5 = euler2
                    links1 = []
                    poss = []
                    current_vector =  self.recognition2_ts2(vector1,euler1,vector2,euler2,limitH1,limitH2,parameter3)
                    poss.append(current_vector["poss"][0])
                    vector100_1 = current_vector["vector1_1"]
                    links1 = self.setLinks.links_action4(poss,1000)
                    poss = []
                    poss = current_vector["poss"]
                    links1 += self.setLinks.links_action9() 
                    links1 += self.setLinks.links_action8(poss)
                    links1 += self.setLinks.links_action7() 
                    #links1 += self.setLinks.links_action5(1) 
                    links1 += self.setLinks.links_action9() 
                    
                    poss = []
                    vector3_1 =Tmodule.Assembly(vector3,euler3)
                    poss.append(vector3_1)
                
                    links1 += self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7()
                    links1 += self.setLinks.links_action3()
                    links1 += self.setLinks.links_action5(1)
                
                    self.links = links1
                    action = 2
                
            if action == 2:
                if self.getStep() == False: 
                    vector15 = copy.deepcopy(config.currentaxle)
                    vector15_1 = {'x':vector15[0],'y':vector15[1],'z':vector15[2],'u':vector15[3],'v':vector15[4],'w':vector15[5]}
                    config.log.logger.info("过渡点关节坐标"+":"+str(vector15_1))
                    
                    vector6 = copy.deepcopy(vector3)
                    vector6[2] = vector6[2]-35 -20
                    euler6 = euler3
                    
                    vector9 = (vector6+vector2)/2
                    vector9[2] = vector9[2] -20 -20
                    vector8 = (vector6+vector9)/2
                    vector8[2] = vector8[2] -40 -20

                    config.log.logger.info("过渡坐标"+":"+str(vector8))
                    vector6_1 = Tmodule.Assembly(vector6,euler6)
                    vector8_1 = Tmodule.Assembly(vector8,euler6)
                    vector9_1 = Tmodule.Assembly(vector9,euler6)
                    
                    vector2_1 = Tmodule.Assembly(vector2,euler2)
                    
                    links1 = []
                    poss = []
                    poss.append(vector6_1)
                    links1 += self.setLinks.links_action4(poss,1000)
                    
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
                    #links1 += self.setLinks.links_action2() 
                    
                    vector20 = [-606,-428,395]
                    euler20 = { 'u':-148, 'v':87, 'w':69}
                    poss = []
                    current_vector =  self.recognition1_ts1(vector20,euler20,vector4,euler4,limitH1,limitH2,parameter3)
                    poss.append(vector2_1)
                    poss += current_vector["poss"]
                    vector100_1 = current_vector["vector1_1"]
                
                    links1 += self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action3() 
                    self.links = links1
                    action = 3
                
            if action == 3:
                if self.getStep() == False: 
                    return  vector100_1
                    
                    
    """
    下纱动作小组
    vector,euler  起始点
    vector1,euler1  夹取点
    vector2,euler2  放置点
    vector3,euler3  放置点
    vector4,euler4  回点
    limit1 限高
    limit2 限低
    parameter3 纱锭高度
    """
    def discharge1 (self,vector,euler,vector1,euler1,vector2,euler2,vector3,euler3,vector4,euler4,limitH1,limitH2,parameter3):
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
                    links1 = self.setLinks.links_action4(poss,1000) 
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action2() 
                    links1 += self.setLinks.links_action5(1) 
    
                    self.links = links1
                    action = 1
                
            if action == 1:
                if self.getStep() == False: 
                    vector1[2] = vector1[2]+20
                    vector1_1 = Tmodule.Assembly(vector1,euler1)
                    vector3 = copy.deepcopy(vector)
                    vector4 = [-500,-185,841]
                    euler4 =  { 'u':0, 'v':0, 'w':0}
                    vector3[2] = vector3[2]+20
                    vector3_1 = Tmodule.Assembly(vector3,euler)
                    vector4_1 = Tmodule.Assembly(vector4,euler4)
                    links1 = []
                    poss = []
                    poss.append(vector3_1)
                    poss.append(vector4_1)
                    vector2[2] = vector2[2]
                    current_vector =  self.recognition1(vector1,euler1,vector2,euler2,limitH1,limitH2,parameter3)
                    poss += current_vector["poss"]
                    vector100_1 = current_vector["vector1_1"]
                    # vector2_1 =Tmodule.Assembly(vector2,vector2)
                    # poss.append(vector2_1)
                
                    links1 = self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action3()
                    links1 += self.setLinks.links_action5(1) 
                
                    self.links = links1
                    action = 2
            if action == 2:
                if self.getStep() == False: 
                    vector6 = [vector2[0],vector2[1],vector2[2]+300]
                    euler6 = euler2
                    poss = []
                    vector6_1 = Tmodule.Assembly(vector6,euler6)
                    poss.append(vector6_1)

                    links1 = self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7() 
                    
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
                    
                    links1 += self.setLinks.links_action4(poss,1000) 
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action2() 
                    links1 += self.setLinks.links_action5(1) 
    
                    self.links = links1
                    action = 1
                
            if action == 1:
                if self.getStep() == False: 
                    links1 = []
                    current_vector = self.recognition3(vector1,euler1,vector2,euler2,limitH1,limitH2)
                    vector100_1 = current_vector["vector1_1"]
                    vector10 = copy.deepcopy(vector1)
                    vector10[2] = 500
                    euler10 = { 'u':0, 'v':90, 'w':90}
                    
                    poss = []
                    poss.append(current_vector["poss"][0])
                    vector200 = [87,-37.400,86.149,-192.845,26.824,-178]
                    config.currentaxle = copy.deepcopy(vector200)
                    links1 += self.setLinks.links_action4(poss,1000)
                    
                    poss = []
                    vector10[0] = 350
                    current_vector = self.recognition3(vector10,euler10,vector2,euler2,limitH1,limitH2)
                    vector100_1 = current_vector["vector1_1"]
                    poss.append(current_vector["poss"][1])
                    #poss.append(current_vector["poss"][2])
                    poss.append(current_vector["poss"][4])
                    links1 += self.setLinks.links_action8(poss)
                    
                    poss = []
                    #poss.append(current_vector["poss"][4])
                    poss.append(current_vector["poss"][5])
                    links1 += self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action3()
                    links1 += self.setLinks.links_action5(1) 
                   
                    self.links = links1
                    action = 2
                    
            if action == 2:
                if self.getStep() == False: 
                    vector6 = [vector2[0],vector2[1],500]
                    vector8 = [vector2[0],vector2[1],500]
                    euler6 = euler2
                    euler7 = { 'u':0, 'v':90, 'w':-90}
                    poss = []
                    vector6_1 = Tmodule.Assembly(vector6,euler6)
                    vector7_1 = Tmodule.Assembly(vector6,euler7)
                    vector8_1 = Tmodule.Assembly(vector8,euler6)
                    poss.append(vector6_1)
                    
                    links1 = self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action5(0.05) 
                    links1 += self.setLinks.links_action2()
                    
                    links1 += self.setLinks.links_action5(1) 
                    links1 += self.setLinks.links_action3()
                    
                    poss = []
                    poss.append(vector7_1)
                    vector3 = [-97.788,-37.400,86.149,-192.845,26.824,-167]
                    config.currentaxle = copy.deepcopy(vector3)
    
                    links1 += self.setLinks.links_action8(poss)
                    links1 += self.setLinks.links_action7() 
                    
                    self.links = links1
                    action = 3
            if action == 3:
                if self.getStep() == False: 
                    return  vector7_1


    #从托盘或者载台抓纱
    def grab3 (self,vector,euler,vector1,euler1,vector2,euler2,limitH1,limitH2):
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
                    
                    links1 += self.setLinks.links_action4(poss,1000) 
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action2() 
                    links1 += self.setLinks.links_action5(1) 
    
                    self.links = links1
                    action = 1
                
            if action == 1:
                if self.getStep() == False: 
                    links1 = []
                    current_vector = self.recognition3(vector1,euler1,vector2,euler2,limitH1,limitH2)
                    
                    vector10 = copy.deepcopy(vector1)
                    vector10[2] = 500
                    euler10 = { 'u':0, 'v':90, 'w':-90}
                    euler11 = { 'u':0, 'v':90, 'w':90}
                    
                    poss = []
                    poss.append(current_vector["poss"][0])
                    links1 += self.setLinks.links_action8(poss)
                    
                    poss = []
                    current_vector = self.recognition3(vector10,euler10,vector2,euler11,limitH1,limitH2)
                    poss.append(current_vector["poss"][0])
                    poss.append(current_vector["poss"][1])
                    poss.append(current_vector["poss"][2])
                    poss.append(current_vector["poss"][3])
                    

                    vector200 = [3,-37.400,86.149,-192.845,26.824,-167]
                    config.currentaxle = copy.deepcopy(vector200)
                    links1 += self.setLinks.links_action8(poss)
                    
                    current_vector = self.recognition3(vector2,euler11,vector2,euler2,limitH1,limitH2)
                    poss = []
                    poss.append(current_vector["poss"][4])
                    poss.append(current_vector["poss"][5])
                    links1 += self.setLinks.links_action8(poss)
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action3()
                    links1 += self.setLinks.links_action5(1) 
                   
                    self.links = links1
                    action = 2
                    
            if action == 2:
                if self.getStep() == False: 
                    vector6 = [vector2[0],vector2[1],500]
                    euler6 = euler2
                    euler7 = { 'u':0, 'v':90, 'w':90}
                    
                    poss = []
                    vector6_1 = Tmodule.Assembly(vector6,euler6)
                    poss.append(vector6_1)
                    links1 = self.setLinks.links_action4(poss,1000)
                    
                    poss = []
                    vector7_1 = Tmodule.Assembly(vector6,euler7)
                    poss.append(vector7_1)
                    vector200 = [87,-37.400,86.149,-192.845,26.824,-167]
                    config.currentaxle = copy.deepcopy(vector200)
                    links1 += self.setLinks.links_action8(poss)
                    links1 += self.setLinks.links_action7() 
                    
                    self.links = links1
                    action = 3
            if action == 3:
                if self.getStep() == False: 
                    return  vector7_1

                   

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
        #11.20 10.23MoveJ_3 
