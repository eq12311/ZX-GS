#!/usr/bin/env python3
# coding:utf-8
import rospy

from tkinter import Y
from turtle import pos
import config
import copy
from re import A, X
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
import inspect
import traceback

import Tmodule
import threading
from asyncio.sslproto import _SSLProtocolTransport
#from msilib.schema import SelfReg


"""
    获取机械臂动作步骤
    函数名：getStep()  
"""
def getStep():
    try:
        if len(config.links) == 0:
            return False
        for link in config.links:
            if link['State'] == True:
               return link
        return False
    except Exception as e:
        config.log.logger.info('SCARA Error:' + str(e.args))

def revolve(euler,vector):
    vector2 =vector.T
    u = euler['u'] / 180 * math.pi
    v = euler['v'] / 180 * math.pi
    w = euler['w'] / 180 * math.pi

    a = np.array([[1,0,0],[0,math.cos(u),-math.sin(u)],[0,math.sin(u),math.cos(u)]])
    b = np.array([[math.cos(v),0,math.sin(v)],[0,1,0],[-math.sin(v),0,math.cos(v)]])
    c = np.array([[math.cos(w),-math.sin(w),0],[math.sin(w),math.cos(w),0],[0,0,1]])

    d = np.dot(c, b)
    d = np.dot(d, a)
    e = d@vector2
     
    return e.T

#从托盘抓纱到载台动作组
def tray_platform(vector300,euler300):
    action1 = 0
    
    while config.moveState != True:
        
        if action1 == 0:#初始化
            if getStep() == False: 
                number_1 = 0
                sc1 = []
                number_2 = 0
                sc2 = []
                number_3 = 0  #放纱个数
                action1 = 1
                
        if action1 == 1:#识别载台中的空/满（2个看点）
            if getStep() == False: 
                if number_1 == 0:
                    vector = [0,0,0]
                    euler =  { 'u':0, 'v':90, 'w':0}
                else :
                    vector = [0,0,0]
                    euler =  { 'u':0, 'v':90, 'w':0}
                current_vector = platform_empty(vector300,euler300,vector,euler,config.limitH1,359)
                vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                number_2 = 0
                action1 = 2
                
        if action1 == 2:#计算空位置所在坐标
            if getStep() == False: 
                for i in range(0,config.count2):
                    vector2 = Tmodule.GetRealPoint(vector,config.spindle_coordinate1[i],euler,config.camera_py)
                    sc1.append(vector2)
                if number_1 == 0:
                    number_1 += 1
                    action1 = 1
                else  :
                    action1 = 3
                    
        if action1 == 3:#看载台第一个纱锭放位
            if getStep() == False: 
                vector3 = [0,0,0]
                euler3 =  { 'u':0, 'v':90, 'w':0}
                current_vector = platform_place(vector300,euler300,vector3,euler3,config.limitH1,359)
                vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                action1 = 4
                
        if action1 == 4:#托盘空满（2个看点）
            if getStep() == False: 
                if number_2 == 0:
                    vector4 = [0,0,0]
                    euler4 =  { 'u':0, 'v':90, 'w':0}
                else :
                    vector4 = [0,0,0]
                    euler4 =  { 'u':0, 'v':90, 'w':0}
                current_vector = tray_empty(vector300,euler300,vector4,euler4,config.limitH1,359)
                vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                action1 = 3
                
        if action1 == 2:#计算纱锭粗略坐标
            if getStep() == False: 
                for i in range(0,config.count1):
                    vector5 = Tmodule.GetRealPoint(vector,config.spindle_coordinate1[i],euler,config.camera_py)
                    sc2.append(vector5)
                if number_2 == 0:
                    number_2 += 1
                    action1 = 4
                else  :
                    action1 = 5

        if action1 == 5:#识别纱锭精确位置
            if getStep() == False: 
                vector3 = [0,0,0]
                euler3 =  { 'u':0, 'v':90, 'w':0}
                current_vector = tray_empty(vector300,euler300,vector3,euler3,vector4,euler4,config.limitH1,359)
                vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                action1 = 6
                
        if action1 == 6:#抓放纱
            if getStep() == False: 
                vector3 = [0,0,0]
                euler3 =  { 'u':0, 'v':90, 'w':0}
                current_vector = grab1(vector300,euler300,vector3,euler3,vector4,euler4,config.limitH1,359)
                vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                
                current_vector = discharge1(vector300,euler300,vector3,euler3,vector4,euler4,config.limitH1,359)
                vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                action1 = 7
                number_3 += 1
                
        if action1 == 7:#看载台第N个纱锭放位
            if getStep() == False: 
                if number_3  < len(sc1) and number_3  < len(sc2):
                    vector3 = [0,0,0]
                    euler3 =  { 'u':0, 'v':90, 'w':0}
                    current_vector = platform_place(vector300,euler300,vector3,euler3,config.limitH1,359)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    action1 = 5
                else :
                    action1 = 10

        if action1 == 10:#看载台第N个纱锭放位
            if getStep() == False: 
                return number_3

#从载台抓纱到纱勾动作组
def platform_Yarn(vector,euler,yarn1):
    action2 = 0
    while config.moveState != True:
        
        if action2 == 0:#初始化
            if getStep() == False: 
                number_1 = 0
                sc1 = []
                number_3 = 0
                action2 = 1
                
        if action2 == 1:#识别二维码
            if getStep() == False: 
                vector2 = [0,0,0]
                euler2 =  { 'u':0, 'v':90, 'w':0}
                current_vector = QR_code(vector,euler,vector2,euler2)
                vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                vector5 = []
                euler5 = []
                hooks2 = 0
                action2 = 2

        if action2 == 2:#识别挂钩
            if getStep() == False: 
                vector3 = [0,0,0]
                euler3 =  { 'u':0, 'v':90, 'w':0}
                current_vector = hooks_code(vector300,euler300,vector3,euler3)
                vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                hooks2 += 1
                action2 = 3

        if action2 == 3:#记录挂钩数据
            if getStep() == False: 
                config.putPos = [0,0,0]
                vector4 = Tmodule.GetRealPoint(vector3,config.putPos,euler3,config.camera_py)
                vector5.append(vector4)
                euler5.append (euler3)
                if hooks2 < 3:
                    action2 = 2
                else :
                    action2 = 4
                    
        if action2 == 4:#识别载台中的空/满（2个看点）
            if getStep() == False: 
                if number_1 == 0:
                    vector = [0,0,0]
                    euler =  { 'u':0, 'v':90, 'w':0}
                else :
                    vector = [0,0,0]
                    euler =  { 'u':0, 'v':90, 'w':0}
                current_vector = platform_empty(vector300,euler300,vector,euler,config.limitH1,359)
                vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                number_2 = 0
                action2 = 5
                
        if action1 == 5:#计算空位置所在坐标
            if getStep() == False: 
                for i in range(0,config.count2):
                    vector2 = Tmodule.GetRealPoint(vector,config.spindle_coordinate1[i],euler,config.camera_py)
                    sc1.append(vector2)
                if number_1 == 0:
                    number_1 += 1
                    action1 = 1
                else  :
                    action1 = 3
                    
        if action1 == 6:#识别单个纱锭
            if getStep() == False: 
                # vector6 = vector1 + config.spindle_coordinate[yarn3]
                vector6 = np.array([0,0,0])
                vector31 = [780,-129]
                if vector6[0] < vector31[0]+config.camera_py[2]:
                    if  vector6[1]<0:
                        euler6 = { 'u':0, 'v':90, 'w':-45}
                    else :
                        euler6 = { 'u':0, 'v':90, 'w':45}
                else :
                    euler6 = { 'u':0, 'v':90, 'w':0}
                vector7 = vector6-revolve(euler6,config.camera_py)
                current_vector = single_yarn(vector300,euler300,vector7,euler6)
                vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                config.action1 = 7

        if action1 == 7:#上纱动作
            if getStep() == False: 
                if number_3  < len(sc1) and number_3  < 3: 
                    config.SingleSpindle = np.array([0,0,0])
                    vector10 = Tmodule.GetRealPoint(vector7,config.SingleSpindle,euler6,config.camera_py)
                    vector31 = [780,-129]
                    if vector10[0] < vector31[0]:
                        if  vector10[1]<vector31[1]:
                            euler10 = { 'u':0, 'v':90, 'w':-45}
                        else :
                            euler10 = { 'u':0, 'v':90, 'w':45}
                    else :
                        euler10 = { 'u':0, 'v':90, 'w':0}
                    vector11 = Tmodule.GetThePinchPoint(vector10,euler10,config.gripper_py)
                    vector11[2] = vector11[2]-77
                    
                    vector12 = vector5[yarn2]
                    euler12 = euler5[yarn2]
                    vector13 = Tmodule.GetThePinchPoint(vector12,euler12,config.gripper_py)
                    euler13 = euler12
                    
                    # current_vector = Absorb_items2(vector300,euler300,vector11,euler10,vector13,euler13)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    yarn2 += 1
                    yarn3 += 1
                    yarn4 += 1
                    action2 = 999
                else :
                    action2 = 6

        if action2 == 998:#异常结束
            if getStep() == False: 
                vector1_1 = []
                vector1_1 =Tmodule.Assembly(vector300,euler300)
                a = {"result":1,"vector":vector1_1}
                return a
            
        if action2 == 999:#正常结束
            if getStep() == False: 
                vector1_1 =Tmodule.Assembly(vector300,euler300)
                a = {"result":0,"vector":vector1_1}
                return a

#从纱架抓纱到载盘
def Yarn_platform(vector,euler,yarn1):
    action3 = 0
    while config.moveState != True:

        if action3 == 0:#初始化
            if getStep() == False: 
                number_1 = 0
                sc1 = []
                number_3 = 0
                action3 = 1

        if action3 == 1:#识别载台中的空/满（2个看点）
            if getStep() == False: 
                if number_1 == 0:
                    vector = [0,0,0]
                    euler =  { 'u':0, 'v':90, 'w':0}
                else :
                    vector = [0,0,0]
                    euler =  { 'u':0, 'v':90, 'w':0}
                current_vector = platform_empty(vector300,euler300,vector,euler,config.limitH1,359)
                vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                action3 = 2
                
        if action3 == 2:#计算空位置所在坐标
            if getStep() == False: 
                for i in range(0,config.count2):
                    vector2 = Tmodule.GetRealPoint(vector,config.spindle_coordinate1[i],euler,config.camera_py)
                    sc1.append(vector2)
                if number_1 == 0:
                    number_1 += 1
                    action3 = 1
                else  :
                    action3 = 3
                
        if action3 == 3:#识别二维码
            if getStep() == False: 
                vector3 = [0,0,0]
                euler3 =  { 'u':0, 'v':90, 'w':0}
                current_vector = QR_code(vector300,euler300,vector3,euler3)
                vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                number_3 = 0
                action3 = 4

        if action3 == 4:#识别空纱抓取点
            if getStep() == False: 
                vector3 = [0,0,0]
                euler3 =  { 'u':0, 'v':90, 'w':0}
                current_vector = hooks_code(vector300,euler300,vector3,euler3)
                vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                number_3 += 1
                action3 = 5
                
        if action3 == 5:#抓放动作
            if getStep() == False: 
                vector3 = [0,0,0]
                euler3 =  { 'u':0, 'v':90, 'w':0}
                current_vector = hooks_code(vector300,euler300,vector3,euler3)
                vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                number_3 += 1
                action3 = 6
                
        if action3 == 6:#识别下一个放置位
            if getStep() == False: 
                if number_3  < len(sc1) and number_3  <= 3:
                    vector3 = [0,0,0]
                    euler3 =  { 'u':0, 'v':90, 'w':0}
                    current_vector = hooks_code(vector300,euler300,vector3,euler3)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    number_3 += 1
                    action3 = 4
                else :
                    action3 = 999
                    
        if action3 == 999:#结束动作组
            if getStep() == False: 
                return number_3
            
#从纱架抓纱到载盘
def platform_tray(vector,euler,yarn1):
    action4 = 0
    while config.moveState != True:

        if action4 == 0:#初始化
            if getStep() == False: 
                number_1 = 0
                sc1 = []
                number_3 = 0
                number_2 = 0
                sc2 = []
                action4 = 1

        if action4 == 1:#识别载台中的空/满（2个看点）
            if getStep() == False: 
                if number_1 == 0:
                    vector = [0,0,0]
                    euler =  { 'u':0, 'v':90, 'w':0}
                else :
                    vector = [0,0,0]
                    euler =  { 'u':0, 'v':90, 'w':0}
                current_vector = platform_empty(vector300,euler300,vector,euler,config.limitH1,359)
                vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                action4 = 2
                
        if action4 == 2:#计算空位置所在坐标
            if getStep() == False: 
                for i in range(0,config.count2):
                    vector2 = Tmodule.GetRealPoint(vector,config.spindle_coordinate1[i],euler,config.camera_py)
                    sc1.append(vector2)
                if number_1 == 0:
                    number_1 += 1
                    action4 = 1
                else  :
                    action4 = 3
                    
        if action4 == 3:#识别载台中的空/满（2个看点）
            if getStep() == False: 
                if number_2 == 0:
                    vector = [0,0,0]
                    euler =  { 'u':0, 'v':90, 'w':0}
                else :
                    vector = [0,0,0]
                    euler =  { 'u':0, 'v':90, 'w':0}
                current_vector = platform_empty(vector300,euler300,vector,euler,config.limitH1,359)
                vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                number_2 = 0
                action4 = 4
                
        if action4 == 4:#计算空位置所在坐标
            if getStep() == False: 
                for i in range(0,config.count2):
                    vector2 = Tmodule.GetRealPoint(vector,config.spindle_coordinate1[i],euler,config.camera_py)
                    sc2.append(vector2)
                if number_2 == 0:
                    number_2 += 1
                    action4 = 3
                else  :
                    action4 = 5
                    
        if action4 == 5:#识别纱锭精确位置
            if getStep() == False: 
                vector3 = [0,0,0]
                euler3 =  { 'u':0, 'v':90, 'w':0}
                current_vector = tray_empty(vector300,euler300,vector3,euler3,vector4,euler4,config.limitH1,359)
                vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                action4 = 6
                
        if action4 == 6:#抓放纱
            if getStep() == False: 
                vector3 = [0,0,0]
                euler3 =  { 'u':0, 'v':90, 'w':0}
                current_vector = grab1(vector300,euler300,vector3,euler3,vector4,euler4,config.limitH1,359)
                vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                
                current_vector = discharge1(vector300,euler300,vector3,euler3,vector4,euler4,config.limitH1,359)
                vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                action4 = 7
                number_3 += 1
                
        if action4 == 7:#看载台第N个纱锭放位
            if getStep() == False: 
                if number_3  < len(sc1) and number_3  < len(sc2):
                    vector3 = [0,0,0]
                    euler3 =  { 'u':0, 'v':90, 'w':0}
                    current_vector = platform_place(vector300,euler300,vector3,euler3,config.limitH1,359)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    action4 = 5
                else :
                    action4 = 9999

        if action4 == 9999:  #动作组结束
            if getStep() == False: 
                return number_3
                



#门字型动作
def recognition(vector,euler,vector1,euler1,limitH1,limitH2):

    hight =0
    hight = Tmodule.Hcontrast(vector[2],vector1[2],limitH1,limitH2)
    vector_1 =Tmodule.Assembly(vector,euler)
    vector1_1 =Tmodule.Assembly(vector1,euler1)

    poss = []
    poss1 = Tmodule.route_planning3(vector_1,vector1_1,hight)
    poss = poss1[1]
    poss.append(vector1_1)
    a = {"poss":poss,"vector1_1":vector1_1}
    return a
       
#下纱型动作
def recognition1(vector,euler,vector1,euler1,limitH1,limitH2,parameter3):

    poss = []
    vector_1 =Tmodule.Assembly(vector,euler)
    poss.append(vector_1)
    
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
def recognition2(vector,euler,vector1,euler1,limitH1,limitH2,parameter3):

    hight =0
    vector2 = copy.deepcopy(vector)
    vector2[1] = -940
    vector2[2] = 211 + parameter3 + 100
    euler2 = euler
    hight = Tmodule.Hcontrast(vector[2],vector2[2],limitH1,limitH2)
    vector_1 =Tmodule.Assembly(vector,euler)
    vector2_1 =Tmodule.Assembly(vector2,euler2)

    poss = []
    poss1 = Tmodule.route_planning3(vector_1,vector2_1,hight)
    poss = poss1[1]
    poss.append(vector2_1)
   
    vector3 = [-714,-615,vector2[2]]
    euler3 = { 'u':45, 'v':88, 'w':-90}
    hight = Tmodule.Hcontrast(vector2[2],vector3[2],limitH1,limitH2)
    vector3_1 =Tmodule.Assembly(vector3,euler3)

    poss1 = Tmodule.route_planning3(vector2_1,vector3_1,hight)
    poss += poss1[1]
    poss.append(vector3_1)

    vector1_1 =Tmodule.Assembly(vector1,euler1)
    poss.append(vector1_1)
    

    a = {"poss":poss,"vector1_1":vector1_1}
    return a



#回零点
def Power_on_return_to_zero1(vector,euler,poss2,vector1,euler1,limitH1,limitH2):

    current_vector = recognition(vector,euler,vector1,euler1,limitH1,limitH2)
    poss = current_vector["poss"]
    vector1_1 = current_vector["vector1_1"]

    links1 = []
    links1 = config.setLinks.links_action1(poss,poss2) 
    
    config.links = links1
    
    return vector1_1

#识别物体空（门字）
def object_empty(vector,euler,vector1,euler1,limitH1,limitH2):
    
    current_vector = recognition(vector,euler,vector1,euler1,limitH1,limitH2)
    poss = current_vector["poss"]
    vector1_1 = current_vector["vector1_1"]

    print("回零点：关节坐标回零")
    print(poss)
    return vector1_1

#识别物体满（门字）
def object_full(vector,euler,vector1,euler1,limitH1,limitH2):
    
    current_vector = recognition(vector,euler,vector1,euler1,limitH1,limitH2)
    poss = current_vector["poss"]
    vector1_1 = current_vector["vector1_1"]
   
    print("识别载台放置")
    print(poss)
    return vector1_1
    
#识别二维码
def QR_code(vector,euler,vector1,euler1):
    links1 = []
    current_vector = recognition(vector,euler,vector1,euler1)
    links1 = current_vector["links1"]
    vector1_1 = current_vector["vector1_1"]

    links0 = config.setLinks.links_action12()  #识别二维码
    links1 = links1 + links0
    # config.links = links1
    return vector1_1

#识别挂钩
def hooks_code(vector,euler,vector1,euler1):
    links1 = []
    current_vector = recognition(vector,euler,vector1,euler1)
    links1 = current_vector["links1"]
    vector1_1 = current_vector["vector1_1"]

    links0 = config.setLinks.links_action13()  #识别挂钩
    links1 = links1 + links0
    # config.links = links1
    return vector1_1

#识别单个纱锭
def single_yarn(vector,euler,vector1,euler1):

    links1 = []
    current_vector = recognition(vector,euler,vector1,euler1)
    links1 = current_vector["links1"]
    vector1_1 = current_vector["vector1_1"]
    
    config.single_coordinate = []
    links0 = config.setLinks.links_action14()  #识别单个纱锭
    links1 = links1 + links0
    # config.links = links1
    print("识别单个纱锭：3个过渡点，到纱锭上方30cm处，停止1S后开始识别")
    return vector1_1

#识别回收纱放置位置
def recovery(vector,euler,vector1,euler1):

    links1 = []
    current_vector = recognition(vector,euler,vector1,euler1)
    links1 = current_vector["links1"]
    vector1_1 = current_vector["vector1_1"]
    
    config.single_coordinate = []
    links0 = config.setLinks.links_action16()  #识别回收纱放置位置
    links1 = links1 + links0
    config.links = links1

    return vector1_1

"""
上纱动作小组
vector,euler  起始点
poss2 起始点关节坐标
vector1,euler1  夹取点
vector2,euler2  放置点
vector3,euler3  回点
limit1 限高
limit2 限低
parameter3 纱锭高度
"""
def grab1 (vector,euler,poss2,vector1,euler1,vector2,euler2,vector3,euler3,limitH1,limitH2,parameter3):
    action = 0
    while config.moveState != True:
        if action == 0:
            if getStep() == False: 
                poss = []
                current_vector = recognition(vector,euler,vector1,euler1,limitH1,limitH2)
                poss = current_vector["poss"]
                vector100_1 = current_vector["vector1_1"]

                links1 = []
                links1 = config.setLinks.links_action1(poss,poss2) 
                links1 += config.setLinks.links_action2() 
    
                config.links = links1
                action = 1
                
        if action == 1:
            if getStep() == False: 
                vector4 = vector2
                euler4 = euler2
                poss2 = config.currentaxle
                links1 = []
                poss = []
                current_vector =  recognition2(vector1,euler1,vector4,euler4,limitH1,limitH2,parameter3)
                poss = current_vector["poss"]
                vector100_1 = current_vector["vector1_1"]
                vector2_1 =Tmodule.Assembly(vector2,euler2)
                poss.append(vector2_1)
                
                links1 = config.setLinks.links_action1(poss,poss2)
                config.links = links1
                action = 2
                
        if action == 2:
            if getStep() == False: 
                vector5 = copy.deepcopy(vector2)
                vector5[2] = vector5[2]-parameter3/3
                euler5 = euler2
                vector5_1 =Tmodule.Assembly(vector5,euler5)
                poss2 = config.currentaxle
                links1 = []
                poss = []
                poss.append(vector5_1)
                current_vector =  recognition1(vector5,euler5,vector3,euler3,limitH1,limitH2,parameter3)
                poss = current_vector["poss"]
                vector1_1 = current_vector["vector1_1"]
                poss.append(vector1_1)
                
                links1 = config.setLinks.links_action1(poss,poss2)
                config.links = links1
                action = 3
                
        if action == 3:
            if getStep() == False: 
                return 

#放纱到托盘或者载台
def discharge1 (vector,euler,vector1,euler1,vector2,euler2):
              #   起始点，       夹取点，         放置点
   return 

#从托盘或者载台抓纱
def grab2 (vector,euler,vector1,euler1,vector2,euler2):
              #   起始点，       夹取点，         放置点
    return 

#放纱到托盘或者载台
def discharge1 (vector,euler,vector1,euler1,vector2,euler2):
              #   起始点，       夹取点，         放置点
   return 
