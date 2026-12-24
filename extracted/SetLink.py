#!/usr/bin/env python3
# coding:utf-8
from tkinter import Y
from turtle import pos
import time
import config
import math 

#设置机械臂动作指令集
class SetLinks:
    def __init__(self):     
        config.log.logger.info("指令集类初始化")
        
        #开机初始化
    def linkstar(self):
        links = []
        links.append({'State':True, 'typeID': 5,})
        links.append({'State':True, 'typeID': 0,})
        links.append({'State':True, 'typeID': 1,})
        links.append({'State':True, 'typeID': 2,})
        links.append({'State':True, 'typeID': 14,'pos':1,})
        links.append({'State':True, 'typeID': 4,})
        links.append({'State':True, 'typeID': 17,})
        links.append({'State':True, 'typeID': 18,})
        links.append({'State':True, 'typeID': 0,})
        return links

    def links_action0(self):
        links = []        
        links.append({'State':True, 'typeID': 4})

        return  links
    
    def links_action1(self,poss,poss2,speedRatio=None,radius=None,name=None):
        poss0 = poss
        line = len(poss0)
        poss1 = []
        for p in poss0:
            poss3 = [str(p['x']),str(p['y']),str(p['z']),str(p['u']),str(p['v']),str(p['w'])]
            poss1.append(poss3)
        if name is None:
            name = 'drag_%d' % (int(time.time() * 1000) % 100000)
        links = []        
        links.append({'State':True, 'typeID': 7,'pos':poss1,'pos1':poss2})
        links.append({'State':True, 'typeID': 8,
                      'ratio': config.pathSpeedRatio if speedRatio is None else speedRatio,
                      'radius': config.pathRadius if radius is None else radius,
                      'name': name})
        links.append({'State':True, 'typeID': 9,'pos':config.poss_zb,'name':name})
        links.append({'State':True, 'typeID': 10,'name':name})
        links.append({'State':True, 'typeID': 11,'name':name})
        links.append({'State':True, 'typeID': 12,'name':name})
        links.append({'State':True, 'typeID': 13,})
        return links

    #关节连续轨迹（关节点列表一次走完，中途不逐点等停）
    def links_joint_path(self,joints,speedRatio=None,radius=None,name=None):
        poss1 = []
        for p in joints:
            if isinstance(p, dict):
                vals = [p['x'], p['y'], p['z'], p['u'], p['v'], p['w']]
            else:
                vals = list(p)[:6]
            poss1.append([str(v) for v in vals])
        if name is None:
            name = 'drag_j%d' % (int(time.time() * 1000) % 100000)
        links = []
        links.append({'State':True, 'typeID': 8,
                      'ratio': config.pathSpeedRatio if speedRatio is None else speedRatio,
                      'radius': config.pathRadius if radius is None else radius,
                      'name': name})
        links.append({'State':True, 'typeID': 9,'pos':poss1,'name':name})
        links.append({'State':True, 'typeID': 10,'name':name})
        links.append({'State':True, 'typeID': 11,'name':name})
        links.append({'State':True, 'typeID': 12,'name':name})
        links.append({'State':True, 'typeID': 13,})
        return links
    
    #打开夹爪（duration: 持续撑开时长(秒), None=一直撑到闭合指令）
    def links_action2(self, duration=None):
        links = []
        links.append({'State':True, 'typeID': 3, 'holdSec': duration})
        return links

    #关闭夹爪
    def links_action3(self):
        links = []
        links.append({'State':True, 'typeID': 4,})
        return links
        
#世界坐标移动
    def links_action4(self,poss,speed,acc=None,radius=None):
        poss0 = poss
        line = len(poss0)
        if speed is None:
            speed = config.lineSpeed
        if acc is None:
            acc = config.lineAcc
        if radius is None:
            radius = config.radius
        links = []
        for i in range(0,line):
            poss1 = ""
            poss1+=str(poss[i]['x'])+","
            poss1+=str(poss[i]['y'])+","
            poss1+=str(poss[i]['z'])+"," 
            poss1+=str(poss[i]['u'])+"," 
            poss1+=str(poss[i]['v'])+","
            poss1+=str(poss[i]['w'])
            links.append({'State':True, 'typeID': 15,'pos':poss1,
                          'speed':speed,'acc':acc,'radius':radius})
        return links
         

#延时
    def links_action5(self,poss):
        links = []        
        links.append({'State':True, 'typeID': 14,'pos':1})
        return links

    #夹爪闭合到 0mm（看纱锭时避免夹爪遮挡视野）
    def links_action21(self):
        links = []
        links.append({'State':True, 'typeID': 21,})
        return links

    #放纱前微松：读取当前位置并闭合到(读取位置-5)
    def links_action22(self):
        links = []
        links.append({'State':True, 'typeID': 22,})
        return links
        
#关节坐标移动
    def links_action6(self,poss,speed=None,acc=None,radius=None):
        poss0 = poss
        line = len(poss0)
        if speed is None:
            speed = config.jointSpeed
        if acc is None:
            acc = config.jointAcc
        if radius is None:
            radius = config.radius
        links = []
        for i in range(0,line):
            poss1 = ""
            poss1+=str(poss[i]['x'])+","
            poss1+=str(poss[i]['y'])+","
            poss1+=str(poss[i]['z'])+"," 
            poss1+=str(poss[i]['u'])+"," 
            poss1+=str(poss[i]['v'])+","
            poss1+=str(poss[i]['w'])    
            links.append({'State':True, 'typeID': 16,'pos':poss1,
                          'speed':speed,'acc':acc,'radius':radius})
        return links
        
   #查询是否到位
    def links_action7(self):
        links = []
        links.append({'State':True, 'typeID': 13,})
        return links
        
    #世界坐标转关节坐标计算
    def links_action8(self,poss):
        poss0 = poss
        line = len(poss0)
        links = []        
        for i in range(0,line):
            poss1 = ""
            poss1+=str(poss[i]['x'])+","
            poss1+=str(poss[i]['y'])+","
            poss1+=str(poss[i]['z'])+"," 
            poss1+=str(poss[i]['u'])+"," 
            poss1+=str(poss[i]['v'])+","
            poss1+=str(poss[i]['w'])    
            links.append({'State':True, 'typeID': 19,'pos':poss1,'pos1':poss1})
            links.append({'State':True, 'typeID': 20,'pos':poss1,'speed':100})
        return links
        
        
    def links_action9(self):
        links = []
        links.append({'State':True, 'typeID': 0})
        return links
        
    def links_action10(self):
        links = []
        links.append({'State':True, 'typeID': 10})

        return links
    
    def links_action11(self):
        links = []
        links.append({'State':True, 'typeID': 11})

        return links
        
    def links_action12(self):
        links = []
        links.append({'State':True, 'typeID': 12, 'ID1':config.ID1,'ID2':config.ID2})

        return links
        
    def links_action13(self):
        links = []
        links.append({'State':True, 'typeID': 13, 'UP_Down':config.parameter})

        return links
        
        
    def links_action14(self):
        links = []
        links.append({'State':True, 'typeID': 14, 'dim1':config.SpindleID,'dim2':config.parameter1,'dim3':config.parameter2})

        return links
        
    def links_action15(self):
        links = []
        links.append({'State':True, 'typeID': 15, 'c':config.SpindleID,'dim1':config.parameter1})

        return links

    def links_action16(self):
        links = []
        links.append({'State':True, 'typeID': 16})

        return links
        
    def links_action17(self):
        links = []
        links.append({'State':True, 'typeID': 17, 'dim1':config.SpindleID,'dim2':config.parameter1,'dim3':config.parameter2})

        return links

    def links_visulIdent(self,Mode,visualType = 0,ID = "VISUAL",InnerD = 70,OutsideD = 250,SpindlesId = 1,SpindlesHeight = 300,CameraHeight = 800,BarcodeLeft =25,BarcodeRight = 26):#视觉识别
        links = []
        visual = {
            'State':True,
            'typeID': "links_visulIdent",
            'Mode': Mode,
            'visualType': visualType,
            'ID':ID,
            'InnerD':InnerD,
            'OutsideD':OutsideD,
            'SpindlesId':SpindlesId,
            'SpindlesHeight':SpindlesHeight,
            'CameraHeight':CameraHeight,
            'BarcodeLeft':BarcodeLeft,
            'BarcodeRight':BarcodeRight
            }
        links.append(visual)

        return links
