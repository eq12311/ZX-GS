#!/usr/bin/env python3
# coding:utf-8
from unittest import result
import numpy as np
import configparser
import math
import yaml
import random

import logging
from logging import handlers
import os
import time
import VisulGS

    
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
def state():
    print("sys")



def sysState():
    #print("sys")
    global number
    global Heartbeat
    global HeartTime
    global ErrReportExec
    global ErrFlag
    global VisResult,FailNum,CardBoard
    
    VisResult = 0
    FailNum = 0
    CardBoard = 0
    ErrReportExec = False
    ErrFlag = False
    number = random.randint(0,65535)       # 包号
    Heartbeat = True      # 发送心跳
    HeartTime = 0          # 心跳计数器

"""
函数名：visStart()
功能  启动视觉线程
"""
def visStart():
    global manageRos
    global vis
    global circles
    global circle
    global hight
    global box,boxLR,arucoID,arucoLength
    global lineBox
    global msgGrabList,msgCodeList,msgUpperHookList,msgLocationList,msgBottomHookList

    msgGrabList = []
    msgCodeList = []
    msgUpperHookList = []
    msgLocationList = []
    msgBottomHookList = []
    # int32 Mode
    # int32 visualType
    # Coordinates[] Grab
    # Coordinates[] Code
    # Coordinates[] UpperHook
    # Coordinates[] BottomHook
    # Coordinates[] Location
    # int32 Exception 
    # bool Results
    # int32 SpindlesNum
    # string ID
    # int32 State

    arucoLength = 45
    arucoID = 0
    boxLR = 0

    vis = VisulGS.VisConnect()
    box = []
    lineBox = []
    circles = []
    circle= {'x':0,'y':0,'z':0}
    hight = 0


"""
函数名：realsenseStart()
功能  启动视觉线程
"""
def realsenseStart():
    global realsenseExec#识别状态：false无动作；true开始识别
    global realsenseExecEnd#识别结果状态：false无动作；true识别完成
    global realsenseMode#识别结果状态：false无动作；true识别完成
    global dx,dy,dz,da,diameter,spindlesCnt,innerD,outsideD
    global bundleState,spindlesHeight,cameraHeight,objectD,visualType
    global useBag,testSW,testMode,testType,testParam
    global cameraOnline
    useBag = False
    testSW = False
    testMode = 0
    testType = 0

    realsenseExec = False 
    realsenseExecEnd = False
    spindlesCnt = 0
    bundleState = 0
    dx,dy,dz,da = 0,0,0,0
    diameter = 0
    innerD,outsideD = 0,0
    innerDiameter = 0
    realsenseMode = 0
    spindlesHeight = 0
    cameraHeight = 0
    objectD = 0
    visualType = 0
    cameraOnline = False   # 相机在线状态：True在线 False离线(由VisulGS维护)

class DailyRuntimeFileHandler(logging.FileHandler):
    """普通日志按记录日期写入图片目录，跨天时切换文件。"""

    def __init__(self, root):
        self.root = os.path.abspath(root)
        filename = self._filename(time.time())
        os.makedirs(os.path.dirname(filename), exist_ok=True)
        super().__init__(filename, encoding='utf-8')

    def _filename(self, timestamp):
        local_time = time.localtime(timestamp)
        folder = time.strftime('%Y%m%d', local_time)
        name = time.strftime('%Y-%m-%d', local_time) + '.log'
        return os.path.join(self.root, folder, name)

    def emit(self, record):
        # logging.Handler.handle 持有锁，避免并发写入时重复切换文件。
        try:
            filename = self._filename(record.created)
            if filename != self.baseFilename:
                os.makedirs(os.path.dirname(filename), exist_ok=True)
                if self.stream is not None:
                    self.stream.close()
                    self.stream = None
                self.baseFilename = filename
            super().emit(record)
        except Exception:
            self.handleError(record)


class Logger(object):
    level_relations = {
        'debug':logging.DEBUG,
        'info':logging.INFO,
        'warning':logging.WARNING,
        'error':logging.ERROR,
        'crit':logging.CRITICAL
    }#日志级别关系映射

    def __init__(self,filename,level='info',when='D',backCount=3,fmt='【%(asctime)s】  %(message)s',daily_root=None):#- %(pathname)s[line:%(lineno)d] - %(levelname)s:
        self.logger = logging.getLogger(filename)
        format_str = logging.Formatter(fmt)#设置日志格式
        self.logger.setLevel(self.level_relations.get(level))#设置日志级别
        sh = logging.StreamHandler()#往屏幕上输出
        sh.setFormatter(format_str) #设置屏幕上显示的格式
        if daily_root is not None:
            th = DailyRuntimeFileHandler(daily_root)
        else:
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
    # 与 vis.log 使用同一个日期目录，也随已有的五天目录清理策略清理。
    log_path = os.path.join(VIS_IMAGE_ROOT, time.strftime('%Y%m%d'))
    os.makedirs(log_path, exist_ok=True)
    log_filename = time.strftime('%Y-%m-%d') + '.log'
    log_name = os.path.join(log_path,log_filename)
    log = Logger(log_name,level='debug',daily_root=VIS_IMAGE_ROOT)


# ===== 视觉识别专用日志（写到当天图片目录 vis_image/YYYYMMDD/vis.log）=====
VIS_IMAGE_ROOT = '/home/jyagv/vis_image'   # 与 VisulGS.py 保持一致
_visLog = None            # 当前 logger 实例
_visLogDate = None        # 当前 logger 对应的日期(YYYYMMDD)

def _ensureVisLog():
    """按当天日期创建/复用写到 VIS_IMAGE_ROOT/YYYYMMDD/vis.log 的 logger。
    跨天自动切换到新目录。返回当前 logger 对象；失败返回 None。"""
    global _visLog, _visLogDate
    today = time.strftime("%Y%m%d")
    if _visLog is not None and _visLogDate == today:
        return _visLog
    # 跨天重建前，清空旧 logger 的 handler，避免 getLogger 同名复用导致 handler 累积、屏幕重复输出
    if _visLog is not None:
        try:
            for h in list(_visLog.logger.handlers):
                _visLog.logger.removeHandler(h)
                h.close()
        except Exception:
            pass
    folder = os.path.join(VIS_IMAGE_ROOT, today)
    try:
        if not os.path.exists(folder):
            os.makedirs(folder)
        log_path = os.path.join(folder, 'vis.log')
        _visLog = Logger(log_path, level='debug')
        _visLogDate = today
    except Exception as e:
        print("[visLog] init error: {}".format(e))
        _visLog = None
    return _visLog

def visLogInfo(msg):
    """写到当天图片目录 vis.log 的统一入口(自动跨天切换，同时输出到屏幕)。"""
    try:
        lg = _ensureVisLog()
        if lg is not None:
            lg.logger.info(msg)
        else:
            print(msg)
    except Exception as e:
        print("[visLog] write error: {}".format(e))
        print(msg)
