#!/usr/bin/env python3
# coding:utf-8

#__version__ = "1.0.3-20260409"

from ast import Return
from base64 import b16decode
from copy import deepcopy
from re import T
from stringprep import c22_specials
from unittest import result
import pyrealsense2 as rs
import rospy
import numpy as np
import cv2
import math
import threading
import time

import sys
import socket
import cv2.aruco as aruco
from numpy import True_, signedinteger
import time
import sys, os
import shutil
import datetime
import inspect
import ctypes
import random
import ConfigGS
import traceback
import math
import queue
import json
from UpperHook import estimate_upper_hook, validate_options
from UpperHookTracking import HookFramePairs
from HookFailureCapture import HookFailureCapture
from HookGeometry import select_lower_hook_contour, fit_lower_hook_depth, lower_hook_axis
from struct import pack , unpack
from scipy.stats import norm
import numpy as np
import csv
import imutils
from imutils import perspective
from imutils import contours
from scipy.spatial import distance as dist
from YoloOnnx import *
import open3d as o3d
from numba import jit
from collections import defaultdict, deque

# 图片保存根目录与保留天数（硬编码）
VIS_IMAGE_ROOT = '/home/jyagv/vis_image'
VIS_IMAGE_KEEP_DAYS = 5

def cleanup_vis_image_folders(root=VIS_IMAGE_ROOT, keep_days=VIS_IMAGE_KEEP_DAYS):
    """启动时清理过期图片文件夹。
    仅删除名字严格匹配 YYYYMMDD 且为合法日期、且日期 <= today-keep_days 的子目录；
    其余文件/目录一律跳过。全程容错，绝不抛异常影响视觉主线程。"""
    try:
        if not os.path.exists(root):
            os.makedirs(root)
            return
        cutoff = datetime.date.today() - datetime.timedelta(days=keep_days)
        for name in os.listdir(root):
            full = os.path.join(root, name)
            if not os.path.isdir(full):
                continue                       # 跳过非目录（如残留文件、配置）
            if len(name) != 8 or not name.isdigit():
                continue                       # 跳过非 YYYYMMDD 命名的目录
            try:
                folder_date = datetime.datetime.strptime(name, '%Y%m%d').date()
            except ValueError:
                continue                       # 非法日期（如 20260230）跳过
            if folder_date <= cutoff:
                shutil.rmtree(full, ignore_errors=True)
                print(f"[vis_image] removed expired folder: {full}")
    except Exception as e:
        print(f"[vis_image] cleanup error (ignored): {e}")

def testStr():
    print("ces")

@jit
def filter_points(points, min_bound, max_bound):
    cropped_indices = np.where(((points >= min_bound) & (points <= max_bound)).all(axis=1))[0]
    return cropped_indices


def _count_corner_regions_above_depth(img_depth, result_box, half_w, half_h, depth_threshold):
    """统计矩形框四角区域中深度超过阈值的区域数量。"""
    img_h, img_w = img_depth.shape[:2]
    x, y, w, h = [int(v) for v in result_box[:4]]
    corners = (
        (x, y),
        (x + w, y),
        (x, y + h),
        (x + w, y + h),
    )
    above_count = 0

    for corner_x, corner_y in corners:
        xmin = max(corner_x - half_w, 0)
        xmax = min(corner_x + half_w, img_w)
        ymin = max(corner_y - half_h, 0)
        ymax = min(corner_y + half_h, img_h)
        if xmin >= xmax or ymin >= ymax:
            continue

        region_depth = img_depth[ymin:ymax, xmin:xmax]
        # 250mm 以下通常是无效近距噪声，按现场规则先过滤掉。
        valid_depth = region_depth[region_depth >= 250]
        if valid_depth.size == 0:
            continue

        sorted_depth = np.sort(valid_depth, axis=None)
        start_idx = int(sorted_depth.size * 0.05)
        end_idx = max(int(math.ceil(sorted_depth.size * 0.10)), start_idx + 1)
        sample_depth = sorted_depth[start_idx:end_idx]
        if sample_depth.size == 0:
            continue

        # 取较浅的 5%-10% 区间均值，减少极端大值对角区判断的干扰。
        if float(np.mean(sample_depth)) > depth_threshold:
            above_count += 1

    return above_count

class VisConnect(threading.Thread):
    def __init__(self):
        threading.Thread.__init__(self, name="VisConnect")
        #self.lock = threading.Lock()
        #启动时清理过期图片文件夹（保留最近 VIS_IMAGE_KEEP_DAYS 天）
        cleanup_vis_image_folders()
        self.getimage = False
        self._frame_lock = threading.Lock()
        self._frame_snapshot = None
        self._frame_sequence = 0
        self._camera_generation = 0
        self.yolov8Detector = YOLOv8_Onnx()
        print(ConfigGS.testParam)
        self.testParam = ConfigGS.testParam
        if self.testParam.get('upperHookMode', 'depth') not in ('legacy', 'shadow', 'depth'):
            raise ValueError('upperHookMode must be legacy, shadow or depth')
        validate_options(self.testParam.get('upperHookOptions', {}))
        self.useBag = self.testParam.get('useBag', False)
        if self.useBag:
            bag_file = '/home/jyagv/jyagv_params/amr_visual/0x85.bag'
            # 20240312_153227 20240312_153413 20240430_181257
            #0x82 20240427_171207  20240430_181639
            #0x84 0 20240430_181257
            #0x84 0 20240430_181517.bag
            config = rs.config()
            rs.config.enable_device_from_file(config, bag_file, repeat_playback=True)
            self.pipeline = rs.pipeline()
            profile = self.pipeline.start(config)

            config.enable_stream(rs.stream.depth, 1280, 720, rs.format.z16,1)
            config.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8,1)
        else:
            self.pc = rs.pointcloud()
            self.points = rs.points()
            self._startCamera()
        self.align_to = rs.stream.color
        self.align = rs.align(self.align_to)
        self.GetImgthread = threading.Thread(target=self.GetImg, name='GetImgthread', daemon=True)
        self.GetImgthread.start()
        #self.state = threading.Condition()
        #self.sendPaused = True
        print("self.sendPaused = True")

    def _startCamera(self):
        """启动真实相机pipeline(配置流并start)。重连时复用。失败抛异常。"""
        self._camera_generation += 1
        self.pipeline = rs.pipeline()
        config1 = rs.config()
        config1.enable_stream(rs.stream.depth, 1280, 720, rs.format.z16, 6)
        config1.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 6)

        # Start streaming
        self.pipe_profile = self.pipeline.start(config1)
        self.depth_sensor = self.pipeline.get_active_profile().get_device().query_sensors()[0]
        self.depth_sensor.set_option(rs.option.laser_power,30.0)
        print(self.depth_sensor.get_option(rs.option.laser_power))
        self.camera_settings = {}
        for name in ('laser_power', 'exposure', 'gain', 'enable_auto_exposure', 'emitter_enabled'):
            try:
                option = getattr(rs.option, name)
                if self.depth_sensor.supports(option):
                    self.camera_settings[name] = self.depth_sensor.get_option(option)
            except Exception:
                pass
        ConfigGS.visLogInfo('相机深度参数 ' + json.dumps(self.camera_settings))

    def _stopPipelineSafe(self):
        """安全停止pipeline(忽略已停止/未启动等异常)。"""
        try:
            self.pipeline.stop()
        except Exception:
            pass

    def _reconnect(self):
        """相机重连。递增退避1→2→5→10s封顶，成功返回True并恢复状态，全程不抛异常。"""
        backoff_seq = [1, 2, 5, 10]
        attempt = 0
        ConfigGS.visLogInfo("相机重连开始")
        while True:
            wait = backoff_seq[min(attempt, len(backoff_seq)-1)]
            time.sleep(wait)
            try:
                self._stopPipelineSafe()        # 先安全停止旧pipeline
                self._startCamera()             # 重建配置并start
                self.depth_scale = None         # 强制首帧重新获取内参
                ConfigGS.cameraOnline = True
                ConfigGS.visLogInfo("相机重连成功(第{}次尝试)".format(attempt+1))
                return True
            except Exception as e:
                attempt += 1
                next_wait = backoff_seq[min(attempt, len(backoff_seq)-1)]
                ConfigGS.visLogInfo("相机重连失败(第{}次): {}, {}s后重试".format(attempt, e, next_wait))
                # 永不退出，一直重试直到相机恢复

    def run(self):
        self.depth_scale  = None
        
        while True:
            try:
                self.frames = self.pipeline.wait_for_frames(timeout_ms=5000)
                self.aligned_frames = self.align.process(self.frames)
                self.depth_frame = self.aligned_frames.get_depth_frame()
                self.color_frame = self.aligned_frames.get_color_frame()
                if self.depth_scale is None:
                    self.depth_scale = self.depth_frame.get_units()
                    self.depth_intrin = self.depth_frame.profile.as_video_stream_profile().intrinsics
                    self.color_intrin = self.color_frame.profile.as_video_stream_profile().intrinsics
                    self.depth_to_color_extrin = self.depth_frame.profile.get_extrinsics_to(self.color_frame.profile)

                    # 内参矩阵
                    self.intr_matrix = np.array([
                        [self.color_intrin.fx, 0, self.color_intrin.ppx], [0, self.color_intrin.fy, self.color_intrin.ppy], [0, 0, 1]
                    ])
                    # 转换为open3d中的相机参数
                    self.pinhole_camera_intrinsic = o3d.camera.PinholeCameraIntrinsic(
                        self.color_intrin.width, self.color_intrin.height, self.color_intrin.fx, self.color_intrin.fy, self.color_intrin.ppx, self.color_intrin.ppy)
                    # 相机畸变系数(intr.coeffs)
                    self.intr_coeffs = np.array(self.color_intrin.coeffs)

                color = np.asanyarray(self.color_frame.get_data()).copy()
                depth = np.asanyarray(self.depth_frame.get_data()).copy()
                with self._frame_lock:
                    self._frame_sequence += 1
                    self.img_color, self.img_depth = color, depth
                    self._frame_snapshot = {
                        'sequence': self._frame_sequence,
                        'frame_number': self.depth_frame.get_frame_number(),
                        'timestamp_ms': self.depth_frame.get_timestamp(),
                        'frame_key': (self._camera_generation, self.depth_frame.get_frame_number(),
                                      self.depth_frame.get_timestamp()),
                        'received': time.monotonic(),
                        'color': color, 'depth': depth,
                        'depth_scale': self.depth_scale,
                        'camera_settings': dict(getattr(self, 'camera_settings', {})),
                        'intrinsics': self.depth_intrin,
                    }
                self.getimage = True
                if not ConfigGS.cameraOnline:
                    ConfigGS.cameraOnline = True
                    ConfigGS.visLogInfo("相机在线")
                #cv2.imshow("self.img_color", self.img_color)
                #cv2.waitKey(1)
                #time.sleep(0.01)
                #print("cv2.imshow('self.img_color', self.img_color)")

            except OSError:
                ConfigGS.visLogInfo("相机取帧OSError")
                if self.useBag:
                    cv2.destroyAllWindows()
                    self._stopPipelineSafe()
                else:
                    self._handleDisconnect()
            except Exception as e:
                ConfigGS.visLogInfo("相机取帧异常: {}".format(str(e)))
                if self.useBag:
                    cv2.destroyAllWindows()
                    self._stopPipelineSafe()
                else:
                    self._handleDisconnect()

    def _handleDisconnect(self):
        """相机掉线处理：置离线状态并重连。"""
        ConfigGS.cameraOnline = False
        self.getimage = False
        cv2.destroyAllWindows()
        self._reconnect()

    def GetImg(self):
        time.sleep(3)
        viscount = 0
        while True:
            try:
                time.sleep(0.05)
                #print("GetImg")
                if ConfigGS.testParam['testSW']:
                    if viscount < ConfigGS.testParam['testCnt']:
                        
                        ConfigGS.realsenseMode = ConfigGS.testParam['testMode']
                        #ConfigGS.realsenseExecEnd =  False
                        ConfigGS.visualType = ConfigGS.testParam['testType']
                        ConfigGS.innerD = ConfigGS.testParam['innerD']
                        ConfigGS.outsideD = ConfigGS.testParam['outsideD']
                        ConfigGS.objectD = ConfigGS.testParam['objectD']
                        ConfigGS.spindlesHeight = ConfigGS.testParam['spindlesHeight']
                        # if ConfigGS.realsenseMode == 0x84 and ConfigGS.visualType == 0:
                        #     ConfigGS.objectD = 650
                        # elif ConfigGS.realsenseMode == 0x84 and ConfigGS.visualType == 1:
                        #     ConfigGS.objectD = 400
                        testCnt = ConfigGS.testParam['testCnt']
                    else:
                        ConfigGS.realsenseMode = 0
                """
                y = {
                    'useBag': True,
                    'testSW': True
                }
                x = {
                    'useBag': True,
                    'testSW': True,
                    'testMode': 0x82,
                    'testType': 0,
                    'saveMode':True,
                    'testCnt':100,
                    'innerD': 120,
                    'outsideD': 130,
                    'objectD': 624
                }

                result = {**x, **y}

                x = {'useBag': True, 'testSW': True, 'testMode': 0x82, 'innerD': 120,'outsideD': 130}

                """
                #ConfigGS.arucoID = 175
                #ConfigGS.arucoLength = 50
                ##纱锭直径
                #ConfigGS.diameter = 215
                ##高度
                #spindlZ = 430
                ##测试次数
                #realsenseExecEndNum = 100
                # 识别切缝0x84 boxLR 0 左 1 右  2 强制左  3强制右     0x8D  0 空左 1 空右 
                #ConfigGS.boxLR = 1
                if self.getimage:
                    if ConfigGS.testParam['testSW'] :
                        imgColorS = deepcopy(self.img_color)
                        if ConfigGS.visualType == 0:
                            minHookY = 20
                            maxHookY = 480
                            cv2.rectangle(imgColorS, (200,minHookY), (600,maxHookY), (0, 255, 0), 3)
                        else:
                            minHookY = 240
                            maxHookY = 700
                        	 
                            cv2.rectangle(imgColorS, (200,minHookY), (600,maxHookY), (0, 255, 0), 3)
                            
                            
                            
                        cv2.circle(imgColorS,(640,360),1,(255,0,0),2)
                        cv2.imshow("self.img_color", imgColorS)
                        cv2.waitKey(1)
                    else:
                        cv2.imshow("self.img_color", self.img_color)
                        cv2.waitKey(1)
                if ConfigGS.realsenseExecEnd ==  False and self.getimage:   
                    if ConfigGS.realsenseMode !=0:
                        Img_depth = deepcopy(self.img_depth)
                        Img_color = deepcopy(self.img_color)
                        if ConfigGS.testParam['testSW']:
                            print(f"----------------------------------------------------------------------------------------------------------------------")
                            print(f"----------------------------------------------------------------------------------------------------------------------")
                            print(f"第{viscount + 1}次测试，总次数：{ConfigGS.testParam['testCnt']}次------------------------------------------------------------------")
                            print(f"----------------------------------------------------------------------------------------------------------------------")
                            print(f"----------------------------------------------------------------------------------------------------------------------")

                    if ConfigGS.realsenseMode == 0x10 and ConfigGS.testParam['testSW']:
                        viscount+=1
                        imgSave = deepcopy(self.img_color)
                        saveTime = time.strftime('_%Y_%m_%d_%H_%M_%S')
                        saveName = str(0x10) + "_" + str(viscount) + "_"  + saveTime

                        folderPath = os.path.join(VIS_IMAGE_ROOT, datetime.datetime.now().strftime("%Y%m%d"))
                        if not os.path.exists(folderPath):
                            os.makedirs(folderPath)
                        filePath = os.path.join(folderPath, saveName + ".jpg")
                        cv2.imwrite(filePath, imgSave)
                        time.sleep(0.5)
                        
                    #0x83-0/1 识别上下挂钩
                    if ConfigGS.realsenseMode == 0x83 :
                        ConfigGS.FailNum = 0
                        ConfigGS.msgGrabList = []
                        ConfigGS.msgCodeList = []
                        ConfigGS.msgUpperHookList = []
                        ConfigGS.msgLocationList = []
                        ConfigGS.msgBottomHookList = []
                        startTime = time.time()
                        viscount+=1
                        count = 0
                        inPlaceCount = 0
                        ConfigGS.visLogInfo(f"0x83-开始识别挂钩 visualType={ConfigGS.visualType}(0上挂钩/1下挂钩) 物距={ConfigGS.objectD}")
                        imgSave = deepcopy(self.img_color)
                        upperMode = ConfigGS.testParam.get('upperHookMode', 'depth') if ConfigGS.visualType == 0 else 'legacy'
                        # Unknown modes must not silently select the legacy algorithm.
                        if upperMode not in ('legacy', 'shadow', 'depth'):
                            raise ValueError('invalid upperHookMode: ' + str(upperMode))
                        upper = ConfigGS.visualType == 0
                        points, snapshot, hookDiagnostic = self._collectHooks(upper, upperMode)
                        count = hookDiagnostic['accepted_frames']
                        inPlaceCount = hookDiagnostic['in_place_frames']
                        if snapshot is not None:
                            Img_depth = snapshot['depth']
                            Img_color = snapshot['color'].copy()
                            imgSave = snapshot['color'].copy()
                        ConfigGS.visLogInfo(('upperHook' if upper else 'lowerHook')
                                            + ' decision ' + json.dumps(hookDiagnostic, ensure_ascii=False))
                        if points is not None:
                            posD, posE = points
                            savelist = []
                            if ConfigGS.visualType == 0:
                                ConfigGS.msgUpperHookList.append({'x': int(posD[2]*10),'y':int(posD[3]*10),'z':int(posD[4]*10)})
                                ConfigGS.msgUpperHookList.append({'x': int(posE[2]*10),'y':int(posE[3]*10),'z':int(posE[4]*10)})
                                savelist.append(ConfigGS.msgUpperHookList)

                            elif ConfigGS.visualType == 1:
                                ConfigGS.msgBottomHookList.append({'x': int(posD[2]*10),'y':int(posD[3]*10),'z':int(posD[4]*10)})
                                ConfigGS.msgBottomHookList.append({'x': int(posE[2]*10),'y':int(posE[3]*10),'z':int(posE[4]*10)})
                                savelist.append(ConfigGS.msgBottomHookList)

                            cv2.circle(Img_color,(int(posD[0]),int(posD[1])),2,(0,0,255),1)
                            cv2.circle(Img_color,(int(posE[0]),int(posE[1])),2,(0,0,255),1)
                            cv2.line(Img_color, (int(posD[0]),int(posD[1])),(int(posE[0]),int(posE[1])), (0, 255, 255), 2)
                            cv2.putText(Img_color,str(viscount), (50,50), cv2.FONT_HERSHEY_SIMPLEX, 
                                1,(0,255,125), 1, cv2.LINE_AA)
                            cv2.putText(Img_color,"x:"+str(round(int(posD[2]*10)/100, 1)), (int(posD[0]+50),int(posD[1])+25), cv2.FONT_HERSHEY_SIMPLEX, 
                                0.7,(0,255,125), 1, cv2.LINE_AA)
                            cv2.putText(Img_color,"y:"+str(round(int(posD[3]*10)/100, 1)), (int(posD[0]+50),int(posD[1])+50), cv2.FONT_HERSHEY_SIMPLEX, 
                                0.7,(0,255,125), 1, cv2.LINE_AA)
                            cv2.putText(Img_color,"z:"+str(round(int(posD[4]*10)/100, 1)), (int(posD[0]+50),int(posD[1])+75), cv2.FONT_HERSHEY_SIMPLEX, 
                                0.7,(0,255,125), 1, cv2.LINE_AA)

                            cv2.putText(Img_color,"x:"+str(round(int(posE[2]*10)/100, 1)), (int(posE[0]+50),int(posE[1])-75), cv2.FONT_HERSHEY_SIMPLEX, 
                                0.7,(0,0,255), 1, cv2.LINE_AA)
                            cv2.putText(Img_color,"y:"+str(round(int(posE[3]*10)/100, 1)), (int(posE[0]+50),int(posE[1])-50), cv2.FONT_HERSHEY_SIMPLEX, 
                                0.7,(0,0,255), 1, cv2.LINE_AA)
                            cv2.putText(Img_color,"z:"+str(round(int(posE[4]*10)/100, 1)), (int(posE[0]+50),int(posE[1])-25), cv2.FONT_HERSHEY_SIMPLEX, 
                                0.7,(0,0,255), 1, cv2.LINE_AA)
                            
                            ConfigGS.VisResult = 1
                            endTime = time.time()
                            #识别使用时间
                            useTime = endTime - startTime
                            cv2.putText(Img_color,str(useTime), (50,100), cv2.FONT_HERSHEY_SIMPLEX,
                                1,(0,255,125), 1, cv2.LINE_AA)
                            print(f'============usetime = {useTime}')
                            cv2.imshow("Img_color", Img_color)
                            cv2.waitKey(1)
                            ConfigGS.visLogInfo(f"0x83-识别成功 D=({round(posD[2],1)},{round(posD[3],1)},{round(posD[4],1)}) E=({round(posE[2],1)},{round(posE[3],1)},{round(posE[4],1)}) 耗时={round(useTime,3)}s")
                            self.saveCsv(Img_color,imgSave,savelist,"D435","0X83",1,viscount,startTime,Img_depth,hookDiagnostic)
                        else:
                            if inPlaceCount >= 3:
                                ConfigGS.FailNum = 2
                                ConfigGS.visLogInfo(f"0x83-识别失败:inPlace异常 inPlaceCount={inPlaceCount}")
                                print("============================error,inplace=====================================")
                            else:
                                ConfigGS.FailNum = 1
                                ConfigGS.visLogInfo(
                                    f"0x83-识别失败 reason={hookDiagnostic['result']['reason']} "
                                    f"count={count} failures={hookDiagnostic['failure_counts']}")
                                print("=============================error=====================================")
                            endTime = time.time()
                            #识别使用时间
                            useTime = endTime - startTime
                            print(f'============usetime = {useTime}')
                            cv2.putText(Img_color,str(useTime), (50,100), cv2.FONT_HERSHEY_SIMPLEX, 
                                1,(255,0,125), 1, cv2.LINE_AA)
                            cv2.putText(Img_color,str(viscount), (50,50), cv2.FONT_HERSHEY_SIMPLEX, 
                                1,(255,0,125), 1, cv2.LINE_AA)
                            cv2.imshow("Img_color", Img_color)
                            cv2.waitKey(1)
                            savelist = [0]
                            self.saveCsv(Img_color,imgSave,savelist,"D435","0X83",0,viscount,startTime,Img_depth,hookDiagnostic)
                            ConfigGS.VisResult = 1
                            


                    #0x84-0 识别全局纱锭坐标
                    if ConfigGS.realsenseMode == 0x84 and ConfigGS.visualType == 0:
                        startTime = time.time()
                        ConfigGS.FailNum = 0
                        viscount+=1
                        ConfigGS.msgGrabList = []
                        #直径参数
                        #ConfigGS.diameter = 190
                        getSpindleN = 0
                        getSpindleT = 0
                        maxAllSpindlePos = []
                        AllSpindlePosT = [0]*20
                        AllSpindlePosList = [0]*20
                        ConfigGS.visLogInfo(f"0x84-0-开始全局纱锭识别 外径={ConfigGS.outsideD} 内径={ConfigGS.innerD} 物距={ConfigGS.objectD}")
                        for i in range(0,6):
                            time.sleep(0.1)
                            Img_depth = deepcopy(self.img_depth)
                            Img_color = deepcopy(self.img_color)
                            if self.useBag:
                                Img_color = cv2.cvtColor(Img_color, cv2.COLOR_BGR2RGB)
                            print("getAllSpindlePostion")
                            ret,allSpindlePos = self.getAllSpindlePostion(Img_depth, Img_color,ConfigGS.outsideD, ConfigGS.innerD,ConfigGS.objectD)
                            print("getAllSpindlePostion-")
                            if ret:
                                getSpindleT += 1
                                getN = len(allSpindlePos)
                                AllSpindlePosT[getN] += 1
                                AllSpindlePosList[getN] = allSpindlePos
                                # if getSpindleN < len(allSpindlePos):
                                #     getSpindleN = len(allSpindlePos)
                                #     maxAllSpindlePos = allSpindlePos
                                # if getSpindleT >= 4 and i >= 6:
                                #     break
                        for i in range(20):
                            if AllSpindlePosT[i] >= 2:
                                maxAllSpindlePos = AllSpindlePosList[i]

                                # if getSpindleN == len(allSpindlePos):
                                #     getSpindleT += 1
                                # else:
                                #     getSpindleN = len(allSpindlePos)
                                #     getSpindleT = 1
                                # if getSpindleT >= 2 and i >= 5:
                                #     break

                        imgSave = deepcopy(self.img_color)
                        #投票汇总：统计各检测数量出现次数
                        voteSummary = {n: AllSpindlePosT[n] for n in range(20) if AllSpindlePosT[n] > 0}
                        ConfigGS.visLogInfo(f"0x84-0-投票汇总 有效帧={getSpindleT} 各数量分布={voteSummary}")
                        if len(maxAllSpindlePos) != 0:
                            spindleCnt = 0
                            for (x,y,r,_) in maxAllSpindlePos:
                                spindleCnt += 1
                                dP = rs.rs2_deproject_pixel_to_point(self.depth_intrin, [int(x),int(y)], ConfigGS.objectD)
                                spindlePosResult = {'x':int(dP[0]*10),'y':int(dP[1]*10),'z': int(ConfigGS.objectD*10)}
                                ConfigGS.msgGrabList.append(spindlePosResult)
                                cv2.circle(Img_color,(int(x),int(y)),1,(255,255,0),1)
                                
                                cv2.putText(Img_color,str(spindleCnt), (int(x),int(y-95)), cv2.FONT_HERSHEY_SIMPLEX, 
                                    0.7,(255,255,0), 1, cv2.LINE_AA)
                                cv2.putText(Img_color,"x:"+str(round(int(int(dP[0])*10)/100, 1)), (int(x),int(y-75)), cv2.FONT_HERSHEY_SIMPLEX, 
                                    0.7,(255,255,0), 1, cv2.LINE_AA)
                                cv2.putText(Img_color,"y:"+str(round(int(int(dP[1])*10)/100, 1)), (int(x),int(y-50)), cv2.FONT_HERSHEY_SIMPLEX, 
                                    0.7,(255,255,0), 1, cv2.LINE_AA)
                                cv2.putText(Img_color,"z:"+str(round(int(ConfigGS.objectD*10)/100, 1)), (int(x),int(y-25)), cv2.FONT_HERSHEY_SIMPLEX, 
                                    0.7,(255,255,0), 1, cv2.LINE_AA)
                            cv2.putText(Img_color,str(viscount), (50,50), cv2.FONT_HERSHEY_SIMPLEX, 
                                1,(255,255,0), 1, cv2.LINE_AA)
                            useTime = time.time() - startTime
                            cv2.putText(Img_color,str(useTime), (50,100), cv2.FONT_HERSHEY_SIMPLEX, 
                                1,(255,255,0), 1, cv2.LINE_AA)
                            ConfigGS.spindlesCnt = spindleCnt
                            ConfigGS.VisResult = 1
                            print(ConfigGS.msgGrabList)
                            ConfigGS.visLogInfo(f"0x84-0-识别成功 纱锭数={spindleCnt} 耗时={round(useTime,3)}s")
                            if spindleCnt != 6:
                                cv2.waitKey(1)
                        else:
                            ConfigGS.VisResult = 0
                            ConfigGS.result = 0
                            ConfigGS.spindlesCnt = 0
                            ConfigGS.FailNum = 0
                            ConfigGS.realsenseExecEnd = True
                            ConfigGS.visLogInfo("0x84-0-识别失败:无有效纱锭(投票<2)")

                        cv2.imshow("Circle Detection", Img_color)
                        cv2.waitKey(1)
                        self.saveCsv(Img_color,imgSave,ConfigGS.msgGrabList,"D435","0X84-0",ConfigGS.VisResult,viscount,startTime,Img_depth)
                        #saveName = "0x84"
                        #cv2.imwrite("./image_error/" + saveName + ".jpg", imgSave)
                    #0x84-1 识别单个纱锭坐标
                    if ConfigGS.realsenseMode == 0x84 and ConfigGS.visualType == 1:
                        print("0x84 - 1")
                        viscount+=1
                        startTime = time.time()
                        ConfigGS.FailNum = 0
                        ConfigGS.visLogInfo(f"0x84-1-开始单个纱锭识别 外径={ConfigGS.outsideD} 内径={ConfigGS.innerD} 物距={ConfigGS.objectD}")
                        #直径参数
                        #ConfigGS.diameter = 190
                        ConfigGS.result = 0
                        ConfigGS.msgGrabList = []
                        cirs = []
                        minCirs = []
                        for i in range (0,15):
                            time.sleep(0.08)
                            Img_depth = deepcopy(self.img_depth)
                            Img_color = deepcopy(self.img_color)
                            if self.useBag:
                                Img_color = cv2.cvtColor(Img_color, cv2.COLOR_BGR2RGB)
                                #(Img_depth, Img_color,ConfigGS.outsideD, ConfigGS.innerD,ConfigGS.objectD)
                                #(self,img_depth ,img_color,diameter,innerD,deptH = 400 ,midD = 65):
                            radius,res2,data,data2 = self.getSingleSpindlePostion(Img_depth ,Img_color,ConfigGS.outsideD, ConfigGS.innerD,deptH = ConfigGS.objectD )#
                            if ConfigGS.VisResult== 1:
                                cirs.append(data)
                                minCirs.append(data2)
                                if len(cirs) >= 6:
                                    break
                        cirs2 = []
                        imgSave = deepcopy(self.img_color)
                        if len(cirs)>4:
                            minSum = 100000
                            maxSum = 0
                            maxcir = cirs[0]
                        # 将列表的每一列分别存入三个新列表
                            cirsX = [row[0] for row in cirs]
                            cirsY = [row[1] for row in cirs]
                            cirsR = [row[2] for row in cirs]
                            _,cirX = findMostConcentratedValue(cirsX)
                            _,cirY = findMostConcentratedValue(cirsY)
                            _,cirR = findMostConcentratedValue(cirsR)
                        
                            minCirsX = [row[0] for row in minCirs]
                            minCirsY = [row[1] for row in minCirs]
                            minCirsR = [row[2] for row in minCirs]
                            minCirsZ = [row[3] for row in minCirs]
                            _,minCirX = findMostConcentratedValue(minCirsX)
                            _,minCirY = findMostConcentratedValue(minCirsY)
                            _,minCirR = findMostConcentratedValue(minCirsR)
                            _,minCirZ = findMostConcentratedValue(minCirsZ)

                            mincir = [int(cirX),int(cirY),int(cirR)]
                            mincir2 = [int(minCirX),int(minCirY),int(minCirR)]
                            dP = rs.rs2_deproject_pixel_to_point(self.depth_intrin, [int(cirX),int(cirY)], ConfigGS.objectD)
                            min_dP = rs.rs2_deproject_pixel_to_point(self.depth_intrin, [int(minCirX),int(minCirY)], ConfigGS.objectD)
                            pos_z = int(minCirZ)
                            pos_x = int(min_dP[0])
                            pos_y = int(min_dP[1])

                            #ConfigGS.circle={'x':pos_x,'y':pos_y,'z': pos_z}
                            spindlePosResult = {'x':int(pos_x*10),'y':int(pos_y*10),'z': int(pos_z*10)}
                            ConfigGS.msgGrabList.append(spindlePosResult)
                            cv2.circle(Img_color,(mincir[0],mincir[1]),mincir[2],(255,0,0),1)
                            cv2.circle(Img_color,(mincir[0],mincir[1]),2,(255,0,255),5)
                            cv2.rectangle(Img_color,(mincir[0]-mincir[2],mincir[1]-mincir[2]),(mincir[0]+mincir[2],mincir[1]+mincir[2]),(255,255,0),5)

                            cv2.circle(Img_color,(mincir2[0],mincir2[1]),mincir2[2],(125,0,0),1)
                            cv2.circle(Img_color,(mincir2[0],mincir2[1]),2,(125,0,125),5)
                            cv2.rectangle(Img_color,(mincir2[0]-mincir2[2],mincir2[1]-mincir2[2]),(mincir2[0]+mincir2[2],mincir2[1]+mincir2[2]),(125,125,0),5)
                            #cv2.imshow('res2', res2)
                            cv2.circle(Img_color,(int(cirX),int(cirY)),1,(255,0,0),1)
                        
                            cv2.putText(Img_color,"x1:"+str(round(int(int(dP[0])*10)/100, 1))+"x2:"+str(round(int(int(min_dP[0])*10)/100, 1)), (int(cirX),int(cirY-75)), cv2.FONT_HERSHEY_SIMPLEX, 
                                0.7,(255,0,0), 1, cv2.LINE_AA)
                            cv2.putText(Img_color,"y1:"+str(round(int(int(dP[1])*10)/100, 1))+"y2:"+str(round(int(int(min_dP[1])*10)/100, 1)), (int(cirX),int(cirY-50)), cv2.FONT_HERSHEY_SIMPLEX, 
                                0.7,(255,0,0), 1, cv2.LINE_AA)
                            cv2.putText(Img_color,"z1:"+str(round(int(pos_z*10)/100, 1))+"z2:"+str(round(int(pos_z*10)/100, 1)), (int(cirX),int(cirY-25)), cv2.FONT_HERSHEY_SIMPLEX, 
                                0.7,(255,0,0), 1, cv2.LINE_AA)

                            cv2.putText(Img_color,str(viscount), (50,50), cv2.FONT_HERSHEY_SIMPLEX, 
                                1,(255,255,0), 1, cv2.LINE_AA)
                            useTime = time.time() - startTime
                            cv2.putText(Img_color,str(useTime), (50,100), cv2.FONT_HERSHEY_SIMPLEX, 
                                1,(255,255,0), 1, cv2.LINE_AA)
                            cv2.imshow("0X84-1_Img_color", Img_color)
                            cv2.waitKey(1)
                            now = datetime.datetime.now()
                            ConfigGS.result = 1
                            ConfigGS.VisResult = 1
                            ConfigGS.spindlesCnt = 1
                            dates = []
                            dates.append(np.array([pos_x,pos_y, pos_z]))
                            i = 0
                            self.saveCsv(Img_color,imgSave,ConfigGS.msgGrabList,"D435","0X84-1",1,viscount,startTime,Img_depth)
                            ConfigGS.visLogInfo(f"0x84-1-识别成功 有效样本={len(cirs)} 坐标=({pos_x},{pos_y},{pos_z}) 耗时={round(useTime,3)}s")
                            #self.saveCsv(Img_color,dates,"D435","0X86",ConfigGS.result,viscount,startTime)
                            saveName = "0x86"
                            #cv2.imwrite("./image_error/" + saveName + ".jpg", imgSave)
                        else:
                            ConfigGS.visLogInfo(f"0x84-1-识别失败:有效样本不足 cirs={len(cirs)}(需>4)")
                            dates = []
                            #dates.append(np.array([pos_x,pos_y, pos_z]))
                            i = 0
                            self.saveCsv(Img_color,imgSave,ConfigGS.msgGrabList,"D435","0X84-1",0,viscount,startTime,Img_depth)
                            #self.saveCsv(Img_color,dates,"D435","0X86",ConfigGS.result,viscount,startTime)
                            ConfigGS.result = 0    
                            ConfigGS.VisResult = 0
                            ConfigGS.result = 0
                            ConfigGS.FailNum = 1
                            ConfigGS.realsenseExecEnd = True
                    #0x8E 识别二维码 粗定位
                    if ConfigGS.realsenseMode == 0x82:
                        ConfigGS.FailNum = 0
                        ConfigGS.msgGrabList = []
                        ConfigGS.msgCodeList = []
                        ConfigGS.msgUpperHookList = []
                        ConfigGS.msgLocationList = []
                        ConfigGS.msgBottomHookList = []
                        try:
                            startTime = time.time()
                            viscount+=1
                            count = 0
                            poss = []
                            ConfigGS.visLogInfo(f"0x82-开始ArUco粗定位 arucoID={ConfigGS.arucoID} 边长={ConfigGS.arucoLength}mm")
                            ConfigGS.arucoLength = 40
                            ConfigGS.arucoID = [1,35]
                            aruco_id = []
                            aruco_id_len = len(ConfigGS.arucoID)
                            imgSave = deepcopy(self.img_color)
                            for i in range (0,5):
                                Img_depth = deepcopy(self.img_depth)
                                Img_color = deepcopy(self.img_color)
                                pos = self.getArucoPos(Img_color,Img_depth,self.intr_matrix,self.intr_coeffs,arucoLength = 0.001 * ConfigGS.arucoLength,arucoID = ConfigGS.arucoID)#,121])
                                if pos is None:
                                    continue
                                if ConfigGS.VisResult == 1:
                                    count = count+1
                                    poss.append(pos)
                                    if len(pos) == 2:
                                        aruco_id = [pos[0][4],pos[1][4]]
                            pos = np.zeros((aruco_id_len,5),np.float64)
                            if count != 0:
                                for i in range (0,count):
                                    pos += np.array(poss[i])*(1/count)
                                ConfigGS.circles = []
                                dates = []
                                for pt in pos:
                                    Point = self.pixelToPoint( pt[0], pt[1], pt[2])
                                    pos_x = Point[0]
                                    pos_y = Point[1]
                                    pos_z = Point[2]
                                    dates.append(np.array([pos_x,pos_y,pos_z]))
                                    cv2.putText(Img_color,"x:"+str(round(int(pos_x*10)/100, 1)), (int(pt[0]),int(pt[1])-75), cv2.FONT_HERSHEY_SIMPLEX, 
                                        0.7,(255,0,0), 1, cv2.LINE_AA)
                                    cv2.putText(Img_color,"y:"+str(round(int(pos_y*10)/100, 1)), (int(pt[0]),int(pt[1])-50), cv2.FONT_HERSHEY_SIMPLEX, 
                                        0.7,(255,0,0), 1, cv2.LINE_AA)
                                    cv2.putText(Img_color,"z:"+str(round(int(pos_z*10)/100, 1)), (int(pt[0]),int(pt[1])-25), cv2.FONT_HERSHEY_SIMPLEX, 
                                        0.7,(255,0,0), 1, cv2.LINE_AA)

                                if len(pos) == 2:
                                    dLR = calculateDistance3d(dates[0][0],dates[0][1],dates[0][2],dates[1][0],dates[1][1],dates[1][2])
                                    A = np.array(dates[0])
                                    B = np.array(dates[1])
                                    C = np.array([dates[0][0],dates[0][1]-100,dates[0][2]])
                                    zVector,yVector = findYZVector(A, B, C)
                                    #zVector = -zVector
                                    #yVector = -yVector
                                    AB = B - A
                                    d = ConfigGS.testParam['dA'] + 4.5
                                    D = A + d * (AB / np.linalg.norm(AB))
                                    xVector = (AB / np.linalg.norm(AB))
                                    yAdd = -42
                                    zAdd = 45
                                    E = D+(42 + yAdd) * yVector + (-45 + zAdd) * zVector
                                    pt = rs.rs2_project_point_to_pixel(self.depth_intrin,[E[0],E[1],E[2]])
                                    #cv2.circle(Img_color,(int(pt[0]),int(pt[1])),2,(0,255,255),1)
                                    xAdd = 0
                                    Img_color,midHookPt = self.drawHooksPt(Img_color,D,xAdd,yAdd,zAdd,xVector,yVector,zVector)
                                    Img_color,leftHookPt = self.drawHooksPt(Img_color,D,xAdd - ConfigGS.testParam['dC'],yAdd,zAdd,xVector,yVector,zVector)
                                    Img_color,rightHookPt = self.drawHooksPt(Img_color,D,xAdd + ConfigGS.testParam['dB'],yAdd-10,zAdd,xVector,yVector,zVector)
                                    ConfigGS.msgCodeList.append({'x': int(A[0]*10),'y':int(A[1]*10),'z':int(A[2]*10),'id':aruco_id[0]})
                                    ConfigGS.msgCodeList.append({'x': int(B[0]*10),'y':int(B[1]*10),'z':int(B[2]*10),'id':aruco_id[1]})
                                    
                                    ConfigGS.msgUpperHookList.append({'x': int(leftHookPt[4][0]*10),'y':int(leftHookPt[4][1]*10),'z':int(leftHookPt[4][2]*10)})
                                    ConfigGS.msgUpperHookList.append({'x': int(leftHookPt[5][0]*10),'y':int(leftHookPt[5][1]*10),'z':int(leftHookPt[5][2]*10)})
                                    ConfigGS.msgUpperHookList.append({'x': int(midHookPt[4][0]*10),'y':int(midHookPt[4][1]*10),'z':int(midHookPt[4][2]*10)})
                                    ConfigGS.msgUpperHookList.append({'x': int(midHookPt[5][0]*10),'y':int(midHookPt[5][1]*10),'z':int(midHookPt[5][2]*10)})
                                    ConfigGS.msgUpperHookList.append({'x': int(rightHookPt[4][0]*10),'y':int(rightHookPt[4][1]*10),'z':int(rightHookPt[4][2]*10)})
                                    ConfigGS.msgUpperHookList.append({'x': int(rightHookPt[5][0]*10),'y':int(rightHookPt[5][1]*10),'z':int(rightHookPt[5][2]*10)})
                                    
                                    ConfigGS.msgBottomHookList.append({'x': int(leftHookPt[6][0]*10),'y':int(leftHookPt[6][1]*10),'z':int(leftHookPt[6][2]*10)})
                                    ConfigGS.msgBottomHookList.append({'x': int(leftHookPt[7][0]*10),'y':int(leftHookPt[7][1]*10),'z':int(leftHookPt[7][2]*10)})
                                    ConfigGS.msgBottomHookList.append({'x': int(midHookPt[6][0]*10),'y':int(midHookPt[6][1]*10),'z':int(midHookPt[6][2]*10)})
                                    ConfigGS.msgBottomHookList.append({'x': int(midHookPt[7][0]*10),'y':int(midHookPt[7][1]*10),'z':int(midHookPt[7][2]*10)})
                                    ConfigGS.msgBottomHookList.append({'x': int(rightHookPt[6][0]*10),'y':int(rightHookPt[6][1]*10),'z':int(rightHookPt[6][2]*10)})
                                    ConfigGS.msgBottomHookList.append({'x': int(rightHookPt[7][0]*10),'y':int(rightHookPt[7][1]*10),'z':int(rightHookPt[7][2]*10)})
                                    print(ConfigGS.msgCodeList)
                                    print(ConfigGS.msgUpperHookList)
                                    print(ConfigGS.msgBottomHookList)
                                    ConfigGS.VisResult = 1
                                else:
                                    ConfigGS.VisResult = 1
                                    ConfigGS.FailNum = 1
                                print("dLR")
                                print(dLR)
                                ConfigGS.visLogInfo(f"0x82-识别完成 码距dLR={round(dLR,1)} 有效帧={count} 码数={len(pos)} FailNum={ConfigGS.FailNum}")
                                cv2.imshow("Img_color2", Img_color)
                                print("Img_color2")
                                cv2.waitKey(1)
                                savelist = []
                                savelist.append(ConfigGS.msgCodeList)
                                savelist.append(ConfigGS.msgUpperHookList)
                                savelist.append(ConfigGS.msgBottomHookList)
                                self.saveCsv(Img_color,imgSave,savelist,"D435","0X82",1,viscount,startTime,Img_depth)
                                #saveName = "0x8E"
                                #cv2.imwrite("./image_error/" + saveName + ".jpg", imgSave)
                            else:
                                savelist = [0]
                                self.saveCsv(Img_color,imgSave,savelist,"D435","0X82",1,viscount,startTime,Img_depth)
                                ConfigGS.VisResult = 1
                                ConfigGS.FailNum = 1
                                ConfigGS.visLogInfo("0x82-识别失败:未检测到二维码(no-ID)")
                                print("no-ID")
                        except Exception as e:
                            ConfigGS.visLogInfo("0x82-异常:" + str(e.args))
                            print("0x82 Error:" + str(e.args))
                            print("识别二维码失败")
                            ConfigGS.VisResult = 1
                            ConfigGS.FailNum = 2

                    if ConfigGS.realsenseMode == 0x87:
                        
                        ConfigGS.FailNum = 0
                        ConfigGS.msgCodeList = []
                        try:
                            startTime = time.time()
                            id_coordinates = defaultdict(list)
                            viscount+=1
                            count = 0
                            poss = []
                            codeLists = []
                            ConfigGS.visLogInfo(f"0x87-开始全部ArUco识别 边长={ConfigGS.arucoLength}mm")
                            ConfigGS.arucoLength = 40
                            aruco_id = []
                            imgSave = deepcopy(self.img_color)
                            for i in range (0,5):
                                Img_depth = deepcopy(self.img_depth)
                                Img_color = deepcopy(self.img_color)
                                pos = self.getAllArucoPos(Img_color,Img_depth,self.intr_matrix,self.intr_coeffs,arucoLength = 0.001 * ConfigGS.arucoLength)#,121])
                                if pos is None:
                                    continue
                                if len(pos) >= 1:
                                    codeLists.append(pos)
                                    count = count+1
                                    
                            #pos = np.zeros((aruco_id_len,5),np.float64)
                            if count != 0:
                                for codeList in codeLists:
                                    for code in codeList:
                                        x, y, z, _, id = code
                                        #id, x, y, z = code
                                        id_coordinates[id].append((x, y, z))

                                # 计算相同ID的坐标的平均值
                                for id, coordinates_list in id_coordinates.items():
                                    avg_x = int(sum(coord[0] for coord in coordinates_list) / len(coordinates_list))
                                    avg_y = int(sum(coord[1] for coord in coordinates_list) / len(coordinates_list))
                                    avg_z = int(sum(coord[2] for coord in coordinates_list) / len(coordinates_list))
                                    poss.append([avg_x,avg_y,avg_z,int(id)])
                                ConfigGS.circles = []
                                dates = []
                                poss.sort(key=lambda x: x[0])
                                for pt in poss:
                                    Point = self.pixelToPoint( pt[0], pt[1], pt[2])
                                    pos_x = Point[0]
                                    pos_y = Point[1]
                                    pos_z = Point[2]
                                    dates.append(np.array([pos_x,pos_y,pos_z]))
                                    cv2.putText(Img_color,"id:"+str(pt[3]), (int(pt[0]),int(pt[1])-100), cv2.FONT_HERSHEY_SIMPLEX, 
                                        0.7,(255,0,0), 1, cv2.LINE_AA)
                                    cv2.putText(Img_color,"x:"+str(round(int(pos_x*10)/100, 1)), (int(pt[0]),int(pt[1])-75), cv2.FONT_HERSHEY_SIMPLEX, 
                                        0.7,(255,0,0), 1, cv2.LINE_AA)
                                    cv2.putText(Img_color,"y:"+str(round(int(pos_y*10)/100, 1)), (int(pt[0]),int(pt[1])-50), cv2.FONT_HERSHEY_SIMPLEX, 
                                        0.7,(255,0,0), 1, cv2.LINE_AA)
                                    cv2.putText(Img_color,"z:"+str(round(int(pos_z*10)/100, 1)), (int(pt[0]),int(pt[1])-25), cv2.FONT_HERSHEY_SIMPLEX, 
                                        0.7,(255,0,0), 1, cv2.LINE_AA)
                                    ConfigGS.msgCodeList.append({'x': int(pos_x*10),'y':int(pos_y*10),'z':int(pos_z*10),'id':pt[3]})

                                print(ConfigGS.msgCodeList)
                                ConfigGS.VisResult = 1
                                ConfigGS.visLogInfo(f"0x87-识别成功 码数={len(poss)} 有效帧={count} 耗时={round(time.time()-startTime,3)}s")
                                cv2.imshow("Img_color2", Img_color)
                                print("Img_color2")
                                cv2.waitKey(1)
                                savelist = []
                                savelist.append(ConfigGS.msgCodeList)
                                self.saveCsv(Img_color,imgSave,savelist,"D435","0X87",1,viscount,startTime,Img_depth)
                                #saveName = "0x8E"
                                #cv2.imwrite("./image_error/" + saveName + ".jpg", imgSave)
                            else:
                                savelist = [0]
                                self.saveCsv(Img_color,imgSave,savelist,"D435","0X87",1,viscount,startTime,Img_depth)
                                ConfigGS.VisResult = 1
                                ConfigGS.FailNum = 1
                                ConfigGS.visLogInfo("0x87-识别失败:未检测到二维码(no-ID)")
                                print("no-ID")
                        except Exception as e:
                            ConfigGS.visLogInfo("0x87-异常:" + str(e.args))
                            print("0x87 Error:" + str(e.args))
                            print("识别二维码失败")
                            ConfigGS.VisResult = 1
                            ConfigGS.FailNum = 2
                    if ConfigGS.realsenseMode == 0x85:
                        print("0x85")
                        viscount+=1
                        startTime = time.time()
                        ConfigGS.FailNum = 0
                        #直径参数
                        #ConfigGS.diameter = 190
                        ConfigGS.result = 0
                        ConfigGS.msgGrabList = []
                        cirs = []
                        minCirs = []
                        cirsZ = []
                        ConfigGS.visLogInfo(f"0x85-开始单纱锭+到位识别 外径={ConfigGS.outsideD} 内径={ConfigGS.innerD} 物距={ConfigGS.objectD} 纱锭高={ConfigGS.spindlesHeight}")
                        for i in range (0,15):
                            time.sleep(0.08)
                            Img_depth = deepcopy(self.img_depth)
                            Img_color = deepcopy(self.img_color)
                            imgh = self.img_depth.shape[0]
                            imgw = self.img_depth.shape[1]
                            getRegionalZ,zlen = self.regionalDepthGet(Img_depth, [[int(imgw * 0.30),int(imgh * 0.40)],[int(imgw * 0.70),int(imgh * 0.78)]], [ConfigGS.objectD - 100, ConfigGS.objectD + 100])
                            print(f'----------------------getRegionalZ = {getRegionalZ} objectD = {ConfigGS.objectD}')
                            ConfigGS.visLogInfo("0x85-getRegionalZ " + str(getRegionalZ) + " objectD=" + str(ConfigGS.objectD))
                            if self.useBag:
                                Img_color = cv2.cvtColor(Img_color, cv2.COLOR_BGR2RGB)
                                #(Img_depth, Img_color,ConfigGS.outsideD, ConfigGS.innerD,ConfigGS.objectD)
                                #(self,img_depth ,img_color,diameter,innerD,deptH = 400 ,midD = 65):
                            radius,res2,data,data2 = self.getSingleSpindlePostion0x85(Img_depth ,Img_color,ConfigGS.outsideD, ConfigGS.innerD,deptH = ConfigGS.objectD )#
                            if ConfigGS.VisResult== 1:
                                Tinplace = self.tubeInplace(Img_depth ,Img_color,data,ConfigGS.spindlesHeight,ConfigGS.objectD)
                                if Tinplace:
                                    cx,cy,cr = data
                                    px2cm = int(cr * 2 / ConfigGS.innerD * 2)
                                    getZ = self.twoRegionalDepthGet(Img_depth, [cx-cr,cy], [cx+cr,cy], px2cm, [ConfigGS.objectD - 50, ConfigGS.objectD + 80])
                                    ConfigGS.visLogInfo("0x85-twoRegionalDepthGet Z=" + str(getZ) + " px2cm=" + str(px2cm) + " objectD=" + str(ConfigGS.objectD))
                                                                        
                                    if getZ is not None:
                                        cirsZ.append(getZ)
                                        cirs.append(data)
                                        minCirs.append(data2)
                                if len(cirs) >= 4:
                                    break
                        cirs2 = []
                        imgSave = deepcopy(self.img_color)
                        if len(cirs)>=4:
                            minSum = 100000
                            maxSum = 0
                            maxcir = cirs[0]
                        # 将列表的每一列分别存入三个新列表
                            cirsX = [row[0] for row in cirs]
                            cirsY = [row[1] for row in cirs]
                            cirsR = [row[2] for row in cirs]
                            _,cirX = findMostConcentratedValue(cirsX)
                            _,cirY = findMostConcentratedValue(cirsY)
                            _,cirR = findMostConcentratedValue(cirsR)
                            _,cirZ = findMostConcentratedValue(cirsZ)
                            print(f'cirz = {cirZ} objectD = {ConfigGS.objectD}')
                            if abs(cirZ - ConfigGS.objectD) >= 50:                                
                                cirZ = ConfigGS.objectD
                            minCirsX = [row[0] for row in minCirs]
                            minCirsY = [row[1] for row in minCirs]
                            minCirsR = [row[2] for row in minCirs]
                            _,minCirX = findMostConcentratedValue(minCirsX)
                            _,minCirY = findMostConcentratedValue(minCirsY)
                            _,minCirR = findMostConcentratedValue(minCirsR)

                            mincir = [int(cirX),int(cirY),int(cirR)]
                            mincir2 = [int(minCirX),int(minCirY),int(minCirR)]
                            dP = rs.rs2_deproject_pixel_to_point(self.depth_intrin, [int(cirX),int(cirY)], int(cirZ))
                            min_dP = rs.rs2_deproject_pixel_to_point(self.depth_intrin, [int(minCirX),int(minCirY)], int(cirZ))
                            pos_z = int(cirZ)
                            pos_x = int(min_dP[0])
                            pos_y = int(min_dP[1])

                            #ConfigGS.circle={'x':pos_x,'y':pos_y,'z': pos_z}
                            spindlePosResult = {'x':int(pos_x*10),'y':int(pos_y*10),'z': int(int(cirZ)*10)}
                            ConfigGS.msgGrabList.append(spindlePosResult)
                            cv2.circle(Img_color,(mincir[0],mincir[1]),mincir[2],(255,0,0),1)
                            cv2.circle(Img_color,(mincir[0],mincir[1]),2,(255,0,255),5)
                            cv2.rectangle(Img_color,(mincir[0]-mincir[2],mincir[1]-mincir[2]),(mincir[0]+mincir[2],mincir[1]+mincir[2]),(255,255,0),5)

                            cv2.circle(Img_color,(mincir2[0],mincir2[1]),mincir2[2],(125,0,0),1)
                            cv2.circle(Img_color,(mincir2[0],mincir2[1]),2,(125,0,125),5)
                            cv2.rectangle(Img_color,(mincir2[0]-mincir2[2],mincir2[1]-mincir2[2]),(mincir2[0]+mincir2[2],mincir2[1]+mincir2[2]),(125,125,0),5)
                            #cv2.imshow('res2', res2)
                            cv2.circle(Img_color,(int(cirX),int(cirY)),1,(255,0,0),1)
                        
                            cv2.putText(Img_color,"x1:"+str(round(int(int(dP[0])*10)/100, 1))+"x2:"+str(round(int(int(min_dP[0])*10)/100, 1)), (int(cirX),int(cirY-75)), cv2.FONT_HERSHEY_SIMPLEX, 
                                0.7,(255,0,0), 1, cv2.LINE_AA)
                            cv2.putText(Img_color,"y1:"+str(round(int(int(dP[1])*10)/100, 1))+"y2:"+str(round(int(int(min_dP[1])*10)/100, 1)), (int(cirX),int(cirY-50)), cv2.FONT_HERSHEY_SIMPLEX, 
                                0.7,(255,0,0), 1, cv2.LINE_AA)
                            cv2.putText(Img_color,"z1:"+str(round(int(int(cirZ)*10)/100, 1))+"z2:"+str(round(int((int(cirZ))*10)/100, 1)), (int(cirX),int(cirY-25)), cv2.FONT_HERSHEY_SIMPLEX, 
                                0.7,(255,0,0), 1, cv2.LINE_AA)
                            cv2.putText(Img_color,str(viscount), (50,50), cv2.FONT_HERSHEY_SIMPLEX, 
                                1,(0,255,125), 1, cv2.LINE_AA)
                            useTime = time.time() - startTime
                            cv2.putText(Img_color,str(useTime), (50,75), cv2.FONT_HERSHEY_SIMPLEX, 
                                1,(0,255,125), 1, cv2.LINE_AA)
                            cv2.imshow("0X84-1_Img_color", Img_color)
                            cv2.waitKey(1)
                            now = datetime.datetime.now()
                            ConfigGS.result = 1
                            ConfigGS.VisResult = 1
                            ConfigGS.spindlesCnt = 1
                            dates = []
                            dates.append(np.array([pos_x,pos_y, pos_z]))
                            i = 0
                            self.saveCsv(Img_color,imgSave,ConfigGS.msgGrabList,"D435","0X85",1,viscount,startTime,Img_depth)
                            ConfigGS.visLogInfo(f"0x85-识别成功 有效样本={len(cirs)} Z={cirZ} 坐标=({pos_x},{pos_y},{pos_z}) 耗时={round(useTime,3)}s")
                            #self.saveCsv(Img_color,dates,"D435","0X86",ConfigGS.result,viscount,startTime)
                            saveName = "0x85"
                            #cv2.imwrite("./image_error/" + saveName + ".jpg", imgSave)
                            
                        else:
                            dates = []
                            #dates.append(np.array([pos_x,pos_y, pos_z]))
                            i = 0
                            useTime = time.time() - startTime
                            imgtext = f"No spindles" 
                            cv2.putText(Img_color,imgtext, (50,75), cv2.FONT_HERSHEY_SIMPLEX, 
                                1,(0,255,125), 1, cv2.LINE_AA)
                            cv2.imshow("0X84-1_Img_color", Img_color)
                            cv2.waitKey(1)
                            self.saveCsv(Img_color,imgSave,ConfigGS.msgGrabList,"D435","0X85",0,viscount,startTime,Img_depth)
                            ConfigGS.visLogInfo(f"0x85-识别失败:有效样本不足 cirs={len(cirs)}(需>=4) 耗时={round(useTime,3)}s")
                            #self.saveCsv(Img_color,dates,"D435","0X86",ConfigGS.result,viscount,startTime)
                            ConfigGS.result = 0    
                            ConfigGS.VisResult = 0
                            ConfigGS.result = 0
                            ConfigGS.FailNum = 1
                            ConfigGS.realsenseExecEnd = True
                            print(f"no tube")

                    if ConfigGS.realsenseMode == 0x86:
                        print("0x86")
                        ConfigGS.visLogInfo(f"0x86-开始放置位置识别 外径={ConfigGS.outsideD} visualType={ConfigGS.visualType} 物距={ConfigGS.objectD}")
                        viscount+=1
                        startTime = time.time()
                        ConfigGS.FailNum = 0
                        #直径参数
                        #ConfigGS.diameter = 190
                        ConfigGS.result = 0
                        ConfigGS.Location = []
                        startTime = time.time()
                        imgSave = deepcopy(self.img_color)
                        getSpindleN = 0
                        getSpindleT = 0
                        try:
                            imgh = self.img_depth.shape[0]
                            imgw = self.img_depth.shape[1]
                            imgMask = np.zeros((imgh,imgw),np.uint8)
                            if ConfigGS.visualType == 1:
                                grid,drawPt = self.getLocationGrid(ConfigGS.outsideD, addD = 25, w = 1000, h = 570, depth = ConfigGS.objectD)
                            else:
                                #载台参数  ztcs
                                grid,drawPt = self.getLocationGrid(ConfigGS.outsideD, addD = 25, w = 720, h = 570, depth = ConfigGS.objectD)
                            
                            #print(grid)
                            print(f"leng = {len(grid)}")
                            if len(grid) > 0:
                                gridNum = len(grid)
                                rangeNum = 3
                                #startTime1 = time.time()
                                #print(f"usetime1 = {time.time() - startTime}")
                                
                                if gridNum <= 4:
                                    rangeNum = 5
                                elif gridNum <= 10:
                                    rangeNum = 4
                                elif gridNum <= 15:
                                    rangeNum = 3
                                for i in range(0,rangeNum):
                                    Img_depth = deepcopy(self.img_depth)
                                    Img_color = deepcopy(self.img_color)
                                    grid = self.getPlacementPos3D(Img_depth,Img_color,grid,ConfigGS.outsideD,ConfigGS.spindlesHeight)
                                                               
                                self.drawLocationGrid(Img_color, grid, drawPt, rangeNum)
                                cv2.putText(Img_color,str(viscount), (50,50), cv2.FONT_HERSHEY_SIMPLEX, 
                                    1,(0,255,125), 1, cv2.LINE_AA)
                                useTime = time.time() - startTime
                                cv2.putText(Img_color,str(useTime), (50,75), cv2.FONT_HERSHEY_SIMPLEX, 
                                    1,(0,255,125), 1, cv2.LINE_AA)
                                cv2.imshow("0x86",Img_color)
                                cv2.waitKey(1)
                                endTime = time.time()
                                ConfigGS.result = 1
                                ConfigGS.VisResult = 1
                                ConfigGS.realsenseExecEnd = True
                                saveData = [ConfigGS.spindlesCnt,ConfigGS.Location]
                                self.saveCsv(Img_color,imgSave,saveData,"D435","0X86",1,viscount,startTime,Img_depth)
                                ConfigGS.visLogInfo(f"0x86-识别成功 放置点数={len(ConfigGS.Location)} 耗时={round(useTime,3)}s")
                            else:
                                ConfigGS.Location = []
                                ConfigGS.VisResult = 0
                                ConfigGS.spindlesCnt = 0
                                ConfigGS.result = 0
                                ConfigGS.FailNum = 1
                                ConfigGS.realsenseExecEnd = True
                                saveData = [ConfigGS.spindlesCnt,ConfigGS.Location]
                                self.saveCsv(Img_color,imgSave,saveData,"D435","0X86",0,viscount,startTime,Img_depth)
                                ConfigGS.visLogInfo("0x86-识别失败:网格为空")
                        except Exception as e:
                            ConfigGS.visLogInfo("0x86-异常:" + str(e.args))
                            print("0x86 Error:" + str(e.args))
                            ConfigGS.Location = []
                            ConfigGS.VisResult = 0
                            ConfigGS.spindlesCnt = 0
                            ConfigGS.result = 0
                            ConfigGS.FailNum = 1
                            ConfigGS.realsenseExecEnd = True
                            saveData = [ConfigGS.spindlesCnt,ConfigGS.Location]
                            self.saveCsv(Img_color,imgSave,saveData,"D435","0X86",0,viscount,startTime,Img_depth)

                    if ConfigGS.realsenseMode == 0x97:
                        startTime = time.time()
                        ConfigGS.diameter = 200
                        ConfigGS.circles = []
                        viscount+=1
                        count = 0
                        ptD = []
                        ptE = []
                        for i in range (0,10):
                            time.sleep(0.05)                            
                            #Depth_frame = self.aligned_frames.get_depth_frame()
                            Img_depth = deepcopy(self.img_depth)
                            Img_color = deepcopy(self.img_color)
                            ret,D,E = self.getHooks(Img_depth,Img_color)#,Depth_frame)
                            if ret:
                                count = count+1
                                ptD.append(D)
                                ptE.append(E)
                        #posD = np.zeros(5,np.float64)
                        #posE = np.zeros(5,np.float64)
                        if count != 0 and count > 5:
                            posD = getHooksPt(ptD)
                            posE = getHooksPt(ptE)

                            cv2.circle(Img_color,(int(posD[0]),int(posD[1])),2,(0,0,255),1)
                            cv2.circle(Img_color,(int(posE[0]),int(posE[1])),2,(0,0,255),1)
                            cv2.line(Img_color, (int(posD[0]),int(posD[1])),(int(posE[0]),int(posE[1])), (0, 255, 255), 2)
                            cv2.putText(Img_color,"x:"+str(round(int(posD[2]*10)/100, 1)), (int(posD[0]-50),int(posD[1])-75), cv2.FONT_HERSHEY_SIMPLEX, 
                                0.7,(0,255,125), 1, cv2.LINE_AA)
                            cv2.putText(Img_color,"y:"+str(round(int(posD[3]*10)/100, 1)), (int(posD[0]-50),int(posD[1])-50), cv2.FONT_HERSHEY_SIMPLEX, 
                                0.7,(0,255,125), 1, cv2.LINE_AA)
                            cv2.putText(Img_color,"z:"+str(round(int(posD[4]*10)/100, 1)), (int(posD[0]-50),int(posD[1])-25), cv2.FONT_HERSHEY_SIMPLEX, 
                                0.7,(0,255,125), 1, cv2.LINE_AA)

                            cv2.putText(Img_color,"x:"+str(round(int(posE[2]*10)/100, 1)), (int(posE[0]+50),int(posE[1])-75), cv2.FONT_HERSHEY_SIMPLEX, 
                                0.7,(0,0,255), 1, cv2.LINE_AA)
                            cv2.putText(Img_color,"y:"+str(round(int(posE[3]*10)/100, 1)), (int(posE[0]+50),int(posE[1])-50), cv2.FONT_HERSHEY_SIMPLEX, 
                                0.7,(0,0,255), 1, cv2.LINE_AA)
                            cv2.putText(Img_color,"z:"+str(round(int(posE[4]*10)/100, 1)), (int(posE[0]+50),int(posE[1])-25), cv2.FONT_HERSHEY_SIMPLEX, 
                                0.7,(0,0,255), 1, cv2.LINE_AA)
                            cv2.imshow("Img_color", Img_color)
                            cv2.waitKey(1)
                            ConfigGS.VisResult = 1


                    if ConfigGS.realsenseMode == 0x98:
                        startTime = time.time()
                        ConfigGS.diameter = 200
                        ConfigGS.circles = []
                        viscount+=1
                        count = 0
                        ptD = []
                        ptE = []
                        dates = []
                        Img_color_bak = deepcopy(self.img_color)
                        for i in range (0,15):
                            time.sleep(0.05)                            
                            #Depth_frame = self.aligned_frames.get_depth_frame()
                            Img_depth = deepcopy(self.img_depth)
                            Img_color = deepcopy(self.img_color)
                            ret,D,E = self.getHooks0x98(Img_depth,Img_color)#,Depth_frame)
                            if ret:
                                count = count+1
                                ptD.append(D)
                                ptE.append(E)
                                if count >= 4:
                                    break
                        #posD = np.zeros(5,np.float64)
                        #posE = np.zeros(5,np.float64)
                        if count != 0 and count > 2:
                            posD = getHooksPt(ptD)
                            posE = getHooksPt(ptE)
                            dates = [posD,posE]
                            cv2.circle(Img_color,(int(posD[0]),int(posD[1])),2,(0,0,255),1)
                            cv2.circle(Img_color,(int(posE[0]),int(posE[1])),2,(0,0,255),1)
                            cv2.line(Img_color, (int(posD[0]),int(posD[1])),(int(posE[0]),int(posE[1])), (0, 255, 255), 2)
                            cv2.putText(Img_color,"x:"+str(round(int(posD[2]*10)/100, 1)), (int(posD[0]-50),int(posD[1])-75), cv2.FONT_HERSHEY_SIMPLEX, 
                                0.7,(0,255,125), 1, cv2.LINE_AA)
                            cv2.putText(Img_color,"y:"+str(round(int(posD[3]*10)/100, 1)), (int(posD[0]-50),int(posD[1])-50), cv2.FONT_HERSHEY_SIMPLEX, 
                                0.7,(0,255,125), 1, cv2.LINE_AA)
                            cv2.putText(Img_color,"z:"+str(round(int(posD[4]*10)/100, 1)), (int(posD[0]-50),int(posD[1])-25), cv2.FONT_HERSHEY_SIMPLEX, 
                                0.7,(0,255,125), 1, cv2.LINE_AA)

                            cv2.putText(Img_color,"x:"+str(round(int(posE[2]*10)/100, 1)), (int(posE[0]+50),int(posE[1])-75), cv2.FONT_HERSHEY_SIMPLEX, 
                                0.7,(0,0,255), 1, cv2.LINE_AA)
                            cv2.putText(Img_color,"y:"+str(round(int(posE[3]*10)/100, 1)), (int(posE[0]+50),int(posE[1])-50), cv2.FONT_HERSHEY_SIMPLEX, 
                                0.7,(0,0,255), 1, cv2.LINE_AA)
                            cv2.putText(Img_color,"z:"+str(round(int(posE[4]*10)/100, 1)), (int(posE[0]+50),int(posE[1])-25), cv2.FONT_HERSHEY_SIMPLEX, 
                                0.7,(0,0,255), 1, cv2.LINE_AA)
                            
                            ##self.saveCsv(Img_color,dates,"D435","0X97",1,viscount,startTime)
                            cv2.imshow("Img_color", Img_color)
                            cv2.waitKey(1)
                            ConfigGS.VisResult = 1
                            print("识别成功")
                        else:
                            ConfigGS.VisResult = 1
                            #self.saveCsv(Img_color_bak,dates,"D435","0X97",1,viscount,startTime)
                            print("识别失败")


                    if ConfigGS.realsenseMode !=0 and  ConfigGS.VisResult == 1:
                        print("ConfigGS.realsenseMode !=0 and  ConfigGS.VisResult == 1")
                        ConfigGS.realsenseExecEnd = True
                        # The sender releases busy only after publishing.

                    
                    #if key == 27:
                    #    cv2.destroyAllWindows()
                    #    break               
            #except OSError:
            #    traceback.print_exc()
            #    self.threadPause()
            except Exception as e:
                print('GetImg error:{}'.format(str(e)))
                pass
                

    def pixelToPoint(self, x, y, z):
        if z > 0 and self.depth_intrin is not None:
            return rs.rs2_deproject_pixel_to_point(self.depth_intrin, [x, y], z)
        else:
            return None

    def _hookSnapshot(self):
        """Published arrays are immutable; callers receive their own RGB/depth copies."""
        with self._frame_lock:
            if self._frame_snapshot is None:
                return None
            snapshot = dict(self._frame_snapshot)
        snapshot['color'] = snapshot['color'].copy()
        snapshot['depth'] = snapshot['depth'].copy()
        return snapshot

    def _upperEstimate(self, snapshot):
        result = estimate_upper_hook(
            snapshot['depth'], snapshot['color'], snapshot['depth_scale'],
            ConfigGS.testParam.get('upperHookOptions', {}))
        result['sequence'] = snapshot['sequence']
        result['frame_number'] = snapshot['frame_number']
        result['timestamp_ms'] = snapshot['timestamp_ms']
        ConfigGS.visLogInfo('upperHook ' + json.dumps(result, ensure_ascii=False))
        return result

    def _collectHooks(self, upper, mode):
        """Confirm a pair of independently measured D/E coordinates."""
        use_depth = upper and mode == 'depth'
        last_received = time.monotonic()
        started = last_received
        timeout_s = 10.
        timed_out = False
        failures = HookFailureCapture()
        failure_counts = {}
        last_key = None
        trials = deque(maxlen=20)
        recent_in_place = deque(maxlen=15)
        pairs = HookFramePairs()
        frame_count = valid_count = in_place_count = 0
        generation = None
        match_rule, selected_sequences = None, []
        points = None
        last = None
        while not rospy.is_shutdown():
            snapshot = self._hookSnapshot()
            now = time.monotonic()
            if now-started >= timeout_s:
                timed_out = True
                break
            if (snapshot is None or snapshot['frame_key'] == last_key
                    or now - snapshot['received'] > .5):
                if now-last_received >= 5.:
                    break
                time.sleep(.01)
                continue
            last_key = snapshot['frame_key']
            last_received = now
            frame_count += 1
            last = snapshot
            if generation != snapshot['frame_key'][0]:
                pairs = HookFramePairs()
                recent_in_place.clear()
                in_place_count = 0
                generation = snapshot['frame_key'][0]
            if use_depth:
                result = self._upperEstimate(snapshot)
            else:
                self._lower_hook_failure = 'no_candidate'
                self._lower_hook_quality = {}
                ok, d, e, in_place = self.getHooks(snapshot['depth'], snapshot['color'].copy(), False)
                recent_in_place.append(in_place)
                in_place_count = sum(recent_in_place)
                result = dict(success=ok and not in_place,
                              reason='in_place' if in_place else 'ok' if ok else self._lower_hook_failure,
                              quality=self._lower_hook_quality,
                              endpoints=[[p[0], p[1], p[4]] for p in (d,e)] if ok and not in_place else None)
                if mode == 'shadow':
                    result['shadow_estimate'] = self._upperEstimate(snapshot)
            frame_points = None
            if result['success']:
                frame_points = []
                for x, y, z in result['endpoints']:
                    xyz = rs.rs2_deproject_pixel_to_point(snapshot['intrinsics'], [x, y], z)
                    frame_points.append([x, y, xyz[0], xyz[1], xyz[2]])
                if not np.isfinite(frame_points).all():
                    frame_points = None
                    result.update(success=False, reason='invalid_camera_points')
                else:
                    valid_count += 1
            result['sequence'] = snapshot['sequence']
            result['camera_points_mm'] = frame_points
            trials.append(result)
            elapsed = time.monotonic()-started
            if not result['success']:
                failure_counts[result['reason']] = failure_counts.get(result['reason'],0)+1
                failures.observe(snapshot, result, elapsed)
            if elapsed >= timeout_s:
                timed_out = True
                break
            selected = pairs.update(frame_points, snapshot)
            if selected is not None:
                points, last, match_rule, selected_sequences = selected
                break
            if in_place_count >= 3:
                break
        if points is not None:
            reason = 'ok'
        elif in_place_count >= 3:
            reason = 'in_place'
        elif rospy.is_shutdown():
            reason = 'shutdown'
        elif timed_out:
            reason = 'recognition_timeout'
        else:
            reason = 'no_fresh_camera_frames'
        result = dict(success=points is not None, reason=reason,
                      endpoints=[[p[0], p[1], p[4]] for p in points] if points is not None else None)
        if timed_out and last is not None and failures.first is None:
            failures.observe(last, result, time.monotonic()-started)
        diagnostic = self._hookDiagnostic(last, result)
        diagnostic.update(algorithm='depth_primary' if use_depth else 'lower_depth' if not upper else 'upper_legacy',
                          mode=mode, hook_type='upper' if upper else 'lower',
                          required_frames=2, fallback_min_frames=pairs.fallback_min_frames,
                          tolerance_mm=pairs.tolerance_mm, valid_frames=valid_count,
                          accepted_frames=len(pairs.valid_frames), in_place_frames=in_place_count,
                          evaluated_frames=frame_count, match_rule=match_rule,
                          selected_sequences=selected_sequences, camera_points_mm=points,
                          timeout_s=timeout_s, elapsed_s=time.monotonic()-started,
                          failure_counts=failure_counts,
                          trials=list(trials))
        diagnostic['failure_samples'] = self._saveHookFailures(failures, diagnostic)
        return points, last, diagnostic

    def _saveHookFailures(self, failures, diagnostic):
        try:
            metadata = {k:diagnostic[k] for k in
                        ('hook_type','timeout_s','elapsed_s','failure_counts')}
            metadata['task_result'] = diagnostic['result']
            return failures.save(os.path.join(VIS_IMAGE_ROOT,'hook_failures'), metadata)
        except Exception as exc:
            ConfigGS.visLogInfo('hook failure sample save error: '+str(exc))
            return []

    def _hookDiagnostic(self, snapshot, result):
        diagnostic = {'algorithm': 'depth_primary', 'result': result}
        if snapshot is not None:
            intr = snapshot['intrinsics']
            diagnostic.update({
                'sequence': snapshot['sequence'], 'frame_number': snapshot['frame_number'],
                'timestamp_ms': snapshot['timestamp_ms'], 'depth_scale': snapshot['depth_scale'],
                'camera_settings': snapshot.get('camera_settings', {}),
                'intrinsics': {'width': intr.width, 'height': intr.height,
                               'fx': intr.fx, 'fy': intr.fy, 'ppx': intr.ppx, 'ppy': intr.ppy,
                               'model': str(intr.model), 'coeffs': list(intr.coeffs)},
            })
        return diagnostic

    def cardBoardCheck(self,lPt,rPt,img,h = 100):
        t0 = time.time()
    def polar_angle(self,point):
        x, y = point
        return math.atan2(y, x)

    def getHooks(self,depthColor,imgColor,Showimages = True):
        try:
            t0 = time.time()
            lower_rgb = imgColor.copy() if ConfigGS.visualType == 1 and imgColor is not None else None
            imgH = depthColor.shape[0]
            imgW = depthColor.shape[1]
            mask = np.zeros((imgH,imgW),dtype=np.uint8) 
            maxContourMask = np.zeros((imgH,imgW),dtype=np.uint8) 
            minHookY = 20
            maxHookY = 480
            mask.fill(0) 
            if ConfigGS.visualType < 0:
                minHookY = 20
                maxHookY = 480
                mask[minHookY:maxHookY,200:600]=255
                cv2.rectangle(imgColor, (200,minHookY), (600,maxHookY), (0, 255, 0), 3)
                getZ,zlen = self.regionalDepthGet(depthColor, [[200,minHookY],[600,maxHookY]], [200,400])
            else:
                minHookY = 300 #240
                maxHookY = 700
                mask[minHookY:maxHookY,200:600]=255
                cv2.rectangle(imgColor, (200,minHookY), (600,maxHookY), (0, 255, 0), 3)
                getZ,zlen = self.regionalDepthGet(depthColor, [[200,minHookY],[600,maxHookY]], [200,400])
            zList = []
            for i in range(10):
                xL = 200 + i*40
                xR = 200 + (i+1)*40
                z,zlen = self.regionalDepthGet(depthColor, [[xL,minHookY+80],[xR,maxHookY-80]], [200,400])
                if z is not None and zlen >700:
                    print(f"zlen = {zlen}")
                    zList.append(z)
            if len(zList) > 3:
                print('zList:{}'.format(zList))
                return False,None,None,True

            # if getZ is not None:
            #     if getZ <= 280:
            #         return False,None,None,True
            cv2.imshow("imgColor", imgColor)
            grey_color = 0
            mask = np.where(depthColor >= (400), grey_color, mask)
            cv2.imshow("mask1", mask)
            mask = np.where(depthColor <= (200), grey_color, mask)
            measured_mask = mask if ConfigGS.visualType == 1 else None
            cv2.imshow("mask2", mask)

            se = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 40))
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, se)
            mask[maxHookY:imgH,0:1279]=0
            mask[0:minHookY,0:1279]=0
            if Showimages:
                cv2.imshow("mask", mask)

                cv2.waitKey(1)
            if ConfigGS.visualType == 1:
                self._lower_hook_quality = {}
                axis, reason = lower_hook_axis(depthColor, measured_mask, mask,
                                               (200, minHookY, 600, maxHookY), rgb=lower_rgb,
                                               diagnostic=self._lower_hook_quality)
                if axis is None:
                    self._lower_hook_failure = reason
                    print('lowerHook '+reason)
                    return False, None, None, False
                largestContour = axis['contour']
                cv2.drawContours(maxContourMask, [largestContour], 0, 255, cv2.FILLED)
                (x1,y1,z1),(x2,y2,z2) = axis['points']
                print('lowerHook measured axis', axis['slope'], axis['width'],
                      axis['depth_low'], axis['depth_high'], axis['direction'])
                D = self.pixelToPoint(int(x1), int(y1), abs(int(z1)))
                E = self.pixelToPoint(int(x2), int(y2), abs(int(z2)))
                if D is None or E is None:
                    return False, None, None, False
                return True, [x1,y1,int(D[0]),int(D[1]),z1], \
                    [x2,y2,int(E[0]),int(E[1]),z2], False

            edge = cv2.Canny(mask, 60, 80)

            if ConfigGS.visualType == 1:
                largestContour = select_lower_hook_contour(mask)
                if largestContour is None:
                    print('lowerHook no_unique_shaft')
                    return False,None,None,False
            else:
                contours,hierarchy = cv2.findContours(edge,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)
                largestContour = max(contours, key=cv2.contourArea)

            cv2.drawContours(maxContourMask, [largestContour], 0,255, cv2.FILLED)
            area = cv2.contourArea(largestContour)
            box = cv2.minAreaRect(largestContour)        
            box = cv2.boxPoints(box)
            box = np.array(box, dtype="int")
            box = perspective.order_points(box)
            (tl, tr, br, bl) = box
            print(tl, tr, br, bl)
            points = [tl, tr, br, bl]
            #sorted_points = sorted(points, key=self.polar_angle)
            sorted_points = sorted(points, key=lambda x: x[1])
            if sorted_points[0][0] < sorted_points[1][0]:
                tl = sorted_points[0]
                tr = sorted_points[1]
            else:
                tl = sorted_points[1]
                tr = sorted_points[0]
            if sorted_points[2][0] < sorted_points[3][0]:
                bl = sorted_points[2]
                br = sorted_points[3]
            else:
                bl = sorted_points[3]
                br = sorted_points[2]
            print(tl, tr, br, bl)
            #print(sorted_points)
            #tl, tr, br, bl = sorted_points
            (tltrX, tltrY) = midPoint(tl, tr)
            (blbrX, blbrY) = midPoint(bl, br)
            (midx, midy) = midPoint(tl, br)
            (tlblX, tlblY) = midPoint(tl, bl)
            (trbrX, trbrY) = midPoint(tr, br)
            bottomX = int(tltrX + (blbrX - tltrX) * 0.7)
            bottomY = int(tltrY + (blbrY - tltrY) * 0.7)
            print(f'(tlblX, tlblY), (trbrX, trbrY) = {tlblX} {tlblY} {trbrX} {trbrY}')
            ValX = calDist((tlblX, tlblY), (trbrX, trbrY))
            dToMeet = int(ValX / 2)
            print(f'valx = {ValX}')
            if ValX > 95:
                print(tlblX, tlblY,trbrX, trbrY)                  
                if getZ is not None:
                    if getZ <= 280:       	
                        return False,None,None,True
                    else:
                        return False,None,None,False
                else:
                    return False,None,None,False
            cv2.circle(imgColor, (bottomX, bottomY), 5, (255, 0, 0),-1)
            # cv2.line(imgColor, tl.astype(int),tr.astype(int), (0, 255, 255), 2)
            # cv2.line(imgColor, tl.astype(int),bl.astype(int), (0, 255, 255), 2)
            # cv2.line(imgColor, bl.astype(int),br.astype(int), (0, 255, 255), 2)
            # cv2.line(imgColor, br.astype(int),tr.astype(int), (0, 255, 255), 2)
            #cv2.circle(imgColor, (int(midx), int(midy)), 5, (255, 255, 0),-1)
            #cv2.circle(imgColor, (int(tltrX), int(tltrY)), 5, (255, 0, 0),-1)
            #cv2.circle(imgColor, (int(blbrX), int(blbrY)), 5, (255, 255, 0),-1)
            print(f'tltrY - blbrY = {tltrY - blbrY}')
            print(f'trbrY - tlblY = {trbrY - tlblY}')
            if int(abs(tltrY - blbrY) / 20) < 4:
                print("len(meetPt) < 4")
                return False, None, None, False
            meetPt = getAveragePoints(largestContour, sorted_points, int(abs(tltrY - blbrY) / 20))

            if len(meetPt) >= 4:
                npMeetPt = np.array(meetPt)

                m, b = np.polyfit(npMeetPt[:, 1], npMeetPt[:, 0], 1)
                meetTopX = int(tltrY * m + b)
                meetBottomX = int(blbrY * m + b)
                #meetTopX = int((tltrY - b) / m) 
                #meetBottomX = int((blbrY - b) / m)
                #cv2.line(imgColor, (meetTopX, tltrY),(meetBottomX, blbrY), (0, 255, 255), 2)

                cv2.circle(imgColor, (meetTopX, tltrY), 2, (255, 255, 0),-1)
                cv2.circle(imgColor, (meetBottomX, blbrY), 2, (255, 255, 0),-1)
            else:
                print("len(meetPt) < 5")
                return False, None, None, False

            if len(meetPt) > 0 :
                for x,y in meetPt:
                    cv2.circle(imgColor, (int(x), int(y)), 2, (255, 0, 0),-1)

            if measured_mask is not None:
                fitted, reason = fit_lower_hook_depth(depthColor, measured_mask, maxContourMask,
                                                      m, b, ValX, [200,minHookY,600,maxHookY])
                if fitted is None:
                    print('lowerHook '+reason)
                    return False,None,None,False
                ((x1,y1,z1),(x2,y2,z2)), low, high = fitted
                print('lowerHook depth support', low, high)
            else:
                hookTopX,hookTopY = calLinePtC((meetTopX,tltrY), (meetBottomX, blbrY), int(dToMeet*2))
                hookBottomX,hookBottomY = calLinePtC((meetBottomX, blbrY), (meetTopX,tltrY),int(dToMeet*2))
                hookTopZ = searchHookDepth(maxContourMask,depthColor, hookTopX,hookTopY, TB=0,minValX=int(dToMeet*.2),minValY=int(dToMeet*.5),randnum=100,maxD=400,minD=250,img=imgColor)
                hookBottomZ = searchHookDepth(maxContourMask,depthColor, hookBottomX,hookBottomY, TB=0,minValX=int(dToMeet*.2),minValY=int(dToMeet*.5),randnum=100,maxD=400,minD=250,img=imgColor)
                if hookTopZ is None or hookBottomZ is None:
                    return False,None,None,False
                x1,y1,z1,x2,y2,z2 = extendLineToYZ(hookTopX,hookTopY,hookTopZ,hookBottomX,hookBottomY,hookBottomZ,minHookY,maxHookY)


            D = self.pixelToPoint(int(x1), int(y1), abs(int(z1)))
            E = self.pixelToPoint(int(x2), int(y2), abs(int(z2)))
            hookTop = [x1,y1,int(D[0]),int(D[1]),z1]
            hookBottom = [x2,y2,int(E[0]),int(E[1]),z2]
            if Showimages:
                cv2.imshow("imgColor", imgColor)
                cv2.imshow("edge", edge)
                cv2.imshow("maxContourMask", maxContourMask)
                cv2.waitKey(1)

            return True,hookTop,hookBottom,False
        except Exception as e:
            print("0x83 Error:" + str(e.args))
            print("识别挂钩")
            return False,None,None,False

    def getHooks0x98(self,depthColor,imgColor,Showimages = True):
        try:
            t0 = time.time()
            
            imgH = depthColor.shape[0]
            imgW = depthColor.shape[1]
            mask = np.zeros((imgH,imgW),dtype=np.uint8) 
            mask.fill(255)
            grey_color = 0
            mask = np.where(depthColor >= (400), grey_color, mask)
            mask = np.where(depthColor <= (200), grey_color, mask)

            maskX = int(imgW/8)
            maskY = int(imgH/8)
            mask[imgH-maskY:imgH,0:imgW]=0
            mask[0:50,0:imgW]=0
            mask[0:imgH,imgW-maskX:imgW]=0
            mask[0:imgH,0:maskX]=0
            #MORPH_ELLIPSE MORPH_RECT
            se = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (10, 10))
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, se)

            if Showimages:
                cv2.imshow("mask", mask)
                cv2.imshow("imgColor", imgColor)
                cv2.waitKey(1)
       
            maskImgColor = cv2.bitwise_and(imgColor,imgColor,mask = mask)

            hsv = cv2.cvtColor(maskImgColor,cv2.COLOR_BGR2HSV)
            #灰色
            #lower_hsv = np.array([20, 1, 35])#色彩范围h s v三变量的最小取值
            #upper_hsv = np.array([130, 90, 255])#色彩范围h s v三变量的最小取值
            lower_hsv = np.array([0, 0, 70])#色彩范围h s v三变量的最小取值
            upper_hsv = np.array([130, 130, 150])#色彩范围h s v三变量的最小取值
            #lower_hsv = np.array([20, 1, 120])#色彩范围h s v三变量的最小取值
            #upper_hsv = np.array([130, 90, 255])#色彩范围h s v三变量的最小取值
            # lower_hsv = np.array([5, 1, 70])#色彩范围h s v三变量的最小取值
            # upper_hsv = np.array([200, 130, 255])#色彩范围h s v三变量的最小取值
            #黄色
            # lower_hsv = np.array([15, 100, 160])#色彩范围h s v三变量的最小取值
            # upper_hsv = np.array([50, 200, 230])#色彩范围h s v三变量的最小取值
            imgHsvMask = cv2.inRange(hsv,lowerb=lower_hsv,upperb=upper_hsv)#进行色值去范围，取出对应的色彩范围进行过滤
            imgHsvMask[0:imgH,imgW-400:imgW]=0
            imgHsvMask[0:imgH,0:400]=0
            #imgHsvMask[0:200,0:imgW]=0
            cv2.imshow("imgHsvMask2", imgHsvMask)
            #imgHsvMask = np.where(depthColor <= (450), grey_color, imgHsvMask)

            cv2.imshow("imgHsvMask3", imgHsvMask)
            se2 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (20, 35))
            se3 = cv2.getStructuringElement(cv2.MORPH_RECT, (10, 10))
            imgHsvMask = cv2.morphologyEx(imgHsvMask, cv2.MORPH_CLOSE, se2)
            cv2.imshow("imgHsvMask4", imgHsvMask)
            #imgHsvMask = cv2.morphologyEx(imgHsvMask, cv2.MORPH_OPEN, se3)
            imgHsvMask = cv2.GaussianBlur(imgHsvMask, (3, 3), 1)
            #imgHsvMask[0:imgH,0:300]=0
            edge = cv2.Canny(imgHsvMask, 60, 80)
            imgBlur = cv2.GaussianBlur(edge, (3, 3), 1)
            imgCanny = cv2.Canny(imgBlur, 20, 80)

            if Showimages:
                cv2.imshow("imgHsvMask", imgHsvMask)
                cv2.imshow("edge", edge)
                cv2.imshow("imgCanny", imgCanny)
                cv2.waitKey(1)

            contours,hierarchy = cv2.findContours(edge,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE) 
            largestContour = max(contours, key=cv2.contourArea)
            minTy = min(row[1] for row in largestContour[0])
            maxTy = max(row[1] for row in largestContour[0])
            tyL = int((maxTy - minTy) *0.6)
            tyL = max(250,tyL)
            imgHsvMask[minTy + tyL:imgH,0:imgW]=0
            cv2.imshow("imgHsvMask5", imgHsvMask)
            edge = cv2.Canny(imgHsvMask, 60, 80)
            imgBlur = cv2.GaussianBlur(edge, (3, 3), 1)
            imgCanny = cv2.Canny(imgBlur, 20, 80)
            contours,hierarchy = cv2.findContours(edge,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE) 
            largestContour = max(contours, key=cv2.contourArea)
            area = cv2.contourArea(largestContour)
            box = cv2.minAreaRect(largestContour)        
            box = cv2.boxPoints(box)
            box = np.array(box, dtype="int")
            box = perspective.order_points(box)
            (tl, tr, br, bl) = box
            min_left = 640
            if tl[0] < min_left: min_left = tl[0]
            if bl[0] < min_left: min_left = bl[0]
	
            (tltrX, tltrY) = midPoint(tl, tr)
            (blbrX, blbrY) = midPoint(bl, br)
            (midx, midy) = midPoint(tl, br)
            (tlblX, tlblY) = midPoint(tl, bl)
            (trbrX, trbrY) = midPoint(tr, br)
            topX = int(tltrX + (blbrX - tltrX) * 0.3)
            topY = int(tltrY + (blbrY - tltrY) * 0.3)
            bottomX = int(tltrX + (blbrX - tltrX) * 0.7)
            bottomY = int(tltrY + (blbrY - tltrY) * 0.7)
            cv2.circle(imgColor, (int(tlblX), int(tlblY)), 5, (255, 255, 0),-1)
            cv2.circle(imgColor, (int(trbrX), int(trbrY)), 5, (255, 255, 0),-1)
            cv2.imshow("mask_dimgColor2", imgColor)
            
            t1 = time.time()
            print(f'T1 Done. ({t1 - t0:.3f}s)')
            ValX = calDist((tlblX, tlblY), (trbrX, trbrY))
            if ValX > 43:
                return False,None,None
            topZ = searchHookDepth(depthColor,int(tltrX), int(tltrY),TB = 1,minValX = ValX,minValY = 15,randnum = 200,maxD = 450,minD = 200 ,img = imgColor)
            bottomZ = searchHookDepth(depthColor,int(bottomX), int(bottomY),TB = -1,minValX = ValX,minValY = 15,randnum = 200,maxD = 450,minD = 200 ,img = imgColor)
            cv2.imshow("mask_dimgColorimgColor", imgColor)
            cv2.waitKey(1)
            if topZ is None or bottomZ is None:
                return False,None,None
            A = self.pixelToPoint(int(tltrX), int(tltrY), abs(int(topZ)))
            B = self.pixelToPoint(int(bottomX), int(bottomY), abs(int(bottomZ)))
            #cv2.line(imgColor, tl.astype(int),tr.astype(int), (0, 255, 255), 2)
            #cv2.line(imgColor, tl.astype(int),bl.astype(int), (0, 255, 255), 2)
            #cv2.line(imgColor, bl.astype(int),br.astype(int), (0, 255, 255), 2)
            #cv2.line(imgColor, br.astype(int),tr.astype(int), (0, 255, 255), 2)
            #cv2.circle(imgColor, (int(midx), int(midy)), 5, (255, 255, 0),-1)
            #cv2.circle(imgColor, (int(tltrX), int(tltrY)), 5, (255, 0, 0),-1)
            #cv2.circle(imgColor, (int(blbrX), int(blbrY)), 5, (255, 255, 0),-1)
            t2 = time.time()
            print(f'T2 Done. ({t2 - t1:.3f}s)')
            D = np.array([int(A[0]),int(A[1]),int(A[2])])
            B = np.array([int(B[0]),int(B[1]),int(B[2])])
            DB = B - D
            d = 190
            E = D + d * (DB / np.linalg.norm(DB))
            pixE = rs.rs2_project_point_to_pixel(self.depth_intrin,[E[0],E[1],E[2]])
            
            Dpt = [int(tltrX), int(tltrY),int(A[0]),int(A[1]),int(A[2])]


            Ept = [int(pixE[0]), int(pixE[1]),int(E[0]),int(E[1]),int(E[2])]
            return True,Dpt,Ept


            maskMaxX = 1279 if midx + 300 > imgW else midx + 300
            maskMinX = 0 if midx - 300 < 0 else midx - 300

            mask[0:imgH,maskMaxX:imgW]=0
            mask[0:imgH,0:maskMinX]=0
            if Showimages:
                cv2.imshow("mask_d", mask)
                cv2.imshow("mask_dimgColor", imgColor)
            Apt = [int(pixD[0]), int(pixD[1]),int(D[0]),int(D[1]),int(D[2])]



            coordinates = np.where(mask == 255)
            coordinatesZ = []
            # Print the coordinates
            for i in range(len(coordinates[0])):
                x = coordinates[1][i]
                y = coordinates[0][i]
                #cv2.circle(imgColor,(x,y),1,(0,255,255),1)
                z = depthColor[y, x]
                if z > 250:
                    coordinatesZ.append(z)
            regionsZ = findDataSegment(coordinatesZ,threshold = 60, size = 10)
            if regionsZ is None :
                return False,None,None
            minZ = int(np.mean(regionsZ))
            mask = np.where(depthColor >= (minZ + 10), grey_color, mask)
            cv2.imshow("mask_result", mask)
            t3 = time.time()
            print(f'T3 Done. ({t3 - t2:.3f}s)')
            se2 = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, se2)#MORPH_OPEN MORPH_CLOSE
            if Showimages:
                cv2.imshow("mask_result2", mask)
            edge = cv2.Canny(mask, 60, 80)
            imgBlur = cv2.GaussianBlur(edge, (3, 3), 1)
            imgCanny = cv2.Canny(imgBlur, 20, 80)
            if Showimages:
                cv2.imshow("mask_imgCanny", imgCanny)
            contours,hierarchy = cv2.findContours(imgCanny,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE) 
            largestContour = max(contours, key=cv2.contourArea)
            area = cv2.contourArea(largestContour)
            if area <= 300:
                return False,None,None
            box = cv2.minAreaRect(largestContour)        
            box = cv2.boxPoints(box)
            box = np.array(box, dtype="int")
            box = perspective.order_points(box)
            (tl, tr, br, bl) = box
            min_left = 640
            if tl[0] < min_left: min_left = tl[0]
            if bl[0] < min_left: min_left = bl[0]
	
            (tltrX, tltrY) = midPoint(tl, tr)
            (blbrX, blbrY) = midPoint(bl, br)
            (midx, midy) = midPoint(tl, br)
            (tlblX, tlblY) = midPoint(tl, bl)
            (trbrX, trbrY) = midPoint(tr, br)

            ValX = calDist((tlblX, tlblY), (trbrX, trbrY))
            hookTopZ = searchHookDepth(depthColor,int(midx), int(midy),TB = 0,minValX = ValX,minValY = ValX,randnum = 100,maxD = minZ + 20,minD = minZ-20 ,img = imgColor)
            hookBottomZ = searchHookDepth(depthColor,int(blbrX), int(blbrY),TB = -1,minValX = ValX,minValY = ValX,randnum = 100,maxD = minZ + 20,minD = minZ-20 ,img = imgColor)
            #C = self.pixelToPoint(int(midx), int(midy), abs(int(topZ)))
            C = self.pixelToPoint(int(midx), int(midy), abs(int(hookTopZ)))
            #C = self.pixelToPoint(int(blbrX), int(blbrY), abs(int(hookTopZ)))
            E = self.pixelToPoint(int(midx), int(midy), abs(int(hookTopZ)))
            A = np.array(A)
            B = np.array(B)
            C = np.array(C)

            Ept = [int(midx),int(midy),int(E[0]),int(E[1]),int(E[2])]
            D = findPointD(A, B, C)
            pixD = rs.rs2_project_point_to_pixel(self.depth_intrin,[D[0],D[1],D[2]])
            if np.isnan(pixD[0]):
                return False,None,None
            Dpt = [int(pixD[0]), int(pixD[1]),int(D[0]),int(D[1]),int(D[2])]
            L = calculateDistance3d(int(E[0]),int(E[1]),int(E[2]), int(D[0]),int(D[1]),int(D[2]))
            #cv2.circle(imgColor, (int(pixD[0]), int(pixD[1])), 5, (255, 0, 0),-1)
            #print(A,B,C,D,pixD)
            #cv2.line(imgColor, tl.astype(int),tr.astype(int), (0, 255, 255), 2)
            #cv2.line(imgColor, tl.astype(int),bl.astype(int), (0, 255, 255), 2)
            #cv2.line(imgColor, bl.astype(int),br.astype(int), (0, 255, 255), 2)
            ##cv2.line(imgColor, (int(midx), int(midy)),(int(pixD[0]), int(pixD[1])), (0, 255, 255), 2)
            #cv2.line(imgColor, (int(tltrX), int(tltrY)),(int(pixD[0]), int(pixD[1])), (0, 255, 255), 2)
            ##cv2.circle(imgColor, (int(midx), int(midy)), 5, (255, 255, 0),-1)
            ##cv2.circle(imgColor, (int(tltrX), int(tltrY)), 5, (255, 255, 0),-1)
            #cv2.circle(imgColor, (int(tltrX), int(tltrY)), 5, (255, 0, 0),-1)
        
            t4 = time.time()
            print(f'T4 Done. ({t4 - t3:.3f}s)')
            #mask = np.where(depthColor <= (200), grey_color, mask)
            #coordinatesZ
                #print("Coordinate {}: ({}, {})".format(i+1, x, y))
            #dy1 = trbrY - tlblY
            #dx1 = trbrX - tlblX
            #angle1 = math.atan2(dy1, dx1)
            #angle1 = float(angle1 * 180 / math.pi)
            print(L)
            cv2.waitKey(1)
            if abs(L - 190)<= 8:
                return True,Dpt,Ept
            return False,None,None
        except Exception as e:
            
            print("0x97 Error:" + str(e.args))
            print("识别挂钩")
            return False,None,None

    #0x8C 识别翻页位置
    def get_boxflip_pos(self,img,depth_color): 

        t0 = time.time()        
        data = []
        ptData = []
        boxFlipData = []
        ConfigGS.VisResult = 0
        ConfigGS.lineBox = []
        ConfigGS.lineBox.append({'x': 0,'y':0,'z':0,'angle':0})
        ConfigGS.lineBox.append({'x': 0,'y':0,'z':0,'angle':0})

        img3 = deepcopy(img)
        imgh = depth_color.shape[0]
        imgw = depth_color.shape[1]
        self.img_new = np.zeros((imgh,imgw),np.uint8)
        self.img_new2 = np.zeros((imgh,imgw),np.uint8)
        
        self.img_new = np.where(depth_color <= 700 ,125,self.img_new)
        self.img_new = np.where(depth_color >= 900 ,125,self.img_new)
       
        self.img_new2 = np.where(self.img_new == 0 ,255,self.img_new2)

        t1 = time.time()
        print(f'T1 Done. ({t1 - t0:.3f}s)')
        
        res = img3[200:520,400:880]
        rimgh = res.shape[0]
        rimgw = res.shape[1]
        #res = img3[450:600,0:1280]
        #roi = img[0:720,0:1280]
        res = cv2.GaussianBlur(res, (3, 3), 0)
        #res = cv2.medianBlur(res,3)
        cv2.imshow("res", res)
        gray = cv2.cvtColor(res, cv2.COLOR_BGR2GRAY)
        cv2.imshow("gray", gray)
        edges = cv2.Canny(gray, 20,80)
        #cv2.imshow("canny", edges)

        lines = cv2.HoughLinesP(edges,1,np.pi/180,100,minLineLength=100,maxLineGap=400)
        t2 = time.time()
        print(f'T2 Done. ({t2 - t1:.3f}s)')
        if lines is None:
            return None
        for line in lines:
            x1,y1,x2,y2 = line[0]
            dy1 = y1 - y2
            dx1 = x1 - x2
            angle = math.atan2(dy1, dx1)
            angle = float(angle * 180 / math.pi)
            if abs(abs(angle) - 90) <= 10:       
                data.append([angle,x1,y1,x2,y2])
        if len(data) == 0:
            return None

        for point in data:
            angle,x1,y1,x2,y2 = point
            ptIntrsect = calculateLineIntersection((0,int(rimgh/2)),(rimgw,int(rimgh/2)),(x1,y1),(x2,y2))
            d = int(ptIntrsect[0] - int(rimgw/2))
            print(d)
            if abs(d) >= 20:
                ptData.append([d,angle,ptIntrsect[0]+400,ptIntrsect[1]+200])
                b = random.randint(0, 255)
                g = random.randint(0, 255)
                r = random.randint(0, 255)
                cv2.line(res,(x1,y1),(x2,y2),(b,g,r),2)

        if len(ptData) == 0:
            return None

        ptData = np.array(ptData)
        ptDataSort = sortMultiDimensionalArray(ptData)
        ptlen = len(ptData)
        if ptDataSort[0][0] > 0 or ptDataSort[ptlen - 1][0] < 0:
            return None

        for i in range(ptlen):
            for j in range(ptlen):
                if abs(abs(ptDataSort[i][0]) - ptDataSort[ptlen - j - 1][0]) <= 20:
                    x1 = int(ptDataSort[i][2])
                    y1 = int(ptDataSort[i][3])
                    a1 = ptDataSort[i][1]
                    z1 = searchMidDepth(depth_color,x1-50,y1)
                    x2 = int(ptDataSort[ptlen - j - 1][2])
                    y2 = int(ptDataSort[ptlen - j - 1][3])
                    a2 = ptDataSort[ptlen - j - 1][1]
                    z2 = searchMidDepth(depth_color,x2+50,y2)
                    cv2.circle(img,(x1,y1), 3, (0, 125, 255), -1)
                    cv2.circle(img,(x2,y2), 3, (0, 125, 255), -1)                    
                    boxFlipData.append([x1,y1,z1,a1])
                    boxFlipData.append([x2,y2,z2,a2])
                    cv2.imshow("img_pt", img)
                    cv2.waitKey(1)
                    return boxFlipData
                if abs(ptDataSort[i][0]) < ptDataSort[ptlen - j - 1][0]:
                    continue
                else:
                    break
        return None
        
    def putVis(self,img_depth ,img_color):
        ConfigGS.VisResult = 0
        roi4 = img_color[360-110:360+110, 640-110:640+110]
        roi2 = img_depth[360-110:360+110, 640-110:640+110]
        imgh = roi2.shape[0]
        imgw = roi2.shape[1]
        roi3  = np.zeros((imgh,imgw),np.uint8)
        roi3 = np.where(roi2 <= 400,125,roi3)
        roi3 = np.where(roi2 >= 900,125, roi3)
        cv2.imshow('roi4', roi4)
        cv2.imshow('roi3', roi3)
        ConfigGS.hight = (roi3 == 0).sum()
        ConfigGS.VisResult = 1

    def tubeInplace(self,img_depth ,img_color,pos,spindlesHeight,deptH):
        imgH = img_depth.shape[0]
        imgW = img_depth.shape[1]
        mask = np.zeros((imgH,imgW),dtype=np.uint8) 
        mask.fill(255)
        grey_color = 0

        mask = np.where(img_depth >= (deptH + 80), grey_color, mask)
        mask = np.where(img_depth <= (deptH - 50), grey_color, mask)
        x,y,r = pos
        ymin = y
        ymax = y + r if y + r <= imgH else imgH-1
        xmin = x - r if x - r >= 0 else 0
        xmax = x + r if x + r <= imgW else imgW-1
        maskroi = mask[ymin:ymax,xmin:xmax]
        maskBlackS = len(maskroi.astype(np.int8)[maskroi==255])
        print(f"maskroi = {maskBlackS} , {(xmax - xmin)*(ymax - ymin)*0.1}")
        cv2.imshow("maskroi",maskroi)
        cv2.waitKey(1)
        minS = (xmax - xmin)*(ymax - ymin)*0.1
        
        if maskBlackS >= minS:
            return True
        else:
            return False
         
    def getSingleSpindlePostion0x85(self,img_depth ,img_color,diameter,innerD,deptH = 400 ):
        i = []
        midD = innerD
        ConfigGS.VisResult = 0
        ConfigGS.circle={'x':0,'y':0,'z': 0}
        a = 0
        #imgH = img_depth.shape[0]
        #imgW = img_depth.shape[1]
        #mask = np.zeros((imgH,imgW),dtype=np.uint8) 
        #mask.fill(255)
        #grey_color = 0
        #mask = np.where(img_depth >= (deptH + 300), grey_color, mask)
        #mask = np.where(img_depth <= (deptH - 300), grey_color, mask)
        #se = cv2.getStructuringElement(cv2.MORPH_RECT, (50, 50))
        #mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, se)           
            
        #img = cv2.bitwise_and(img_color,img_color,mask = mask)

        pxTL = [-int(diameter/2),-int(diameter/2)]
        pxBR = [int(diameter/2),int(diameter/2)]
        ptTL = rs.rs2_project_point_to_pixel(self.depth_intrin,[pxTL[0],pxTL[1],deptH])
        ptBR = rs.rs2_project_point_to_pixel(self.depth_intrin,[pxBR[0],pxBR[1],deptH])
        dToPix = int(abs(ptTL[0] - ptBR[0]))
        rPix = int(dToPix / 2)
        innerR = innerD / diameter * rPix
        innerR5mm = int(innerR * 2 / innerD * 5)
        innerR10mm = int(innerR * 2 / innerD * 10)
        print(f'rPix = {rPix} innerR = {innerR} innerR10mm = {innerR10mm}')
        innerR15mm = int(innerR * 2 / innerD * 15)
        pos = None
        try:
            try:
                showImg,resultBoxs = self.yolov8Detector(img_color,"mid")
                if resultBoxs is not None:
                    #for resultBox in resultBoxs:
                    x, y, w, h = resultBoxs[:4]
                    #[px,py,pr]
                    pos = [int(x + w / 2),int(y + h / 2),int((w + h) / 4) ]
                    #if abs((w + h) / 4 / innerR - 1) <= 0.20:
                    if abs((w + h) / 4 - innerR) <= innerR5mm:                    
                        ConfigGS.VisResult = 1
                        #return True,pos
                        print('----------------------------------')
                        return dToPix,showImg,pos,pos
                    else:
                        pos = None
            except Exception as e:
                ConfigGS.log.logger.info("yolov8Detector Error:" + str(e.args))
                pos = None
                #return dToPix,showImg,0,0
                #return dToPix,showImg,0,0
        
            for times in range(0,1):
                radiusX = int(1.8*dToPix)
                radiusY = int(1.8*dToPix)
                #if diameter < 150:
                #    radius = int(dToPix * 0.75)
                #    midD = 55
                if radiusY >= 360:
                    radiusY = 360 - 1
                if radiusX >= 640:
                    radiusX = 640 - 1
                roi = img_color[360-radiusY:360+radiusY, 640-radiusX:640+radiusX]
                roih = roi.shape[0]
                roiw = roi.shape[1]
                cv2.imshow('roi_r', roi)
                img3 = cv2.inRange(roi,  np.array([0, 0, 0]),  np.array([255, 255, 255]))
                res = cv2.bitwise_and(roi,roi, mask= img3)
                #cv2.imshow('res', res)
                roi_color2 = cv2.GaussianBlur(res, (5, 5), 0)
                hsv = cv2.cvtColor(res,cv2.COLOR_BGR2HSV)
                h, s, v = cv2.split(hsv)
                gray = cv2.cvtColor(roi_color2,cv2.COLOR_BGR2GRAY)

                #dst = cv2.equalizeHist(gray)
                cv2.imshow('dst', gray)
                #Blur = cv2.GaussianBlur(dst, (9, 9), 0)
                #cv2.imshow('dst', Blur)
                rPix = int(dToPix / 2)
                midRPix = int(dToPix * midD / diameter / 2)
                print(midRPix)
                #midCir = cv2.HoughCircles(dst, cv2.HOUGH_GRADIENT, 1, 600, param1=60, param2=20, minRadius=int(midRPix*0.85),maxRadius=int(midRPix*1.15))
                #circles = cv2.HoughCircles(gray, cv2.HOUGH_GRADIENT, 1, 150, param1=60, param2=20, minRadius=(rPix - 10),maxRadius=(rPix + 10))
                circles1 = cv2.HoughCircles(gray, cv2.HOUGH_GRADIENT, 1, midRPix, param1=60, param2=20, minRadius=(midRPix - innerR5mm),maxRadius=(midRPix + innerR5mm))
                if circles1 is None:
                    print('5mm is none')
                    circles1 = cv2.HoughCircles(gray, cv2.HOUGH_GRADIENT, 1, midRPix, param1=60, param2=20, minRadius=(midRPix - innerR15mm),maxRadius=(midRPix + innerR15mm))

                if circles1 is not None:
                    

                    circles = circles1[0,:,:]
                    circles = np.uint16(np.around(circles))
                    roiMidPt = [int(roiw /2),int(roih /2)]

                    minMidD = 9999
                    midCir = [0,0]
                    for i in circles[:]: 
                        dMid = calDist(roiMidPt,(i[0],i[1]))
                        cv2.circle(res,(i[0],i[1]),i[2],(255,0,0),5)
                        if dMid < minMidD:
                            minMidD = dMid
                            midCir = [int(i[0]),int(i[1]),int(i[2])]
                    i = midCir
                    #for i in circles[:]: 
                    if abs(i[0]- roiw/2) <= (roiw/2) and abs(i[1]- roih/2) <= (roih/2):
                        midAdd = int(midRPix * 0.8)
                        print('++')
                        if i[1] - midRPix/2 - midAdd < 0 or i[1] + midRPix/2 + midAdd >= 720 or i[0]- midRPix/2 - midAdd < 0 or i[0] + midRPix/2 + midAdd >= 1280:
                            print('+++')
                            return dToPix,res,0,0
                        #roiMid = v[i[1] - midRPix - midAdd:i[1] + midRPix + midAdd,i[0]- midRPix - midAdd:i[0] + midRPix + midAdd]
                        print('++++')
                        #print(f'x = {i[1] - midRPix - midAdd} : {i[1] + midRPix + midAdd} , {i[0]- midRPix - midAdd}:{i[0] + midRPix + midAdd}')
                        #edges = cv2.Canny(roiMid, 10,100)
                        
                        #cv2.imshow('edgesMid', edges)
                        #print('+++++')    
                        #cv2.imshow('roi', roiMid)
                        cv2.waitKey(1)
                        #px = 640 - radius + (i[0] - midRPix - midAdd + j[0])
                        #py = 360 - radius + (i[1] - midRPix - midAdd + j[1])
                        px = 640 - radiusX + i[0]
                        py = 360 - radiusY + i[1]
                        pr = i[2]
                        pos = [px,py,pr]
                        print(pos)
                        ConfigGS.VisResult = 1
                        print('+++++++++++++++++++++++++')
                        return dToPix,res,pos,pos

            return dToPix,res,0,0
        except Exception as e:
            ConfigGS.log.logger.info("0x85 Error:" + str(e.args))
            return dToPix,showImg,0,0
        
    def regionalDepthGet(self, depthImg, roi, depthRange, percentileRange=(0.1, 0.3)):
        try:
            depthRoi = depthImg[roi[0][1]:roi[1][1], roi[0][0]:roi[1][0]]
            depthMask = (depthRoi > depthRange[0]) & (depthRoi < depthRange[1])
            depthRoiScaled = depthRoi[depthMask] * 1
            depthList = np.array(depthRoiScaled)
            listLength = len(depthList)
            start = int(listLength * percentileRange[0])
            end = int(listLength * percentileRange[1])
            depthList = np.sort(depthList)[start:end]
            if math.isnan(np.mean(depthList)):
                return None,0
            else:
                return int(np.mean(depthList)),listLength
        except:
            return None,0
    
    def twoRegionalDepthGet(self, depthImg, posL, posR, sideLength, depthRange):
        try:
            depthRoiL = depthImg[posL[1]-sideLength:posL[1]+sideLength, posL[0]-sideLength:posL[0]+sideLength]
            depthRoiR = depthImg[posR[1]-sideLength:posR[1]+sideLength, posR[0]-sideLength:posR[0]+sideLength]
            depthMaskL = (depthRoiL > depthRange[0]) & (depthRoiL < depthRange[1])
            depthMaskR = (depthRoiR > depthRange[0]) & (depthRoiR < depthRange[1])
            depthRoiScaledL = depthRoiL[depthMaskL] * 1
            depthRoiScaledR = depthRoiR[depthMaskR] * 1
            depthRoiScaled =  np.append(depthRoiScaledL, depthRoiScaledR)
            depthList = np.array(depthRoiScaled)
            listLength = len(depthList)
            depthList = np.sort(depthList)[int(listLength * 0.1):int(listLength * 0.3)]
            if math.isnan(np.mean(depthList)):
                return None
            else:
                return int(np.mean(depthList))
        except:
            return None
    
    def getSingleSpindlePostion(self,img_depth ,img_color,diameter,innerD,deptH = 400 ):
        i = []
        midD = innerD
        ConfigGS.VisResult = 0
        ConfigGS.circle={'x':0,'y':0,'z': 0}
        a = 0
        imgH = img_depth.shape[0]
        imgW = img_depth.shape[1]
        #mask = np.zeros((imgH,imgW),dtype=np.uint8) 
        #mask.fill(255)
        #grey_color = 0
        #mask = np.where(img_depth >= (deptH + 300), grey_color, mask)
        #mask = np.where(img_depth <= (deptH - 300), grey_color, mask)
        #se = cv2.getStructuringElement(cv2.MORPH_RECT, (50, 50))
        #mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, se)           
            
        #img = cv2.bitwise_and(img_color,img_color,mask = mask)

        pxTL = [-int(diameter/2),-int(diameter/2)]
        pxBR = [int(diameter/2),int(diameter/2)]
        ptTL = rs.rs2_project_point_to_pixel(self.depth_intrin,[pxTL[0],pxTL[1],deptH])
        ptBR = rs.rs2_project_point_to_pixel(self.depth_intrin,[pxBR[0],pxBR[1],deptH])
        dToPix = int(abs(ptTL[0] - ptBR[0]))
        rPix = int(dToPix / 2)
        innerR = innerD / diameter * rPix
        try:
            showImg,resultBoxs = self.yolov8Detector(img_color,"mid")
            #cv2.imshow('img_mid', showImg)
            #cv2.waitKey(1)
            if resultBoxs is not None:
                #ConfigGS.log.logger.info(f"lenbox = {len(resultBoxs)}")
                #for resultBox in resultBoxs:
                x, y, w, h = resultBoxs[:4]
                #[px,py,pr]
                depth_z, _ = self.regionalDepthGet(
                    img_depth,
                    [[int(x), int(y)], [int(x + w), int(y + h)]],
                    [deptH - 50, deptH + 50],
                    (0.1, 0.2),
                )
                pos = [
                    int(x + w / 2),
                    int(y + h / 2),
                    int((w + h) / 4),
                    int(depth_z if depth_z is not None else deptH),
                ]
                ConfigGS.log.logger.info(f"pos = {pos} resultBoxs = {resultBoxs} innerR = {innerR}")
                if abs((w + h) / 4 / innerR - 1) <= 0.4:
                    # deptH 使用毫米，与任务坐标输出的物距保持一致。
                    # 在同一深度平面反投影，限制相对画面中心的 X/Y 偏差各不超过 8cm。
                    center_point = rs.rs2_deproject_pixel_to_point(
                        self.depth_intrin, [imgW / 2, imgH / 2], deptH)
                    target_point = rs.rs2_deproject_pixel_to_point(
                        self.depth_intrin, [pos[0], pos[1]], deptH)
                    offset_x_mm = abs(target_point[0] - center_point[0])
                    offset_y_mm = abs(target_point[1] - center_point[1])
                    ConfigGS.log.logger.info(
                        f"单纱锭中心偏差 X={offset_x_mm:.2f}mm Y={offset_y_mm:.2f}mm 限制=80mm")
                    if offset_x_mm <= 80.0 and offset_y_mm <= 80.0:
                        ConfigGS.VisResult = 1
                        #return True,pos
                        return dToPix,showImg,pos,pos
            else:
                ConfigGS.log.logger.info(f"lenbox = 0")
            return dToPix,showImg,0,0
        except Exception as e:
            ConfigGS.log.logger.info("yolov8Detector Error:" + str(e.args))
            return dToPix,showImg,0,0
        for times in range(0,1):
            radius = int(dToPix * 0.85)
            if diameter < 150:
                radius = int(dToPix * 0.75)
                midD = 55
            if radius >= 360:
                radius = 360 - 1
            roi = img_color[360-radius:360+radius, 640-radius:640+radius]
            roih = roi.shape[0]
            roiw = roi.shape[1]
            cv2.imshow('roi_r', roi)
            img3 = cv2.inRange(roi,  np.array([0, 0, 0]),  np.array([255, 255, 255]))
            res = cv2.bitwise_and(roi,roi, mask= img3)
            #cv2.imshow('res', res)
            roi_color2 = cv2.GaussianBlur(res, (5, 5), 0)
            hsv = cv2.cvtColor(res,cv2.COLOR_BGR2HSV)
            h, s, v = cv2.split(hsv)
            #roi_color2 = cv2.GaussianBlur(roi_color2, (3, 3), 0)
            #roi_color2 = cv2.GaussianBlur(roi_color2, (3, 3), 0)
            #roi_color2 = cv2.GaussianBlur(roi_color2, (3, 3), 0)
            #roi_color2_dst = np.uint8(np.clip((2.0 * roi_color2 - 150), 0, 255))
            gray = cv2.cvtColor(roi_color2,cv2.COLOR_BGR2GRAY)
            #gray = cv2.cvtColor(roi_color2,cv2.COLOR_BGR2GRAY)
            #clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(4,4))
            #contrast = clahe.apply(gray)            
            #cv2.imshow('contrast',contrast)

            #clahe2 = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8,8))
            #contrast2 = clahe2.apply(gray)            
            #cv2.imshow('contrast2',contrast2)


            #clahe3 = cv2.createCLAHE(clipLimit=4.0, tileGridSize=(5,5))
            #contrast3 = clahe3.apply(gray)            
            #cv2.imshow('contrast3',contrast3)

            #clahe4 = cv2.createCLAHE(clipLimit=8.0, tileGridSize=(8,8))
            #contrast4 = clahe4.apply(gray)            
            #cv2.imshow('contrast4',contrast4)

            #edges = cv2.Canny(contrast, 10,100)
            ##gray = cv2.cvtColor(res,cv2.COLOR_BGR2GRAY)
            #cv2.imshow('gray', gray)
            dst = cv2.equalizeHist(gray)
            cv2.imshow('dst', dst)
            Blur = cv2.GaussianBlur(dst, (9, 9), 0)

            #cv2.imshow('Blur', Blur)
            #edges = cv2.Canny(dst, 20,80)
            #cv2.imshow('edges', edges)
            rPix = int(dToPix / 2)
            midRPix = int(dToPix * midD / diameter / 2)
            print(midRPix)
            #midCir = cv2.HoughCircles(dst, cv2.HOUGH_GRADIENT, 1, 600, param1=60, param2=20, minRadius=int(midRPix*0.85),maxRadius=int(midRPix*1.15))
            #circles = cv2.HoughCircles(gray, cv2.HOUGH_GRADIENT, 1, 150, param1=60, param2=20, minRadius=(rPix - 10),maxRadius=(rPix + 10))
            circles1 = cv2.HoughCircles(v, cv2.HOUGH_GRADIENT, 1, dToPix, param1=60, param2=20, minRadius=(rPix - 10),maxRadius=(rPix + 10))
            if circles1 is None:
                circles1 = cv2.HoughCircles(dst, cv2.HOUGH_GRADIENT, 1, dToPix, param1=60, param2=20, minRadius=(rPix - 10),maxRadius=(rPix + 10))
            #circles1 = cv2.HoughCircles( Blur,cv2.HOUGH_GRADIENT,1,600,param1 = 60,param2 = 20,minRadius = 80,maxRadius = 110)
            #circles1 = cv2.HoughCircles( gray,cv2.HOUGH_GRADIENT,1,600,param1 = 60,param2 = 20,minRadius = 100,maxRadius =120)
            if circles1 is not None:
                circles = circles1[0,:,:]
                circles = np.uint16(np.around(circles))
                roiMidPt = [int(roiw /2),int(roih /2)]

                minMidD = 9999
                midCir = [0,0]
                for i in circles[:]: 
                    dMid = calDist(roiMidPt,(i[0],i[1]))
                    cv2.circle(res,(i[0],i[1]),i[2],(255,0,0),5)
                    if dMid < minMidD:
                        minMidD = dMid
                        midCir = [int(i[0]),int(i[1]),int(i[2])]
                i = midCir
                #for i in circles[:]: 
                if abs(i[0]- roiw/2) <= (roiw/3) and abs(i[1]- roih/2) <= (roih/3):
                    midAdd = int(midRPix * 0.8)
                    if i[1] - midRPix - midAdd < 0 or i[1] + midRPix + midAdd >= 720 or i[0]- midRPix - midAdd < 0 or i[0] + midRPix + midAdd >= 1280:
                        return radius,res,0,0
                    roiMid = v[i[1] - midRPix - midAdd:i[1] + midRPix + midAdd,i[0]- midRPix - midAdd:i[0] + midRPix + midAdd]
                    edges = cv2.Canny(roiMid, 10,100)
                    cv2.imshow('edgesMid', edges)
                        
                    #cv2.imshow('roi', roiMid)
                    cv2.waitKey(1)
                    #px = 640 - radius + (i[0] - midRPix - midAdd + j[0])
                    #py = 360 - radius + (i[1] - midRPix - midAdd + j[1])
                    px = 640 - radius + i[0]
                    py = 360 - radius + i[1]
                    pr = i[2]
                    pos = [px,py,pr]
                    print(pos)
                    ConfigGS.VisResult = 1
                    return radius,res,pos,pos

                    if diameter > 150:  
                        midCir = cv2.HoughCircles(roiMid, cv2.HOUGH_GRADIENT, 1, 600, param1=60, param2=20, minRadius=int(midRPix*0.9),maxRadius=int(midRPix*1.35))
                    else:
                        midCir = cv2.HoughCircles(roiMid, cv2.HOUGH_GRADIENT, 1, 600, param1=60, param2=20, minRadius=int(midRPix*0.9),maxRadius=int(midRPix*1.35))
                    if midCir is not None:
                        midCirs = midCir[0,:,:]
                        midCirs = np.uint16(np.around(midCirs))
                        for j in midCirs[:]: 
                            cv2.circle(roiMid,(j[0],j[1]),j[2],(255,0,0),5)
                            cv2.circle(roiMid,(j[0],j[1]),2,(255,0,255),10)
                            cv2.rectangle(roiMid,(j[0]-j[2],j[1]-j[2]),(j[0]+j[2],j[1]+j[2]),(255,255,0),5)
                            #cv2.circle(roi,(i[0],i[1]),i[2],(255,0,0),5)
                            #cv2.circle(roi,(i[0],i[1]),2,(255,0,255),10)
                            #cv2.rectangle(roi,(i[0]-i[2],i[1]-i[2]),(i[0]+i[2],i[1]+i[2]),(255,255,0),5)
                            cv2.imshow('roi', roiMid)
                            cv2.waitKey(1)
                            px = 640 - radius + (i[0] - midRPix - midAdd + j[0])
                            py = 360 - radius + (i[1] - midRPix - midAdd + j[1])
                            #px = 640 - radius + i[0]
                            #py = 360 - radius + i[1]
                            pr = j[2]
                            
                            d = calDist([px,py],(pos[0],pos[1]))
                            if d >= 35 :
                                continue
                            pos2 = [px,py,pr]
                            ConfigGS.VisResult = 1
                            return radius,res,pos,pos2
        return radius,res,0,0


    #0x85 识别全局纱锭坐标
    def getAllSpindlePostion(self,img_depth ,img_color ,diameter,innerD,spindlZ,midD = 60):
        ConfigGS.VisResult = 0
        boxs = []
        count = 0
        minR = int(diameter / 2 - 15)
        maxR = int(diameter / 2 + 15)
        pxTL = [-int(diameter/2),-int(diameter/2)]
        pxBR = [int(diameter/2),int(diameter/2)]
        ptTL = rs.rs2_project_point_to_pixel(self.depth_intrin,[pxTL[0],pxTL[1],spindlZ])
        ptBR = rs.rs2_project_point_to_pixel(self.depth_intrin,[pxBR[0],pxBR[1],spindlZ])
        dToPix = int(abs(ptTL[0] - ptBR[0]))
        rPix = int(dToPix / 2)
        midRPix = int(dToPix * midD / diameter / 2)
        midAdd = int(midRPix * 0.8)
        innerR = innerD / diameter * rPix
        minX,maxX,minY,maxY = 200,1050,80,680
        print("reaToRect(img,minX,minY,maxX,maxY)")
        img = img_color.copy()
        #imgRoi = areaToRect(img,minX,minY,maxX,maxY)
        imgRoi = img.copy()
        cv2.imshow('imgRoi', imgRoi)
        cv2.waitKey(1)
        try:
            print("yolov8Detector")
            showImg,resultBoxs = self.yolov8Detector(imgRoi,"all")
            """
            ConfigGS.outsideD, ConfigGS.innerD
            ConfigGS.objectD = ConfigGS.testParam['objectD']
            ConfigGS.spindlesHeight = ConfigGS.testParam['spindlesHeight']
            """
            
            print("yolov8Detector-")
            if resultBoxs is not None:
                corner_half_w = 0
                corner_half_h = 0
                if ConfigGS.spindlesHeight <= 160:
                    corner_half_mm = 12.5
                    corner_pt_l = rs.rs2_project_point_to_pixel(self.depth_intrin, [-corner_half_mm, 0, spindlZ])
                    corner_pt_r = rs.rs2_project_point_to_pixel(self.depth_intrin, [corner_half_mm, 0, spindlZ])
                    corner_pt_t = rs.rs2_project_point_to_pixel(self.depth_intrin, [0, -corner_half_mm, spindlZ])
                    corner_pt_b = rs.rs2_project_point_to_pixel(self.depth_intrin, [0, corner_half_mm, spindlZ])
                    corner_half_w = max(int(round(abs(corner_pt_r[0] - corner_pt_l[0]) / 2)), 1)
                    corner_half_h = max(int(round(abs(corner_pt_b[1] - corner_pt_t[1]) / 2)), 1)

                for resultBox in resultBoxs:
                    x, y, w, h = resultBox[:4]
                    #[px,py,pr]
                    pos = [int(x + w / 2),int(y + h / 2),int((w + h) / 4) ]
                    
                    if abs((w + h) / 4 / innerR - 1) <= 0.8:
                        if ConfigGS.spindlesHeight <= 160:
                            corner_count = _count_corner_regions_above_depth(
                                img_depth,
                                resultBox,
                                corner_half_w,
                                corner_half_h,
                                ConfigGS.objectD + 50,
                            )
                            if corner_count > 1:
                                print("------------------depthpos-----------------:",pos, corner_count)
                                continue
                        ConfigGS.VisResult = 1
                        boxs.append(pos)
                        print("------------------pos---------------------:",pos)
                    else:
                        print("------------------erpos-------------------:",pos)
                if ConfigGS.VisResult == 1:
                    boxs=np.array(boxs)
                    #L = (boxs[:, 0]/10)**2 + (boxs[:, 1]/10)**2
                    ## 使用 argsort() 函数得到按照L值从大到小排序的索引
                    #sorted_indices = np.argsort(L)
                    ## 根据排序后的索引重新排序数组
                    #sorted_boxs = boxs[sorted_indices]
                    boxs = np.int16(np.around(boxs))
                    L = (boxs[:, 0]/10)**2 + (boxs[:, 1]/10)**2
                    # 使用 argsort() 函数得到按照L值从大到小排序的索引
                    sorted_indices = np.argsort(L)

                    # 根据排序后的索引重新排序数组
                    sorted_circles = boxs[sorted_indices]

                    startPt = sorted_circles[0]
                    sortedCirPt = sorted(sorted_circles, key=lambda x: abs(x[0] - startPt[0]))
                    sortedCirPtWithDistance = [(x,y,r, abs(np.round(x - startPt[0],1))) for x,y,r in sortedCirPt]

                    resultSortedCirPt = [(startPt[0],startPt[1],startPt[2],0)]
                    cirPtSet = []
            
                    i = 1
                    while i < len(sortedCirPtWithDistance):
                        x,y,r,d = sortedCirPtWithDistance[i]
                        cirPtSet.append(sortedCirPtWithDistance[i])
                        i += 1
    
                        while i < len(sortedCirPtWithDistance) and abs(sortedCirPtWithDistance[i][3] - d) <= rPix:
                            cirPtSet.append(sortedCirPtWithDistance[i])
                            i += 1
                            cirPtSet = sorted(cirPtSet, key=lambda x: x[1], reverse=False)
                        if len(cirPtSet) != 0:
                            resultSortedCirPt = resultSortedCirPt + cirPtSet
                            cirPtSet = []
                    i = 0
                    while i <= len(resultSortedCirPt) - 1:
                        j = i + 1
                        while j < (len(resultSortedCirPt)):
                            d = np.round(np.sqrt((resultSortedCirPt[i][0] - resultSortedCirPt[j][0])**2 + (resultSortedCirPt[i][1] - resultSortedCirPt[j][1])**2), 1)
                            if d <= innerR:
                                del resultSortedCirPt[j]
                            else:
                                j = j + 1
                        if j >= (len(resultSortedCirPt)):
                            i = i + 1

                    return True,resultSortedCirPt
                # return showImg,pos,pos
            return False,None
            # else:
            #     ConfigGS.VisResult = 0
            #     return showImg,None,None
        except Exception as e:
            ConfigGS.log.logger.info("yolov8Detector Error:" + str(e.args))
            return False,None

        hsv = cv2.cvtColor(img,cv2.COLOR_BGR2HSV)
        h, s, v = cv2.split(hsv)

        img = cv2.GaussianBlur(img, (5, 5), 0)
        cv2.imshow('v',v)
        v = areaToRect(v,minX,minY,maxX,maxY)
        cv2.imshow('edges', v)

        #circles = cv2.HoughCircles(gray, cv2.HOUGH_GRADIENT, 1, 150, param1=60, param2=20, minRadius=(rPix - 10),maxRadius=(rPix + 10))
        circles = cv2.HoughCircles(v, cv2.HOUGH_GRADIENT, 1, int(dToPix*0.8), param1=60, param2=20, minRadius=(rPix - 10),maxRadius=(rPix + 10))
        if circles is not None:
            circle = circles[0,:,:]
            circle = np.uint16(np.around(circle))
            L = (circle[:, 0]/10)**2 + (circle[:, 1]/10)**2
            # 使用 argsort() 函数得到按照L值从大到小排序的索引
            sorted_indices = np.argsort(L)

            # 根据排序后的索引重新排序数组
            sorted_circles = circle[sorted_indices]
            i = 0
            result_circles = []
            for (x, y, r) in sorted_circles:
                if x > maxX or x < minX or y > maxY or y < minY:
                    continue
                if (x - 0.8 * rPix) < minX or (x + 0.8 * rPix) > maxX or (y - 0.8 * rPix) < minY or (y + 0.8 * rPix) > maxY:
                    continue
                roiMid = v[y - midRPix - midAdd:y + midRPix + midAdd,x - midRPix - midAdd:x + midRPix + midAdd]
                edges = cv2.Canny(roiMid, 10,100)
                midCir = cv2.HoughCircles(roiMid, cv2.HOUGH_GRADIENT, 1, 600, param1=60, param2=20, minRadius=int(midRPix*0.9),maxRadius=int(midRPix*1.35))
                midCirResult = None
                if midCir is not None:
                    midCirs = midCir[0,:,:]
                    midCirs = np.uint16(np.around(midCirs))
                    for j in midCirs[:]: 
                        cv2.circle(roiMid,(j[0],j[1]),j[2],(255,0,0),5)
                        cv2.circle(roiMid,(j[0],j[1]),2,(255,0,255),10)
                        cv2.rectangle(roiMid,(j[0]-j[2],j[1]-j[2]),(j[0]+j[2],j[1]+j[2]),(255,255,0),5)
                        px = x - midRPix - midAdd + j[0]
                        py = y - midRPix - midAdd + j[1]
                        midCirResult = [px,py,r,0]
                if midCirResult is None:
                    continue
                i+=1
                #cir = [x,y,r]
                cv2.imshow('edgesMid', roiMid)
                result_circles.append(midCirResult)
                cv2.putText(img, str(i),(int(x), int(y)), cv2.FONT_HERSHEY_SIMPLEX,
                                        0.65, (255, 255, 0), 2)
                #cv2.circle(img, (x, y), r, (0, 255, 0), 4)
                cv2.circle(img, (x, y), 3, (0, 0, 255), -1)
            cv2.circle(img, (1000, 629), 3, (0, 0, 255), -1)
            cv2.circle(img, (253, 146), 3, (0, 0, 255), -1)
            #if x > 1000 or x < 253 or y > 629 or y < 146:

            cv2.rectangle(img,(minX,minY),(maxX,maxY),(255,255,0),5)
            #cv2.imshow("Circle Detection2", img)
            cv2.waitKey(1)
            ConfigGS.VisResult = 1
            return True,result_circles
        else:
            return False,None
    def getImgMask(self,depth_color,img_color,imgMaskOri,d,addD = 10,w = 680, h = 340, depth = 500, spindleH = 100):
        imgh = depth_color.shape[0]
        imgw = depth_color.shape[1]
        imgMask = np.zeros((imgh,imgw),np.uint8)
        imgMask = np.where(((depth - spindleH // 2) < depth_color) & ((depth + spindleH // 2) > depth_color) ,125 ,imgMask)
        ret, binary = cv2.threshold(imgMask, 25, 255, cv2.THRESH_BINARY)
        
        imgMaskOri = cv2.bitwise_or(imgMaskOri, binary, dst=None, mask=None)
        return imgMaskOri

    def getLocationGrid(self, d, addD = 15, w = 680, h = 340, depth = 500):
        
        d += addD
        # if w <= 680:
        #     w = 360 + d
        #     if w >= 680:
        #         w = 680
        if ConfigGS.visualType == 1:

            wCnt = w // d

            hCnt = h // d
            addY = 0
            startPointMm = [- int(d * wCnt / 2) + int(d / 2),- int(d * hCnt / 2) + int(d / 2) - addY]
            startPonitPix = rs.rs2_project_point_to_pixel(self.depth_intrin,[startPointMm[0],startPointMm[1],depth])

            #startPonitPix[1] = startPonitPix[1]
            pxTL = [-int(d * wCnt / 2 ),-int(d * hCnt / 2 ) - addY]
            pxBR = [int(d * wCnt / 2 ),int(d * hCnt / 2 ) - addY]
            ptTL = rs.rs2_project_point_to_pixel(self.depth_intrin,[pxTL[0],pxTL[1],depth])
            ptBR = rs.rs2_project_point_to_pixel(self.depth_intrin,[pxBR[0],pxBR[1],depth])
            deepPtTL = rs.rs2_project_point_to_pixel(self.depth_intrin,[pxTL[0],pxTL[1],depth + ConfigGS.spindlesHeight])
            deepPtBR = rs.rs2_project_point_to_pixel(self.depth_intrin,[pxBR[0],pxBR[1],depth + ConfigGS.spindlesHeight])

            dToPix = int(abs(ptTL[0] - ptBR[0]) / wCnt)
            pDToPix = (dToPix / d)
            pixSub = int(10 * pDToPix)
            locationGrid = []
            locationGridPix = []
            for i in range(0,hCnt):
                for j in range(0,wCnt):
                    rectangleStartX = int(ptTL[0]) + j * dToPix
                    rectangleStartY = int(ptTL[1]) + i * dToPix
                    element = {'x':(startPointMm[0] + j * d)*10,'y':(startPointMm[1] + i * d)*10,'z': depth*10,'ptx':rectangleStartX,'pty':rectangleStartY,'ptd': dToPix,'ptcnt': 0}
                    locationGrid.append(element)
            drawPt = [int(deepPtTL[0]),int(deepPtTL[1]),int(deepPtBR[0]),int(deepPtBR[1])]
            return locationGrid,drawPt
        else:
            wCnt = w // d
            w_d = w // wCnt
            hCnt = h // d
            addY = 0
            startPointMm = [- int(w_d * wCnt / 2) + int(w_d / 2),- int(d * hCnt / 2) + int(d / 2) - addY]
            startPonitPix = rs.rs2_project_point_to_pixel(self.depth_intrin,[startPointMm[0],startPointMm[1],depth])

            #startPonitPix[1] = startPonitPix[1]
            pxTL = [-int(w_d * wCnt / 2 ),-int(d * hCnt / 2 ) - addY]
            pxBR = [int(w_d * wCnt / 2 ),int(d * hCnt / 2 ) - addY]
            ptTL = rs.rs2_project_point_to_pixel(self.depth_intrin,[pxTL[0],pxTL[1],depth])
            ptBR = rs.rs2_project_point_to_pixel(self.depth_intrin,[pxBR[0],pxBR[1],depth])
            deepPtTL = rs.rs2_project_point_to_pixel(self.depth_intrin,[pxTL[0],pxTL[1],depth + ConfigGS.spindlesHeight])
            deepPtBR = rs.rs2_project_point_to_pixel(self.depth_intrin,[pxBR[0],pxBR[1],depth + ConfigGS.spindlesHeight])

            dToPix = int(abs(ptTL[0] - ptBR[0]) / wCnt)
            dToPix_y = int(abs(ptTL[1] - ptBR[1]) / hCnt)
            pDToPix = (dToPix / w_d)
            pixSub = int(10 * pDToPix)
            locationGrid = []
            locationGridPix = []
            for i in range(0,hCnt):
                for j in range(0,wCnt):
                    rectangleStartX = int(ptTL[0]) + j * dToPix
                    rectangleStartY = int(ptTL[1]) + i * dToPix_y
                    element = {'x':(startPointMm[0] + j * w_d)*10,'y':(startPointMm[1] + i * d)*10,'z': depth*10,'ptx':rectangleStartX,'pty':rectangleStartY,'ptd': dToPix,'ptcnt': 0}
                    locationGrid.append(element)
            drawPt = [int(deepPtTL[0]),int(deepPtTL[1]),int(deepPtBR[0]),int(deepPtBR[1])]
            return locationGrid,drawPt
    def drawLocationGrid(self, img, locationGrid, drawPt, rangeNum):
        ConfigGS.Location = []
        ConfigGS.spindlesCnt = 0
        for element in locationGrid:     
            if element['ptcnt'] >= (120 * rangeNum):
                cv2.rectangle(img,(element['ptx'], element['pty']),
                    (element['ptx'] + element['ptd'], element['pty'] + element['ptd']), (0, 0, 255), 2)
            else:
                ConfigGS.Location.append(element)
                ConfigGS.spindlesCnt += 1
                cv2.rectangle(img,(element['ptx'], element['pty']),
                    (element['ptx'] + element['ptd'], element['pty'] + element['ptd']), (255, 255, 0), 2)
            cv2.putText(img,"x:"+str(round(int(element['x'])/100, 1)), (int(element['ptx'] + int(element['ptd']/2) ),int(element['pty'] + 25)), cv2.FONT_HERSHEY_SIMPLEX, 
                0.7,(255,0,0), 1, cv2.LINE_AA)
            cv2.putText(img,"y:"+str(round(int(element['y'])/100, 1)), (int(element['ptx'] + int(element['ptd']/2)  ),int(element['pty'] + 50)), cv2.FONT_HERSHEY_SIMPLEX, 
                0.7,(255,0,0), 1, cv2.LINE_AA)
            cv2.putText(img,"z:"+str(round(int(element['z'])/100, 1)), (int(element['ptx'] + int(element['ptd']/2) ),int(element['pty'] + 75)), cv2.FONT_HERSHEY_SIMPLEX, 
                0.7,(255,0,0), 1, cv2.LINE_AA)
            cv2.putText(img,"cnt:"+str(element['ptcnt']), (int(element['ptx'] + int(element['ptd']/2) ),int(element['pty'] + 100)), cv2.FONT_HERSHEY_SIMPLEX, 
                0.7,(255,0,0), 1, cv2.LINE_AA)
        cv2.rectangle(img,(drawPt[0], drawPt[1]),
                    (drawPt[2], drawPt[3]), (0, 0, 125), 1)


    def getPlacementPos3D(self,depth_image,color_image,grid,d,spindleH,addD = 10):

        startTime = time.time()
        
        img_depth = o3d.geometry.Image(depth_image)
        img_color = o3d.geometry.Image(color_image)
        #从彩色图、深度图创建RGBD
        rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(img_color, img_depth)
        # 创建pcd
        pcd = o3d.geometry.PointCloud.create_from_rgbd_image(rgbd,self.pinhole_camera_intrinsic)
    
        endTime = time.time()
        points = np.asarray(pcd.points)

        locationGrid = []
        d += addD
        startTime111 = time.time()
        # 提前计算 min_bound 和 max_bound
        min_bounds = np.array([[element['x']/10000 - d/2/1000, element['y']/10000 - d/2/1000, element['z']/10000 - 0.08] for element in grid])
        max_bounds = np.array([[element['x']/10000 + d/2/1000, element['y']/10000 + d/2/1000, element['z']/10000 + spindleH/1000 - 0.08] for element in grid])
        #print(f"usetime4 = {int((time.time() - endTime)*1000)}")
        #endTime = time.time()
        for i, element in enumerate(grid):
            min_bound = min_bounds[i]
            max_bound = max_bounds[i]

            # 使用切片操作筛选出符合条件的点
            #cropped_indices = filter_points(points, min_bound, max_bound)
            cropped_indices = np.where(((points >= min_bound) & (points <= max_bound)).all(axis=1))[0]
            #mask = np.logical_and.reduce((points >= min_bound, points <= max_bound), axis=1)
            #cropped_indices = np.where(mask)[0]
            cropped_point_cloud = pcd.select_by_index(cropped_indices)
            num_points_in_cropped_region = len(cropped_point_cloud.points)
            element['ptcnt'] += num_points_in_cropped_region
            locationGrid.append(element)
        return locationGrid
        #print(f"usetime5 = {int((time.time() - startTime111)*1000)}")
        #startTime111 = time.time()
        # for element in grid:
        #     #element['x'] 0.1mm  d 1mm -2850
        #     minx = element['x']/10000 - d/2/1000
        #     miny = element['y']/10000 - d/2/1000
        #     minz = element['z']/10000 - 0.05
        #     maxx = element['x']/10000 + d/2/1000
        #     maxy = element['y']/10000 + d/2/1000
        #     maxz = element['z']/10000 + spindleH/1000 - 0.05
        #     print(f"usetime3 = {int((time.time() - endTime)*1000)}")
        #     endTime = time.time()
        #     min_bound = np.array([minx, miny, minz])
        #     max_bound = np.array([maxx, maxy, maxz])
        #     #print(min_bound,max_bound)
        #     bounding_box = o3d.geometry.AxisAlignedBoundingBox(min_bound,max_bound)
        #     cropped_pcd = pcd.crop(bounding_box)
        #     #print(len(cropped_pcd.points))
        #     #o3d.visualization.draw_geometries([cropped_pcd])
        #     print(f"usetime4 = {int((time.time() - endTime)*1000)}")
        #     endTime = time.time()
        #     cropped_indices = np.where((points >= min_bound).all(axis=1) & (points <= max_bound).all(axis=1))[0]
        #     print(f"usetime5 = {int((time.time() - endTime)*1000)}")
        #     endTime = time.time()
        #     cropped_point_cloud = pcd.select_by_index(cropped_indices)
        #     print(f"usetime6 = {int((time.time() - endTime)*1000)}")
        #     endTime = time.time()
        #     num_points_in_cropped_region = len(cropped_point_cloud.points)
        #     #print(f"point:{num_points_in_cropped_region}")
        #     element['ptcnt'] += num_points_in_cropped_region
        #     locationGrid.append(element)
        #     print(f"usetime7 = {int((time.time() - endTime)*1000)}")
        #     endTime = time.time()
        #print(f"usetime5 = {int((time.time() - startTime111)*1000)}")
        #print(locationGrid)
        #print(f"usetimeend = {int((time.time() - startTime)*1000)}")
        #cv2.waitKey(0)
        return locationGrid

    #0x86 识别托盘空满位置
    def getPlacementPos(self,depth_color,img_color,imgMask,d,addD = 15,w = 680, h = 340, depth = 500, spindleH = 100):
        ConfigGS.spindlesCnt = 0
        ConfigGS.Location = []
        if ConfigGS.visualType == 1:
            w = 680
            h = 340
        if spindleH  <= 50:
            spindleH = 150
        #num_elements = 50  # 设定要添加的元素数量
        #element = {'x':0,'y':0,'z': 0}  # 要添加的字典元素
        #ConfigGS.circles.append({'x':0,'y':0,'z': 0})
        #for _ in range(num_elements):
        #    ConfigGS.circles.append(element)

        ConfigGS.vis_result = 0
        d += addD
        wCnt = w // d
        hCnt = h // d
        addY = 0
        startPointMm = [- int(d * wCnt / 2) + int(d / 2),- int(d * hCnt / 2) + int(d / 2) - addY]
        startPonitPix = rs.rs2_project_point_to_pixel(self.depth_intrin,[startPointMm[0],startPointMm[1],depth])
        #startPonitPix[1] = startPonitPix[1]
        pxTL = [-int(d * wCnt / 2 ),-int(d * hCnt / 2 ) - addY]
        pxBR = [int(d * wCnt / 2 ),int(d * hCnt / 2 ) - addY]
        ptTL = rs.rs2_project_point_to_pixel(self.depth_intrin,[pxTL[0],pxTL[1],depth])
        ptBR = rs.rs2_project_point_to_pixel(self.depth_intrin,[pxBR[0],pxBR[1],depth])
        dToPix = int(abs(ptTL[0] - ptBR[0]) / wCnt)
        pDToPix = (dToPix / d)
        pixSub = int(10 * pDToPix)
        cv2.rectangle(img_color, (int(ptTL[0]),int(ptTL[1])), (int(ptBR[0]),int(ptBR[1])), (0, 255, 0), 2)
        
    
        se1 = cv2.getStructuringElement(cv2.MORPH_RECT, (10, 10))
        #se = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (30, 10), (-1, -1))
        se = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (10, 10), (-1, -1))
        se2 = cv2.getStructuringElement(cv2.MORPH_RECT, (2, 1))
        
        binary = cv2.morphologyEx(imgMask, cv2.MORPH_OPEN, se)#MORPH_OPEN
        cv2.imshow("self.binary1",binary)
        binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, se1)#MORPH_CLOSE
        cv2.imshow("self.binary2",binary)
        cv2.waitKey(1)

        for i in range(0,hCnt):
            for j in range(0,wCnt):
                #if ConfigGS.spindlesCnt >= 6 :
                #    ConfigGS.vis_result = 1
                #    # cv2.imshow("img_color",img_color)
                #    # cv2.waitKey(1)
                #    return
                rectangleStartX = int(ptTL[0]) + j * dToPix
                rectangleStartY = int(ptTL[1]) + i * dToPix
                #len(imgHsvMask.astype(np.int8)[imgHsvMask==0])
                imgMask = binary[rectangleStartY+pixSub:rectangleStartY + dToPix-pixSub, rectangleStartX+pixSub:rectangleStartX + dToPix-pixSub]
                length = len(imgMask.astype(np.int8)[imgMask == 255])
                #print("maskLen = ",pixSub)

                if length >= 100:#np.any(binary[rectangleStartY:rectangleStartY + dToPix, rectangleStartX:rectangleStartX + dToPix] == 255):
                    cv2.rectangle(img_color,(rectangleStartX, rectangleStartY), 
                              (rectangleStartX + dToPix ,rectangleStartY + dToPix), (0, 0, 255), 2)
                else:
                    element = {'x':(startPointMm[0] + j * d)*10,'y':(startPointMm[1] + i * d)*10,'z': depth*10}
                    ConfigGS.Location.append(element)
                    #ConfigGS.circles[ConfigGS.spindlesCnt]['x'] = startPointMm[0] + j * d
                    #ConfigGS.circles[ConfigGS.spindlesCnt]['y'] = startPointMm[1] + i * d
                    #ConfigGS.circles[ConfigGS.spindlesCnt]['z'] = 1520
                    ConfigGS.spindlesCnt += 1

                    #cv2.circle(img_color, (int(ptBottom[0]), int(ptBottom[1])), 2, (0, 0, 255), 2)
                    cv2.putText(img_color,"x:"+str(round(int(int(startPointMm[0] + j * d)*10)/100, 1)), (int(rectangleStartX + int(dToPix/2) ),int(rectangleStartY +25)), cv2.FONT_HERSHEY_SIMPLEX, 
                        0.7,(255,0,0), 1, cv2.LINE_AA)
                    cv2.putText(img_color,"y:"+str(round(int(int(startPointMm[1] + i * d)*10)/100, 1)), (int(rectangleStartX + int(dToPix/2) ),int(rectangleStartY +50)), cv2.FONT_HERSHEY_SIMPLEX, 
                        0.7,(255,0,0), 1, cv2.LINE_AA)
                    cv2.putText(img_color,"z:"+str(round(int(depth*10)/100, 1)), (int(rectangleStartX + int(dToPix/2)),int(rectangleStartY +75)), cv2.FONT_HERSHEY_SIMPLEX, 
                        0.7,(255,0,0), 1, cv2.LINE_AA)

                    cv2.rectangle(img_color,(rectangleStartX, rectangleStartY), 
                              (rectangleStartX + dToPix ,rectangleStartY + dToPix), (255, 0, 0), 2)
        ConfigGS.vis_result = 1
        # cv2.imshow("img_color",img_color)
        # cv2.waitKey(1)

    #0x86 识别托盘空满位置
    def get_placement_pos(self,depth_color,img_color,d,addD = 15,w = 680, h = 340, depth = 500, spindleH = 100):
        ConfigGS.spindlesCnt = 0
        ConfigGS.Location = []
        if ConfigGS.visualType == 1:
            w = 680
            h = 340
        if spindleH  <= 50:
            spindleH = 150
        #num_elements = 50  # 设定要添加的元素数量
        #element = {'x':0,'y':0,'z': 0}  # 要添加的字典元素
        #ConfigGS.circles.append({'x':0,'y':0,'z': 0})
        #for _ in range(num_elements):
        #    ConfigGS.circles.append(element)

        ConfigGS.vis_result = 0
        d += addD
        wCnt = w // d
        hCnt = h // d
        addY = 0
        startPointMm = [- int(d * wCnt / 2) + int(d / 2),- int(d * hCnt / 2) + int(d / 2) - addY]
        startPonitPix = rs.rs2_project_point_to_pixel(self.depth_intrin,[startPointMm[0],startPointMm[1],depth])
        #startPonitPix[1] = startPonitPix[1]
        pxTL = [-int(d * wCnt / 2 ),-int(d * hCnt / 2 ) - addY]
        pxBR = [int(d * wCnt / 2 ),int(d * hCnt / 2 ) - addY]
        ptTL = rs.rs2_project_point_to_pixel(self.depth_intrin,[pxTL[0],pxTL[1],depth])
        ptBR = rs.rs2_project_point_to_pixel(self.depth_intrin,[pxBR[0],pxBR[1],depth])
        dToPix = int(abs(ptTL[0] - ptBR[0]) / wCnt)
        pDToPix = (dToPix / d)
        pixSub = int(10 * pDToPix)
        cv2.rectangle(img_color, (int(ptTL[0]),int(ptTL[1])), (int(ptBR[0]),int(ptBR[1])), (0, 255, 0), 2)
        
        imgh = depth_color.shape[0]
        imgw = depth_color.shape[1]
        self.imgMask = np.zeros((imgh,imgw),np.uint8)
        self.imgMask = np.where(((depth - spindleH // 2) < depth_color) & ((depth + spindleH // 2) > depth_color) ,125 ,self.imgMask)
        ret, binary = cv2.threshold(self.imgMask, 25, 255, cv2.THRESH_BINARY)
        cv2.imshow("self.binary0",binary)
        se1 = cv2.getStructuringElement(cv2.MORPH_RECT, (10, 10))
        #se = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (30, 10), (-1, -1))
        se = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (10, 10), (-1, -1))
        se2 = cv2.getStructuringElement(cv2.MORPH_RECT, (2, 1))
        
        binary = cv2.morphologyEx(binary, cv2.MORPH_OPEN, se)#MORPH_OPEN
        cv2.imshow("self.binary1",binary)
        binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, se1)#MORPH_CLOSE
        cv2.imshow("self.binary2",binary)
        cv2.waitKey(1)

        for i in range(0,hCnt):
            for j in range(0,wCnt):
                #if ConfigGS.spindlesCnt >= 6 :
                #    ConfigGS.vis_result = 1
                #    # cv2.imshow("img_color",img_color)
                #    # cv2.waitKey(1)
                #    return
                rectangleStartX = int(ptTL[0]) + j * dToPix
                rectangleStartY = int(ptTL[1]) + i * dToPix
                #len(imgHsvMask.astype(np.int8)[imgHsvMask==0])
                imgMask = binary[rectangleStartY+pixSub:rectangleStartY + dToPix-pixSub, rectangleStartX+pixSub:rectangleStartX + dToPix-pixSub]
                length = len(imgMask.astype(np.int8)[imgMask == 255])
                #print("maskLen = ",pixSub)

                if length >= 100:#np.any(binary[rectangleStartY:rectangleStartY + dToPix, rectangleStartX:rectangleStartX + dToPix] == 255):
                    cv2.rectangle(img_color,(rectangleStartX, rectangleStartY), 
                              (rectangleStartX + dToPix ,rectangleStartY + dToPix), (0, 0, 255), 2)
                else:
                    element = {'x':(startPointMm[0] + j * d)*10,'y':(startPointMm[1] + i * d)*10,'z': depth*10}
                    ConfigGS.Location.append(element)
                    #ConfigGS.circles[ConfigGS.spindlesCnt]['x'] = startPointMm[0] + j * d
                    #ConfigGS.circles[ConfigGS.spindlesCnt]['y'] = startPointMm[1] + i * d
                    #ConfigGS.circles[ConfigGS.spindlesCnt]['z'] = 1520
                    ConfigGS.spindlesCnt += 1

                    #cv2.circle(img_color, (int(ptBottom[0]), int(ptBottom[1])), 2, (0, 0, 255), 2)
                    cv2.putText(img_color,"x:"+str(round(int(int(startPointMm[0] + j * d)*10)/100, 1)), (int(rectangleStartX + int(dToPix/2) ),int(rectangleStartY +25)), cv2.FONT_HERSHEY_SIMPLEX, 
                        0.7,(255,0,0), 1, cv2.LINE_AA)
                    cv2.putText(img_color,"y:"+str(round(int(int(startPointMm[1] + i * d)*10)/100, 1)), (int(rectangleStartX + int(dToPix/2) ),int(rectangleStartY +50)), cv2.FONT_HERSHEY_SIMPLEX, 
                        0.7,(255,0,0), 1, cv2.LINE_AA)
                    cv2.putText(img_color,"z:"+str(round(int(depth*10)/100, 1)), (int(rectangleStartX + int(dToPix/2)),int(rectangleStartY +75)), cv2.FONT_HERSHEY_SIMPLEX, 
                        0.7,(255,0,0), 1, cv2.LINE_AA)

                    cv2.rectangle(img_color,(rectangleStartX, rectangleStartY), 
                              (rectangleStartX + dToPix ,rectangleStartY + dToPix), (255, 0, 0), 2)
        ConfigGS.vis_result = 1
        # cv2.imshow("img_color",img_color)
        # cv2.waitKey(1)

    #0x89 识别托盘坐标
    def get_pallet_pos(self,depth_color,img_color):
        boxPos = []
        ConfigGS.VisResult = 0        
        imgh = depth_color.shape[0]
        imgw = depth_color.shape[1]
        self.imgMask = np.zeros((imgh,imgw),np.uint8)
        self.imgMask = np.where((1100 < depth_color) & (1670 > depth_color) ,125 ,self.imgMask)
        ret, binary = cv2.threshold(self.imgMask, 25, 255, cv2.THRESH_BINARY)
        se1 = cv2.getStructuringElement(cv2.MORPH_RECT, (50, 50))
        #se = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (30, 10), (-1, -1))
        se = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (30, 10), (-1, -1))
        se2 = cv2.getStructuringElement(cv2.MORPH_RECT, (2, 1))        
        #binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, se)
        binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, se)
        cv2.imshow("self.binary1",binary)
        binary = cv2.morphologyEx(binary, cv2.MORPH_OPEN, se1)
        cv2.imshow("self.binary2",binary)
        #设置卷积核
        kernel = np.ones((50, 50), np.uint8)
 
        #图像腐蚀处理
        binary = cv2.erode(binary, kernel)
        cv2.imshow("self.binary3",binary)

        edge = cv2.Canny(binary, 60, 80)
        cv2.waitKey(1)

        imgBlur = cv2.GaussianBlur(edge, (3, 3), 1)
        imgCanny = cv2.Canny(imgBlur, 20, 80)
        contours,hierarchy = cv2.findContours(imgCanny,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE) 
        largestContour = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(largestContour)
        if area < 400000:
            boxPos = []            
            return False,boxPos        
        box = cv2.minAreaRect(largestContour)        
        box = cv2.boxPoints(box)
        box = np.array(box, dtype="int")
        box = perspective.order_points(box)
        (tl, tr, br, bl) = box
        min_left = 640
        if tl[0] < min_left: min_left = tl[0]
        if bl[0] < min_left: min_left = bl[0]
            
        (tltrX, tltrY) = midPoint(tl, tr)
        (blbrX, blbrY) = midPoint(bl, br)
        (midx, midy) = midPoint(tl, br)
        (tlblX, tlblY) = midPoint(tl, bl)
        (trbrX, trbrY) = midPoint(tr, br)
        dy1 = trbrY - tlblY
        dx1 = trbrX - tlblX
        angle1 = math.atan2(dy1, dx1)
        angle1 = float(angle1 * 180 / math.pi)
        cv2.line(img_color, tl.astype(int),tr.astype(int), (0, 255, 255), 2)
        cv2.line(img_color, tl.astype(int),bl.astype(int), (0, 255, 255), 2)
        cv2.line(img_color, bl.astype(int),br.astype(int), (0, 255, 255), 2)
        cv2.line(img_color, br.astype(int),tr.astype(int), (0, 255, 255), 2)
        cv2.circle(img_color, (int(midx), int(midy)), 5, (255, 255, 0),-1)
        cv2.imshow("img_color", img_color)
        cv2.waitKey(1)
        boxPos = [midx,midy,int(angle1*10)]
        return True,boxPos

    #0x82 识别箱体位置坐标
    def get_box_pos(self,depth_color,img_color):        
        ConfigGS.VisResult = 0
        imgh = depth_color.shape[0]
        imgw = depth_color.shape[1]
       # depth_color = cv2.GaussianBlur(depth_color, (11, 11), 1)  # ��˹ģ��
        self.img_new = np.zeros((imgh,imgw),np.uint8)
        self.img_new2 = np.zeros((imgh,imgw),np.uint8)
        self.img_new = np.where(depth_color <= 400,125,self.img_new)
        #self.img_new = np.where(depth_color >= 900,125, self.img_new)
        self.img_new = np.where(depth_color >= 900,125, self.img_new)
        self.img_new2 = np.where(self.img_new == 0 ,255,self.img_new2)
        self.img_new2 = np.where(self.img_new == 125 ,0,self.img_new2)
        cv2.imshow("self.img_new2",self.img_new2)
        cv2.waitKey(1)
        ret, binary = cv2.threshold(self.img_new2, 25, 255, cv2.THRESH_BINARY)
        se1 = cv2.getStructuringElement(cv2.MORPH_RECT, (100, 100))
        #se = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (30, 10), (-1, -1))
        se = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (30, 10), (-1, -1))
        se2 = cv2.getStructuringElement(cv2.MORPH_RECT, (2, 1))
        binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, se)
        cv2.imshow("self.binary1",binary)
        binary = cv2.morphologyEx(binary, cv2.MORPH_OPEN, se1)
        cv2.imshow("self.binary2",binary)
        edge = cv2.Canny(binary, 60, 80)
        cv2.waitKey(1)

        imgBlur = cv2.GaussianBlur(edge, (3, 3), 1)
        imgCanny = cv2.Canny(imgBlur, 20, 80) 
        contours,hierarchy = cv2.findContours(imgCanny,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)
        acs = []
        ars = []
        for obj in contours:
            perimeter = cv2.arcLength(obj,True)
            area = cv2.contourArea(obj)
            rect = cv2.minAreaRect(obj)
            self.box = cv2.boxPoints(rect)
            self.box = np.int0(self.box)
            acs.append(perimeter)
            ars.append(area)

        if len(acs)==0:
            self.box = []
            ConfigGS.VisResult = 1
            return self.box
        acsmax = max(acs)
        arsmax = max(ars)

        for obj in contours:
            perimeter = cv2.arcLength(obj,True)
            area = cv2.contourArea(obj)
            rect = cv2.minAreaRect(obj)
            self.box = cv2.boxPoints(rect)
            self.box = np.int0(self.box)
            if perimeter == acsmax :
                ConfigGS.box = []
                for i in range(0,4):              
                    for j in range(i+1,4):
                        if(self.box[j][0]*3+self.box[j][1])>(self.box[i][0]*3+self.box[i][1]):
                            bo = np.array([self.box[i][0],self.box[i][1]])
                            self.box[i] = np.array([self.box[j][0],self.box[j][1]])
                            self.box[j] = np.array([bo[0],bo[1]])
                bo = np.array([self.box[2][0],self.box[2][1]])
                self.box[2] = np.array([self.box[3][0],self.box[3][1]])
                self.box[3] = np.array([bo[0],bo[1]])
                point = [int((self.box[0][0]+self.box[1][0]+self.box[2][0]+self.box[3][0])/4),
                         int((self.box[0][1]+self.box[1][1]+self.box[2][1]+self.box[3][1])/4)]
                depthroi = depth_color[point[1]-120:point[1]+120,point[0]-120:point[0]+120]

                distance_list = []
                mid_pos = point #确定索引深度的中心像素位置左上角和右下角相加在/2
                min_val = 120 #确定深度搜索范围
                randnum = 100
                for i in range(randnum):
                    bias = random.randint(-min_val//4, min_val//4)
                    dist = depth_color[int(mid_pos[1] + bias), int(mid_pos[0] + bias)]
                    #cv2.circle(frame, (int(mid_pos[0] + bias), int(mid_pos[1] + bias)), 4, (255,0,0), -1)
                    #print(int(mid_pos[1] + bias), int(mid_pos[0] + bias))
                    if dist and dist<900:
                        distance_list.append(dist)
                if dist is None:
                    return
                distance_list = np.array(distance_list)
                distance_list = np.sort(distance_list)[randnum//2-randnum//4:randnum//2+randnum//4] #冒泡排序+中值滤波
                #print(distance_list, np.mean(distance_list))
                z = np.mean(distance_list) + 1

                poss = []
                #pos_z = -hightsum/count
                for bo in self.box:
                    pos_x,pos_y = findPointOnLineSegment(int(bo[0]),int(bo[1]), mid_pos[0], mid_pos[1], 0.25)
                    pos_z = searchMidDepth(depth_color,pos_x,pos_y,min_val = 50,randnum = 200,maxD = z + 80,minD = z - 80,img = img_color)

                    pos = [int(bo[0]),int(bo[1]),pos_z]
                    poss.append(pos)

                    #pos_y = (640-bo[0])*(abs(pos_z)*math.tan(42.5/2/180*math.pi)*2/720)
                    #pos_x = (360-bo[1])*(abs(pos_z)*math.tan(42.5/2/180*math.pi)*2/720)
                    #ConfigGS.box.append({'x':int(pos_x*10),'y':int(pos_y*10),'z':int(pos_z*10)})

                #cv2.drawContours(self.img_new2, [self.box], 0, (255, 255, 255), 3)
                #cv2.drawContours(img_color, [self.box], 0, (0, 0, 255), 3)
                #cv2.imshow("shapereder", self.img_new2)
                #cv2.imshow("img_color", img_color)
                ConfigGS.VisResult = 1
                return poss

    #0x83 识别缝隙坐标 old
    def get_spindle_pos(self,img,box,depth): 
        ConfigGS.lineBox = []
        ConfigGS.VisResult = 0
        ConfigGS.lineBox.append({'x': 0,'y':0,'z':0})
        ConfigGS.lineBox.append({'x': 0,'y':0,'z':0})

        x_max = min(np.array([abs(box[0][0]-640),abs(box[1][0]-640),abs(box[2][0]-640),abs(box[3][0]-640)]))
        y_max = max(np.array([abs(box[0][1]-360),abs(box[1][1]-360),abs(box[2][1]-360),abs(box[3][1])-360]))
        x_min = min(np.array([abs(box[0][0]),abs(box[1][0]),abs(box[2][0]),abs(box[3][0])]))
        y_min = min(np.array([abs(box[0][1]),abs(box[1][1]),abs(box[2][1]),abs(box[3][1])]))
        y_max = 60
        roi = img[360-y_max:360+y_max, 640-x_max:640+x_max]
        roi2 = depth[360-10:360+10, 640-x_max:640+x_max]

      #  img2 = cv2.inRange(roi,  np.array([30, 50, 60]),  np.array([150, 160, 190]))
        img2 = cv2.inRange(roi,  np.array([0, 0, 0]),  np.array([255, 255, 255]))         
        res = cv2.bitwise_and(roi,roi, mask= img2 )
        cv2.imshow("img2", res)

        gray = cv2.cvtColor(res, cv2.COLOR_BGR2GRAY)#�Ҷȴ���
        cv2.imshow("gray", gray)
        edges = cv2.Canny(gray, 20,80)
        cv2.imshow("canny", edges)
        lines = cv2.HoughLinesP(edges,1,np.pi/180,100,minLineLength=0,maxLineGap=200)

        if lines is None:
            return

        for line in lines:
            b = random.randint(0, 255)
            g = random.randint(0, 255)
            r = random.randint(0, 255)
            x1,y1,x2,y2 = line[0]
            line_point3 = [int(x1+640-x_max),int(y1+360-y_max)]
            line_point4 = [int(x2+640-x_max),int(y2+360-y_max)]
            cv2.line(img,line_point3,line_point4,(b,g,r),1)
        qsum = 10000
        line_q = []
        for line in lines:
            x1,y1,x2,y2 = line[0]            
            if abs(x2 - x1 >= 100)and abs(y1 - y_max)<30:
                quan =abs(y1 - y_max)+18000/math.sqrt((y2-y1)*(y2-y1)+(x2-x1)*(x2-x1))
                if quan<qsum:
                    line_q = line
                    qsum = quan
                    
        if len(line_q) == 0:
            return
        x1,y1,x2,y2 = line_q[0]
        line_point1 = [int(x1),int(y1)]
        line_point2 = [int(x2),int(y2)]
        line_point3 = [int(x1+640-x_max),int(y1+360-y_max)]
        line_point4 = [int(x2+640-x_max),int(y2+360-y_max)]
        ConfigGS.lineBox = []
        cv2.line(img, line_point3, line_point4, (255, 0, 0), 1)

        pos_z = ConfigGS.box[0]['z']

        pos_y = (x_max-x1)*(abs(pos_z)*math.tan(42.5/2/180*math.pi)*2/720)
        pos_x = (y_max-y1)*(abs(pos_z)*math.tan(42.5/2/180*math.pi)*2/720) 
        ConfigGS.lineBox.append({'x': int(pos_x),'y':int(pos_y),'z':int(pos_z)})

        pos_y = (x_max-x2)*(abs(pos_z)*math.tan(42.5/2/180*math.pi)*2/720)
        pos_x = (y_max-y2)*(abs(pos_z)*math.tan(42.5/2/180*math.pi)*2/720)
        ConfigGS.lineBox.append({'x':int(pos_x),'y':int(pos_y),'z':int(pos_z)})
        ConfigGS.VisResult = 1
        cv2.imshow("img", img)

    #0x83 识别缝隙偏移坐标
    def get_spindle_pos_0x83(self,img,depth_color):
        t0 = time.time()        
        data = []    
        ConfigGS.VisResult = 0

        img3 = deepcopy(img)
        #img4 = deepcopy(img)
        imgh = depth_color.shape[0]
        imgw = depth_color.shape[1]
        self.img_new = np.zeros((imgh,imgw),np.uint8)
        self.img_new2 = np.zeros((imgh,imgw),np.uint8)
        self.img_new = np.where(depth_color <= 300 ,125,self.img_new)
        self.img_new = np.where(depth_color >= 500 ,125,self.img_new)
       
        self.img_new2 = np.where(self.img_new == 0 ,255,self.img_new2)
        
        cv2.imshow('self.img_new2',self.img_new2)

        kernel = np.ones((5,5),np.uint8)  #设置kenenel大小
        self.img_new2 = cv2.morphologyEx(self.img_new2,cv2.MORPH_CLOSE,kernel)#MORPH_CLOSE MORPH_OPEN
        img3 = cv2.bitwise_and(img3,img3, mask= self.img_new2)
        img2 = cv2.inRange(img3,  np.array([0, 0, 0]),  np.array([255, 255, 255]))
        res = cv2.bitwise_and(img3,img3, mask= img2)
        imgh = res.shape[0]
        imgw = res.shape[1]
        edges = cv2.Canny(img, 20,80)
        kernel = np.ones((2, 2), np.uint8)
        edges = cv2.dilate(edges, kernel, iterations = 1)
        cv2.imshow("canny", edges)
        cv2.waitKey(1)
        lines = cv2.HoughLinesP(edges,1,np.pi/180,int(imgh/6),minLineLength=int(imgh/8),maxLineGap=int(imgh/4))

        LineX = []

        for line in lines:
            b = random.randint(0, 255)
            g = random.randint(0, 255)
            r = random.randint(0, 255)
            tx1,ty1,tx2,ty2 = line[0]
            a = calLineAngle(tx1, ty1, tx2, ty2)
            if abs(abs(a - 0) - 90) > 20:
                continue
            x1,y1,x2,y2 = extendLineToY(tx1,ty1,tx2,ty2, 0,720)
            ptIntrsect = calculateLineIntersection((tx1,ty1),(tx2,ty2),(0,int(imgh/2)),(imgw,int(imgh/2)))
            if ptIntrsect is None:
                continue
            line_t = [ptIntrsect[0],ptIntrsect[1],x1,y1,x2,y2,0]
            LineX.append(line_t)
            #cv2.line( img_r,(tx1 ,ty1),(tx2,ty2),(b,g,r),2)
        if LineX is None:
            return False,None
        LineX.sort(key=lambda x: x[0])
        LineL = np.array(LineX[0])
        LineR = np.array(LineX[-1])
        lineMid = (LineL*0.5+LineR*0.5)
        lineMid = lineMid.astype("int")
        pos_z = searchMidDepth(depth_color,int(lineMid[0]),int(lineMid[1]),min_val = 50,randnum = 200,maxD = 500,minD = 300,img = img)
        #cv2.line(img_r,(LineL[2] ,LineL[3]),(LineL[4],LineL[5]),(0,0,255),3)
        #cv2.line(img_r,(LineR[2] ,LineR[3]),(LineR[4],LineR[5]),(0,0,255),3)
        #cv2.line(img_r,(lineMid[2] ,lineMid[3]),(lineMid[4],lineMid[5]),(0,255,0),3)
        lineMid[6] = int(pos_z)
        #cv2.imshow("img_r", img_r)
        return True,lineMid

    #0x84 识别缝隙偏移坐标
    def get_spindle_pos2(self,img,depth_color,posN = 5,boxLR = 0): 

        t0 = time.time()        
        data = []    
        ConfigGS.VisResult = 0
        ConfigGS.lineBox = []
        ConfigGS.lineBox.append({'x': 0,'y':0,'z':0,'angle':0})
        ConfigGS.lineBox.append({'x': 0,'y':0,'z':0,'angle':0})
        ConfigGS.lineBox.append({'x': 0,'y':0,'z':0,'angle':0})
        ConfigGS.lineBox.append({'x': 0,'y':0,'z':0,'angle':0})
        ConfigGS.lineBox.append({'x': 0,'y':0,'z':0,'angle':0})
        img3 = deepcopy(img)
        #img4 = deepcopy(img)
        imgh = depth_color.shape[0]
        imgw = depth_color.shape[1]
        self.img_new = np.zeros((imgh,imgw),np.uint8)
        self.img_new2 = np.zeros((imgh,imgw),np.uint8)
        self.img_new = np.where(depth_color <= 300 ,125,self.img_new)
        self.img_new = np.where(depth_color >= 500 ,125,self.img_new)
       
        self.img_new2 = np.where(self.img_new == 0 ,255,self.img_new2)
        
        cv2.imshow('self.img_new2',self.img_new2)
        #cv2.imwrite("./image_error/" + "img_new2" + ".jpg", self.img_new2)
        #kernel = np.ones((5,5),np.uint8)  #设置kenenel大小
        #tImg = cv2.morphologyEx(self.img_new2,cv2.MORPH_CLOSE,kernel)#MORPH_CLOSE MORPH_OPEN
        #cv2.imshow('tImg',tImg)
        #cv2.imwrite("./image_error/" + "tImg" + ".jpg", tImg)
        kernel = np.ones((25,25),np.uint8)  #设置kenenel大小
        self.img_new2 = cv2.morphologyEx(self.img_new2,cv2.MORPH_CLOSE,kernel)#MORPH_CLOSE MORPH_OPEN
        cv2.imshow('self.img_new22',self.img_new2)
        #cv2.imwrite("./image_error/" + "tImg2" + ".jpg", self.img_new2)
        t1 = time.time()
        print(f'T1 Done. ({t1 - t0:.3f}s)')
        #img4 = cv2.bitwise_and(img4,img4, mask= tImg)
        #cv2.imwrite("./image_error/" + "img4" + ".jpg", img4)
        img3 = cv2.bitwise_and(img3,img3, mask= self.img_new2)
        #cv2.imwrite("./image_error/" + "img3" + ".jpg", img3)
        #cv2.imshow('self.img3',img3)
        #cv2.imshow('self.img4',img4)
        #cv2.waitKey(1)
        img2 = cv2.inRange(img3,  np.array([0, 0, 0]),  np.array([255, 255, 255]))
        res = cv2.bitwise_and(img3,img3, mask= img2)
        imghAdd = 50
        roiMinH = int(imgh / 2) - imghAdd
        roiMaxH = int(imgh / 2) + imghAdd
        res = img3[roiMinH:roiMaxH,0:imgw]
        resAllRoi = img3
        resh = res.shape[0]
        resw = res.shape[1]
        res = cv2.GaussianBlur(res, (3, 3), 0)
        resAllRoi = cv2.GaussianBlur(resAllRoi, (3, 3), 0)
        #res = cv2.medianBlur(res,3)

        gray = cv2.cvtColor(res, cv2.COLOR_BGR2GRAY)
        grayAllRoi = cv2.cvtColor(resAllRoi, cv2.COLOR_BGR2GRAY)
        cv2.imshow("gray", gray)
        edges = cv2.Canny(gray, 20,80)
        edgesRoi = cv2.Canny(grayAllRoi, 20,80)
        cv2.imshow("canny", edges)
        if boxLR <= 1:

            lines = cv2.HoughLinesP(edges,1,np.pi/180,120,minLineLength=0,maxLineGap=600)
            t2 = time.time()
            print(f'T2 Done. ({t2 - t1:.3f}s)')

            if lines is None:
                return img3,None
            linesL = []
            for line in lines:
                x1,y1,x2,y2 = line[0]
                L = calDist((x1,y1),(x2,y2))
                linesL.append(L)
            maxL = max(linesL)

            for line in lines:
                b = random.randint(0, 255)
                g = random.randint(0, 255)
                r = random.randint(0, 255)
                x1,y1,x2,y2 = line[0]
                if x2-x1 != 0 and x2-x1:
                    L = calDist((x1,y1),(x2,y2))
                    if L < (maxL*0.6):
                        continue
                    cv2.line( res,(x1,y1),(x2,y2),(b,g,r),1)
                    k = (y2-y1)/(x2-x1)
                    c = y2 - k*x2 + roiMinH
                    l = x2-x1
                    data.append([l,k,c,x1,y1,x2,y2])
            cv2.imshow("inRange", res)
            
            if len(data) == 0:
                return img3,None

            data = np.array(data)
            idex=np.lexsort([data[:,0]])
            sorted_data = data[idex, :]
            data = sorted_data[int((len(sorted_data)/3)):len(sorted_data)]
            idex=np.lexsort([data[:,4]])
            sorted_data = data[idex, :]
            idex2=np.lexsort([data[:,6]])
            sorted_data2 = data[idex2, :]

            line_q = sorted_data[len(sorted_data)//2]
            line_q2 = sorted_data2[len(sorted_data)//2]

            l,k,c,x1,y1,x2,y2 = line_q*0.5+line_q2*0.5
            a1 = calLineAngle(x1, y1, x2, y2)            

        if boxLR == 1:            
            detY = int((0 - x1) * k)
            x1 = 0
            y1 += detY
            x2 = int(x2)
            imgX2 = edges[0:resh,x2-50:x2+50]
            imgX2L = edgesRoi[roiMinH - 100:roiMaxH + 100,x2-50:x2+50]
            lines = cv2.HoughLinesP(imgX2,1,np.pi/180,int(resh/3),minLineLength=0,maxLineGap=resh)
            lines2 = cv2.HoughLinesP(imgX2L,1,np.pi/180,int((200 + imghAdd * 2) * 0.6),minLineLength=0,maxLineGap=resh)
            LineX = []
            for line in lines:
                b = random.randint(0, 255)
                g = random.randint(0, 255)
                r = random.randint(0, 255)
                tx1,ty1,tx2,ty2 = line[0]
                a = calLineAngle(tx1, ty1, tx2, ty2)
                if abs(abs(a - a1) - 90) > 10:
                    continue
                ptIntrsect = calculateLineIntersection((tx1,ty1),(tx2,ty2),(x1 - (x2-50) ,y1),(x2-(x2-50),y2))
                if ptIntrsect is None:
                    continue
                LineX.append(ptIntrsect[0] + x2 - 50)
                cv2.line( res,(x2-50+tx1 ,ty1),(x2-50+tx2,ty2),(b,g,r),1)
            cv2.imshow("line2", res)
            if len(LineX) != 0:
                detY = int((max(LineX) - x2)*k)
                x2 = max(LineX)
                y2 += detY
            cv2.waitKey(1)

        elif boxLR == 0:
            detY = int((1280 - x2)*k)
            x2 = 1280
            y2 += detY
            x1 = int(x1)

            imgX1 = edges[0:resh,x1-50:x1+50]
            lines = cv2.HoughLinesP(imgX1,1,np.pi/180,int(resh/3),minLineLength=0,maxLineGap=resh)
            LineX = []
            for line in lines:
                b = random.randint(0, 255)
                g = random.randint(0, 255)
                r = random.randint(0, 255)
                tx1,ty1,tx2,ty2 = line[0]
                a = calLineAngle(tx1, ty1, tx2, ty2)
                if abs(abs(a - a1) - 90) > 10:
                    continue
                ptIntrsect = calculateLineIntersection((tx1,ty1),(tx2,ty2),(x1- (x1-50),y1),(x2 - (x1-50),y2))
                if ptIntrsect is None:
                    continue
                LineX.append(ptIntrsect[0] + x1 - 50)
                cv2.line( res,(x1-50+tx1 ,ty1),(x1-50+tx2,ty2),(b,g,r),1)
            cv2.imshow("line2", res)
            if len(LineX) != 0:
                detY = int((min(LineX) - x1)*k)
                x1 = min(LineX)
                y1 += detY
            cv2.waitKey(1)

        elif boxLR == 3:
            k = 0
            c = 360

            x1 = 0
            y1 = int(imgh / 2)
            x2 = 1280
            y2 = int(imgh / 2)
            kernel = np.ones((2, 2), np.uint8)
 
            #图像膨胀处理
            #edges = cv2.dilate(edges, kernel)
            imgX2 = edges[0:resh,int(resw/2):resw]
            cv2.imshow("imgX2", imgX2)
            lines = cv2.HoughLinesP(imgX2,1,np.pi/180,int(resh/3),minLineLength=0,maxLineGap=int(resh/3))
            LineX = []
            for line in lines:
                b = random.randint(0, 255)
                g = random.randint(0, 255)
                r = random.randint(0, 255)
                tx1,ty1,tx2,ty2 = line[0]
                a = calLineAngle(tx1, ty1, tx2, ty2)
                if abs(abs(a - 0) - 90) > 10:
                    continue
                ptIntrsect = calculateLineIntersection((tx1,ty1),(tx2,ty2),(0,int(resh/2)),(resw,int(resh/2)))
                if ptIntrsect is None:
                    continue
                LineX.append(ptIntrsect[0] + int(resw/2))
                cv2.line( res,(int(resw/2)+tx1 ,ty1),(int(resw/2)+tx2,ty2),(b,g,r),1)

            cv2.imshow("line2", res)
            if len(LineX) != 0:
                x2 = max(LineX)
                y2 = int(imgh / 2)
                l = x2 - x1
            else:
                return img3,None
            cv2.waitKey(1)

        elif boxLR == 2:
            k = 0
            c = 360

            x1 = 0
            y1 = int(imgh / 2)
            x2 = 1280
            y2 = int(imgh / 2)

            imgX1 = edges[0:resh,0:int(resw/2)]
            lines = cv2.HoughLinesP(imgX1,1,np.pi/180,int(resh/3),minLineLength=0,maxLineGap=resh)
            LineX = []
            for line in lines:
                b = random.randint(0, 255)
                g = random.randint(0, 255)
                r = random.randint(0, 255)
                tx1,ty1,tx2,ty2 = line[0]
                a = calLineAngle(tx1, ty1, tx2, ty2)
                if abs(abs(a - 0) - 90) > 10:
                    continue
                ptIntrsect = calculateLineIntersection((tx1,ty1),(tx2,ty2),(0,int(resh/2)),(resw,int(resh/2)))
                if ptIntrsect is None:
                    continue
                LineX.append(ptIntrsect[0])
                cv2.line(res,(tx1,ty1),(tx2,ty2),(b,g,r),1)
            cv2.imshow("line2", res)
            if len(LineX) != 0:
                x1 = min(LineX)
                y1 = int(imgh / 2)
                l = x2 - x1
            else:
                return img3,None
            cv2.waitKey(1)
            

        pos = []
        pianyi = (x2 - x1) / (posN - 1)
        tarhigl = x1

        for i in range(0,posN):
            hightsum = 0
            count = 0
            x = tarhigl + pianyi * i
            if i == 0:
                if x <= 20:
                    x = 0
            if i == (posN - 1):
                if abs(x - 1280) <= 50:
                    x = 1280
            y = k * x + c
            #depthroi = depth_color[int(y-100):int(y+100),int(x):int(x+pianyi/2)]
            distance_list = []
            mid_pos = [x , y]
            #mid_pos = [x + pianyi/4, y] #确定索引深度的中心像素位置左上角和右下角相加在/2
            min_val = int(max(min(pianyi/4, 100),40)) #确定深度搜索范围
            randnum = 150
            getDistTime = time.time()
            #print(box,)
            while len(distance_list) <= 1:
                for i in range(randnum):
                    biasX = random.randint(-min_val, min_val)
                    biasY = random.randint(-min_val, min_val)
                    if int(int(mid_pos[0] + biasX)) >= 1280:
                        continue
                    #if i == 0:
                    #    biasX = abs(biasX) + 50
                    #    if int(mid_pos[0] + biasX) < x1:
                    #        continue
                    dist = depth_color[int(mid_pos[1] + biasY), int(mid_pos[0] + biasX)]
                    #print(int(mid_pos[1] + bias), int(mid_pos[0] + bias))
                    #if 570 > dist > 500 :
                    if 500 > dist > 350 :
                        distance_list.append(dist)
                        cv2.circle(img, (int(mid_pos[0] + biasX), int(mid_pos[1] + biasY)), 1, (0,125,0), -1)
                if abs(getDistTime - time.time()) > 2:
                    return img3,None
            mean_d = np.mean(distance_list)
            distance_list = np.array(distance_list)
            distance_list = np.sort(distance_list)[randnum//2-randnum//4:randnum//2+randnum//4] #冒泡排序+中值滤波
            if math.isnan(np.mean(distance_list)):
                if mean_d > 570:
                    print(distance_list)
                z = - int(mean_d) - 1
            else:
                z = - np.mean(distance_list) - 1
            pos.append(np.array([x,y,z]))
        t5 = time.time()
        print(f'T5 Done. ({t5 - t1:.3f}s)')
        #cv2.imshow('image_lines', img)
        ConfigGS.VisResult = 1
        return img3,pos

    def get_spindle_pos4(self,img,depth_color):
        ConfigGS.VisResult = 0
        ConfigGS.lineBox = []
        ConfigGS.lineBox.append({'x': 0,'y':0,'z':0,'angle':0})
        ConfigGS.lineBox.append({'x': 0,'y':0,'z':0,'angle':0})
        ConfigGS.lineBox.append({'x': 0,'y':0,'z':0,'angle':0})
        ConfigGS.lineBox.append({'x': 0,'y':0,'z':0,'angle':0})
        ConfigGS.lineBox.append({'x': 0,'y':0,'z':0,'angle':0})
        img2 = cv2.inRange(img,  np.array([0, 0, 0]),  np.array([255, 255, 255]))
        res = cv2.bitwise_and(img,img, mask= img2)
        roi = img[582:720,0:1280]
        res = cv2.GaussianBlur(roi, (3, 3), 0)
        cv2.imshow("inRange", res)
        #gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        gray = cv2.cvtColor(res, cv2.COLOR_BGR2GRAY)
        cv2.imshow("gray", gray)
        dst = cv2.equalizeHist(gray)
        cv2.imshow("dst", dst)
        Blur = cv2.GaussianBlur(dst, (3, 3), 0)
        cv2.imshow("Blur", Blur)
        edges = cv2.Canny(gray, 20,80)
        cv2.imshow("canny", edges)
   #     lines = cv2.HoughLines(edges, 0.1, np.pi / 1800,100)
        lines = cv2.HoughLines( edges, 1, np.pi / 180,100)
        targith = 673
        tarhigl = 724
        pianyi = 45

        if lines is None:
            return

        pos_zlist = []
        for i in range(0,5):
            depthroi = depth_color[targith-20:targith,( tarhigl+pianyi*i):(tarhigl+pianyi*(i+1))]
            count = 0
            hightsum = 0
            for i2 in depthroi:
                for j2 in i2:
                    if j2 != 0:
                        hightsum = hightsum+j2
                        count = count +1
            hig = -hightsum/count
            if(hig<-350):
                hig = -350
            pos_zlist.append(hig)

        pos_z = pos_zlist[0]

        for i in range(0,5):
            if abs(pos_zlist[i]-pos_z)>5:
                pos_zlist[i] = pos_z

        targith = (targith-360)/(-pos_z)*312+360
        tarhigl = (tarhigl-640)/(-pos_z)*312+640

        qsum = 10000
        line_q = lines[0]
        for line in lines:
            rho, theta = line[0]
            a = np.cos(theta)
            b = np.sin(theta)
            x0 = a * rho + 0
            y0 = b * rho + 582
            if b != 0:
                k = -a/b
                c= y0 - k*x0
                x1 = tarhigl 
                y1 = k*x1+c 
            else:
                x1 = x0
                y1 = 0
            quan = abs(y1-targith) + abs(theta-1.57079)*300
            if quan<qsum:
                line_q = line
                qsum = quan

        rho, theta = line_q[0]
        if abs(theta - 1.57079)<0.2:
            rho = rho
            a = np.cos(theta)
            b = np.sin(theta)
            x0 = a * rho + 0
            y0 = b * rho + 582
            if b != 0:
                k = -a/b
                c= y0 - k*x0
                x1 = tarhigl
                y1 = k*x1+c
                x2 = tarhigl+pianyi
                y2 = k*x2+c 
                x3 = tarhigl+pianyi*2
                y3 = k*x3+c
                x4 = tarhigl+pianyi*3
                y4 = k*x4+c
                x5 = tarhigl+pianyi*4
                y5 = k*x5+c
                x6 = 1280
                y6 = k*x6+c
                x7 = 0
                y7 = k*x7+c

            else:
                x1 = x0
                y1 = 0
                x2 = x0
                y2 = 720
                x3 = x0
                y3 = 720
                x4 = x0
                y4 = 720
                x5 = x0
                y5 = 720
                x6 = 0
                y6 = 0
            line_point1 = [int(x1),int(y1)]
            line_point2 = [int(x5),int(y5)]
            line_point3 = [int(x6),int(y6)]
            line_point4 = [int(x7),int(y7)]

            if abs(y1 - targith)<100 :

                cv2.line(img, line_point4, line_point3, (255, 0, 255), 1) 
                cv2.line(img, line_point1, line_point2, (255, 0, 0), 1)  
                

                pos_x0 = (360-673)*(abs(312)*math.tan(42.5/2/180*math.pi)*2/720)
                pos_y0 = (640-724)*(abs(312)*math.tan(42.5/2/180*math.pi)*2/720)

                pos_x1 = (360-y1)*(abs(pos_zlist[0])*math.tan(42.5/2/180*math.pi)*2/720) - pos_x0
                pos_y1 = (640-x1)*(abs(pos_zlist[0])*math.tan(42.5/2/180*math.pi)*2/720) - pos_y0
                pos_x2 = (360-y2)*(abs(pos_zlist[1])*math.tan(42.5/2/180*math.pi)*2/720) - pos_x0
                pos_y2 = (640-x2)*(abs(pos_zlist[1])*math.tan(42.5/2/180*math.pi)*2/720) - pos_y0
                pos_x3 = (360-y3)*(abs(pos_zlist[2])*math.tan(42.5/2/180*math.pi)*2/720) - pos_x0
                pos_y3 = (640-x3)*(abs(pos_zlist[2])*math.tan(42.5/2/180*math.pi)*2/720) - pos_y0
                pos_x4 = (360-y4)*(abs(pos_zlist[3])*math.tan(42.5/2/180*math.pi)*2/720) - pos_x0
                pos_y4 = (640-x4)*(abs(pos_zlist[3])*math.tan(42.5/2/180*math.pi)*2/720) - pos_y0
                pos_x5 = (360-y5)*(abs(pos_zlist[4])*math.tan(42.5/2/180*math.pi)*2/720) - pos_x0
                pos_y5 = (640-x5)*(abs(pos_zlist[4])*math.tan(42.5/2/180*math.pi)*2/720) - pos_y0
                angle = math.atan2((y1-y2),(x2-x1))/math.pi*180
                ConfigGS.lineBox = []
                ConfigGS.lineBox.append({'x': int(pos_x1*10),'y':int(pos_y1*10),'z':int(pos_zlist[0]*10),'angle':int(angle*10)})
                ConfigGS.lineBox.append({'x': int(pos_x2*10),'y':int(pos_y2*10),'z':int(pos_zlist[1]*10),'angle':int(angle*10)})
                ConfigGS.lineBox.append({'x': int(pos_x3*10),'y':int(pos_y3*10),'z':int(pos_zlist[2]*10),'angle':int(angle*10)})
                ConfigGS.lineBox.append({'x': int(pos_x4*10),'y':int(pos_y4*10),'z':int(pos_zlist[3]*10),'angle':int(angle*10)})
                ConfigGS.lineBox.append({'x': int(pos_x5*10),'y':int(pos_y5*10),'z':int(pos_zlist[4]*10),'angle':int(angle*10)})
                ConfigGS.VisResult = 1
            else:
                cv2.line(img, line_point4, line_point3, (255, 255, 0), 1)
        cv2.imshow('image_lines', img)

    def get_spindle_pos3(self,img,depth_color): 
        ConfigGS.VisResult = 0
        ConfigGS.lineBox = []
        ConfigGS.lineBox.append({'x': 0,'y':0,'z':0,'angle':0})
        ConfigGS.lineBox.append({'x': 0,'y':0,'z':0,'angle':0})
        ConfigGS.lineBox.append({'x': 0,'y':0,'z':0,'angle':0})
        ConfigGS.lineBox.append({'x': 0,'y':0,'z':0,'angle':0})
        ConfigGS.lineBox.append({'x': 0,'y':0,'z':0,'angle':0})
        img2 = cv2.inRange(img,  np.array([0, 0, 0]),  np.array([255, 255, 255]))
        res = cv2.bitwise_and(img,img, mask= img2)
        res = cv2.GaussianBlur(res, (5, 5), 0)
        cv2.imshow("inRange", res)
        #gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        gray = cv2.cvtColor(res, cv2.COLOR_BGR2GRAY)
        cv2.imshow("gray", gray)
        dst = cv2.equalizeHist(gray)
        cv2.imshow("dst", dst)
        Blur = cv2.GaussianBlur(dst, (11, 11), 0)
        cv2.imshow("Blur", Blur)
        edges = cv2.Canny(Blur, 20,80)
        cv2.imshow("canny", edges)
   #     lines = cv2.HoughLines(edges, 0.1, np.pi / 1800,100)
        lines = cv2.HoughLines(edges, 1, np.pi / 180,100)
        targith = 661
        tarhigl = 728
        pianyi = 30

        cv2.imshow('image_lines', img)
    def connected_components_demo(self,src):
        src = cv2.GaussianBlur(src, (3, 3), 0)
        gray = cv2.cvtColor(src, cv2.COLOR_BGR2GRAY)
        
        ret, binary = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY | cv2.THRESH_OTSU)
        print("ret",ret)
        #cv.imshow("binary", binary)
        output = cv2.connectedComponents(binary, connectivity=8, ltype=cv2.CV_32S)
        num_labels = output[0]
        print("num_labels",num_labels)  # output: 5
        labels = output[1]
        colors = []
        for i in range(num_labels):
            b = np.random.randint(0, 256)
            g = np.random.randint(0, 256)
            r = np.random.randint(0, 256)
            colors.append((b, g, r))
        colors[0] = (0, 0, 0)
        h, w = gray.shape
        image = np.zeros((h, w, 3), dtype=np.uint8)
        for row in range(h):
            for col in range(w):
                image[row, col] = colors[labels[row, col]]
        cv2.imshow("colored labels", image)
        print("total componets : ", num_labels - 1)
        
    def ShapeDetection(self,img_depth,img_color):
        #imgGray = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)
        imgBlur = cv2.GaussianBlur(img_depth, (3, 3), 1)

        #egae = cv.bitwise_and(imgBlur, imgBlur, mask=edge3)

        imgCanny = cv2.Canny(imgBlur, 20, 80)
        

        contours,hierarchy = cv2.findContours(imgCanny,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)
        for obj in contours:
            perimeter = cv2.arcLength(obj,True)
            rect = cv2.minAreaRect(obj)
            self.box = cv2.boxPoints(rect)
            self.box = np.int0(self.box)
            if perimeter >= 2000:
                cv2.drawContours(img_depth, [self.box], 0, (0, 0, 255), 3)                
                self.huofu(self.img_color)
                cv2.imshow("shapereder", img_depth)

    def huofu(self,img):
        img2 = cv2.inRange(img,  np.array([30, 50, 60]),  np.array([150, 160, 190]))
        res = cv2.bitwise_and(img,img, mask= img2)
        cv2.imshow("inRange", res)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        gray = cv2.cvtColor(res, cv2.COLOR_BGR2GRAY)
        dst = cv2.equalizeHist(gray)
        #dst = cv2.equalizeHist(img2)
        Blur = cv2.GaussianBlur(dst, (9, 9), 0)
        #edge_src3 = cv.bitwise_and(Blur, Blur, mask=edge3)
        edges = cv2.Canny(Blur, 3,100)
        #edges = cv2.Canny(dst, 3,90)
        cv2.imshow("canny", edges)
        lines = cv2.HoughLines(edges, 1, np.pi / 180,180)
        if lines is None:
            return
        for line in lines:
            rho, theta = line[0]
            a = np.cos(theta)
            b = np.sin(theta)
            x0 = a * rho
            y0 = b * rho
            x1 = int(x0 + 2000 * (-b))
            y1 = int(y0 + 2000 * a)
            x2 = int(x0 - 2000 * (-b))
            y2 = int(y0 - 2000 * a)

            line_point1 = [x1,y1]
            line_point2 = [x2,y2]
            self.list = self.center_rectangle(img,self.box,line_point1,line_point2)
            if self.list :
                cv2.line(img, (self.list[0][0], self.list[0][1]), (self.list[1][0], self.list[1][1]), (255, 0, 255), 1)
                self.traversal()
                med_x = (self.box[1][0]+self.box[0][0])/2
                med_y = (self.box[1][1] + self.box[2][1]) / 2
                #if self.list[0][0]<med_x+100 and self.list[0][0]>med_x-100:
                self.list[0][1] = med_y
                self.list[1][1] = med_y
                self.camera_coordinate1 = rs.rs2_deproject_pixel_to_point(self.depth_intrin, self.list[0],self.avg_depth)
                self.camera_coordinate2 = rs.rs2_deproject_pixel_to_point(self.depth_intrin, self.list[1],self.avg_depth)
                cv2.imshow('image_lines', img)

    #0x8E 识别二维码
    def getArucoPos(self,img,depth,intr_matrix,intr_coeffs,arucoLength = 0.045,arucoID = []):
        ConfigGS.VisResult = 0
        alpha = 1.5
        img = cv2.convertScaleAbs(img, alpha=alpha)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        aruco_dict = aruco.Dictionary_get(cv2.aruco.DICT_APRILTAG_36h11)
        parameters = aruco.DetectorParameters_create()
        arucoPos = []
        #for i in arucoID:
        #    arucoPos.append([0,0,0,0,i])
        font = cv2.FONT_HERSHEY_SIMPLEX
        corners, ids, rejected_img_points = aruco.detectMarkers(gray, aruco_dict, parameters=parameters)#,cameraMatrix=intr_matrix, distCoeff=intr_coeffs)
        print("detectMarkers")
        if np.all(ids != None):
            ids = ids.flatten()
            rvec, tvec, markerPoints = aruco.estimatePoseSingleMarkers(corners, arucoLength, intr_matrix, intr_coeffs)
            #for i in range(0, ids.size):
            #    # draw axis for the aruco markers
            #    cv2.drawFrameAxes(img, intr_matrix, intr_coeffs, rvec[i], tvec[i], 0.1)
            aruco.drawDetectedMarkers(img, corners)
            print(ids)
            for (markerCorner, markerID) in zip(corners, ids):
                print(markerID)
                #if markerID in arucoID:
                    #id_index = arucoID.index(markerID)

                rvec, tvec, markerPoints = cv2.aruco.estimatePoseSingleMarkers(markerCorner, arucoLength, intr_matrix, intr_coeffs)
                (rvec-tvec).any() 
                corners = markerCorner.reshape((4, 2))
                (topLeft, topRight, bottomRight, bottomLeft) = corners
                # convert each of the (x, y)-coordinate pairs to integers
                topRight = (int(topRight[0]), int(topRight[1]))
                bottomRight = (int(bottomRight[0]), int(bottomRight[1]))
                bottomLeft = (int(bottomLeft[0]), int(bottomLeft[1]))
                topLeft = (int(topLeft[0]), int(topLeft[1]))
                cX = int((topLeft[0] + bottomRight[0]) / 2.0)
                cY = int((topLeft[1] + bottomRight[1]) / 2.0)
                cZ = 300#depth[cY,cX]
                #print("cZ",cZ)
                randnum = 100
                min_val = int(np.sqrt((topRight[0] - bottomLeft[0])**2 + (topRight[1] - bottomLeft[1])**2) / 3)
                print("min_val = ",min_val)
                distance_list = []
                mid_pos = [cX, cY] #确定索引深度的中心像素位置左上角和右下角相加在/2
                cv2.circle(img,mid_pos, 2, (255, 0, 0), 2)
                cv2.imshow("img-code", img)
                #print("Img_color2")
                cv2.waitKey(1)
                getDistTime = time.time()
                while len(distance_list) <= 1:
                    for i in range(randnum):
                        biasX = random.randint(-min_val, min_val)
                        biasY = random.randint(-min_val, min_val)
                        dist = depth[int(mid_pos[1] + biasY), int(mid_pos[0] + biasX)]
                        #print(dist)
                        if (1000) > dist > (200) :
                            distance_list.append(dist)
                    if abs(getDistTime - time.time()) > 1:
                        print("getDistTime - time.time()------------------")
                        return None
                mean_d = np.mean(distance_list)
                distance_list = np.array(distance_list)
                distance_list = np.sort(distance_list)[randnum//2-randnum//4:randnum//2+randnum//4] #冒泡排序+中值滤波
                if math.isnan(np.mean(distance_list)):
                    cZ = int(mean_d)
                else:
                    cZ = int(np.mean(distance_list))
                if 250 < cZ < 2500:
                    arucoPos.append([cX,cY,cZ,1,markerID])
                    #pos = [cX,cY,cZ]
            total = 0
            for sublist in arucoPos:               
                total += sublist[3]

            if total!= 0 and total == 2:#len(arucoID):
                arucoPos.sort(key=lambda x: x[0])
                ConfigGS.VisResult = 1
                print(arucoPos)
                return arucoPos
        print("return None")
        return None


    #0x87 识别二维码
    def getAllArucoPos(self,img,depth,intr_matrix,intr_coeffs,arucoLength = 0.045,arucoID = []):
        ConfigGS.VisResult = 0
        imgBak = deepcopy(img)
        alpha = 0.7
        img2 = cv2.convertScaleAbs(img, alpha=1.5)
        img2 = cv2.GaussianBlur(img2, (3, 3), 0)
        gray2 = cv2.cvtColor(img2, cv2.COLOR_BGR2GRAY)

        img = cv2.convertScaleAbs(img, alpha=0.7)
        img = cv2.GaussianBlur(img, (3, 3), 0)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        #gray = cv2.equalizeHist(gray)
        cv2.imshow("img-code-gray", gray)
                #print("Img_color2")
        cv2.waitKey(1)
        aruco_dict = aruco.Dictionary_get(cv2.aruco.DICT_APRILTAG_36h11)
        parameters = aruco.DetectorParameters_create()
        arucoPos = []
        #for i in arucoID:
        #    arucoPos.append([0,0,0,0,i])
        font = cv2.FONT_HERSHEY_SIMPLEX
        corners2, ids2, rejected_img_points2 = aruco.detectMarkers(gray2, aruco_dict, parameters=parameters)
        corners1, ids1, rejected_img_points1 = aruco.detectMarkers(gray, aruco_dict, parameters=parameters)
        if ids1 is None and ids2 is not None:
            ids = ids2
            corners = corners2
            rejected_img_points = rejected_img_points2
        elif ids2 is None and ids1 is not None:
            ids = ids1
            corners = corners1
            rejected_img_points = rejected_img_points1
        elif ids1 is not None and ids2 is not None:
            if len(ids1) >= len(ids2):
                ids = ids1
                corners = corners1
                rejected_img_points = rejected_img_points1
            else:
                ids = ids2
                corners = corners2
                rejected_img_points = rejected_img_points2
        else:
            ids = None
            corners = None
            rejected_img_points = None
        # print("ids"
        # print("detectMarkers")
        # if ids is None:
        #     print("none")
        #     alpha = 1.5
        #     img = cv2.convertScaleAbs(imgBak, alpha=alpha)
        #     img = cv2.GaussianBlur(img, (3, 3), 0)
        #     gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        #     corners, ids, rejected_img_points = aruco.detectMarkers(gray, aruco_dict, parameters=parameters)
        # elif len(ids) < 2:
        #     print("none2")
        #     alpha = 1.5
        #     img = cv2.convertScaleAbs(imgBak, alpha=alpha)
        #     img = cv2.GaussianBlur(img, (3, 3), 0)
        #     gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        #     corners, ids, rejected_img_points = aruco.detectMarkers(gray, aruco_dict, parameters=parameters)
        if np.all(ids != None):
            ids = ids.flatten()
            rvec, tvec, markerPoints = aruco.estimatePoseSingleMarkers(corners, arucoLength, intr_matrix, intr_coeffs)
            #for i in range(0, ids.size):
            #    # draw axis for the aruco markers
            #    cv2.drawFrameAxes(img, intr_matrix, intr_coeffs, rvec[i], tvec[i], 0.1)
            aruco.drawDetectedMarkers(img, corners)
            print(ids)
            for (markerCorner, markerID) in zip(corners, ids):
                print(markerID)
                #if markerID in arucoID:
                    #id_index = arucoID.index(markerID)

                rvec, tvec, markerPoints = cv2.aruco.estimatePoseSingleMarkers(markerCorner, arucoLength, intr_matrix, intr_coeffs)
                (rvec-tvec).any() 
                corners = markerCorner.reshape((4, 2))
                (topLeft, topRight, bottomRight, bottomLeft) = corners
                # convert each of the (x, y)-coordinate pairs to integers
                topRight = (int(topRight[0]), int(topRight[1]))
                bottomRight = (int(bottomRight[0]), int(bottomRight[1]))
                bottomLeft = (int(bottomLeft[0]), int(bottomLeft[1]))
                topLeft = (int(topLeft[0]), int(topLeft[1]))
                cX = int((topLeft[0] + bottomRight[0]) / 2.0)
                cY = int((topLeft[1] + bottomRight[1]) / 2.0)
                cZ = 300#depth[cY,cX]
                #print("cZ",cZ)
                randnum = 100
                min_val = int(np.sqrt((topRight[0] - bottomLeft[0])**2 + (topRight[1] - bottomLeft[1])**2) / 3)
                print("min_val = ",min_val)
                distance_list = []
                mid_pos = [cX, cY] #确定索引深度的中心像素位置左上角和右下角相加在/2
                cv2.circle(img,mid_pos, 2, (255, 0, 0), 2)
                cv2.imshow("img-code", img)
                #print("Img_color2")
                cv2.waitKey(1)
                getDistTime = time.time()
                while len(distance_list) <= 1:
                    for i in range(randnum):
                        biasX = random.randint(-min_val, min_val)
                        biasY = random.randint(-min_val, min_val)
                        dist = depth[int(mid_pos[1] + biasY), int(mid_pos[0] + biasX)]
                        #print(dist)
                        if (1000) > dist > (200) :
                            distance_list.append(dist)
                    if abs(getDistTime - time.time()) > 1:
                        print("getDistTime - time.time()------------------")
                        return None
                mean_d = np.mean(distance_list)
                distance_list = np.array(distance_list)
                distance_list = np.sort(distance_list)[randnum//2-randnum//4:randnum//2+randnum//4] #冒泡排序+中值滤波
                if math.isnan(np.mean(distance_list)):
                    cZ = int(mean_d)
                else:
                    cZ = int(np.mean(distance_list))
                if 250 < cZ < 2500:
                    arucoPos.append([cX,cY,cZ,1,markerID])
                    #pos = [cX,cY,cZ]
            total = 0
            for sublist in arucoPos:               
                total += sublist[3]
            if total > 0:
                return arucoPos
            # if total!= 0 and total == 2:#len(arucoID):
            #     arucoPos.sort(key=lambda x: x[0])
            #     ConfigGS.VisResult = 1
            #     print(arucoPos)
            #     return arucoPos
        print("return None")
        return None

    def drawHooksPt(self,Img_color,D,xAdd,yAdd,zAdd,xVector,yVector,zVector):
        hooksPts = []
        hooksPts.append(D + (0   + xAdd) * xVector + (42  + yAdd) * yVector + (-55  + zAdd) * zVector)
        hooksPts.append(D + (0   + xAdd) * xVector + (0   + yAdd) * yVector + (-45  + zAdd) * zVector)
        hooksPts.append(D + (0   + xAdd) * xVector + (0   + yAdd) * yVector + (0    + zAdd) * zVector)
        hooksPts.append(D + (0   + xAdd) * xVector + (150 + yAdd) * yVector + (-10  + zAdd) * zVector)
        hooksPts.append(D + (0   + xAdd) * xVector + (290 + 0 + yAdd) * yVector + (-90 + 10  + zAdd) * zVector)
        hooksPts.append(D + (10   + xAdd) * xVector + (195 + 20 + yAdd) * yVector + (-255 + 10 + zAdd) * zVector)

        hooksPts.append(D + (30  + xAdd) * xVector + (0 + yAdd) * yVector + (-45  + zAdd) * zVector)
        hooksPts.append(D + (30  + xAdd) * xVector + (-35 + 20 + yAdd) * yVector + (-235 + zAdd) * zVector)
        
        hooksPtL = D + (-4.5  + xAdd) * xVector + (42  + yAdd) * yVector + (-55  + zAdd) * zVector
        hooksPtR = D + ( 4.5  + xAdd) * xVector + (42  + yAdd) * yVector + (-55  + zAdd) * zVector
        num = 0
        pt_5 = None
        pt_7 = None
        for hooksPt in hooksPts:
            num +=1
            pt = rs.rs2_project_point_to_pixel(self.depth_intrin,[hooksPt[0],hooksPt[1],hooksPt[2]])
            if num == 1:
                pt_L = rs.rs2_project_point_to_pixel(self.depth_intrin,[hooksPtL[0],hooksPtL[1],hooksPtL[2]])
                pt_R = rs.rs2_project_point_to_pixel(self.depth_intrin,[hooksPtR[0],hooksPtR[1],hooksPtR[2]])
                if np.isnan(pt_L[0]) or np.isnan(pt_R[0]):
                    print(hooksPtL)
                    print(hooksPtR)
                    print(pt_L)
                    print(pt_R)
                    print("np.isnan(pt_L[0]) or np.isnan(pt_R[0])")
                else:
                    print("np.isnan(pt_L[0]) is ")
                    cv2.circle(Img_color,(int(pt_L[0]),int(pt_L[1])),1,(0,0,255),1)
                    cv2.circle(Img_color,(int(pt_R[0]),int(pt_R[1])),1,(0,0,255),1)
            if np.isnan(pt[0]):
                continue
            if num == 5:
                pt_5 = int(pt[0]),int(pt[1])
            if num == 6:
                pt_6 = int(pt[0]),int(pt[1])
                if pt_5 is not None:
                    cv2.line(Img_color,pt_5,pt_6, (0, 255, 255), 2)
            if num == 7:
                pt_7 = int(pt[0]),int(pt[1])
                
            if num == 8:
                pt_8 = int(pt[0]),int(pt[1])
                if pt_7 is not None:
                    cv2.line(Img_color,pt_7,pt_8, (0, 255, 255), 2)
            cv2.circle(Img_color,(int(pt[0]),int(pt[1])),1,(0,0,255),1)
            cv2.putText(Img_color,str(num), (int(pt[0]),int(pt[1])-10), cv2.FONT_HERSHEY_SIMPLEX, 
                0.7,(0,0,255), 1, cv2.LINE_AA)
            cv2.putText(Img_color,"x:"+str(round(int(hooksPt[0]*10)/100, 1)), (int(pt[0]),int(pt[1])-75), cv2.FONT_HERSHEY_SIMPLEX, 
                0.4,(0,255,0), 1, cv2.LINE_AA)
            cv2.putText(Img_color,"y:"+str(round(int(hooksPt[1]*10)/100, 1)), (int(pt[0]),int(pt[1])-50), cv2.FONT_HERSHEY_SIMPLEX, 
                0.4,(0,255,0), 1, cv2.LINE_AA)
            cv2.putText(Img_color,"z:"+str(round(int(hooksPt[2]*10)/100, 1)), (int(pt[0]),int(pt[1])-25), cv2.FONT_HERSHEY_SIMPLEX, 
                0.4,(0,255,0), 1, cv2.LINE_AA)
        return Img_color,hooksPts
    #0x8D 识别纸箱抓取位置
    def grab_box_pos(self,img,depth_color,boxLR = 0): 
        t0 = time.time()
        data = []
        ConfigGS.VisResult = 0
        addX = 150
        addY = 250
        addLRX = 200
        img3 = deepcopy(img)
        imgh = depth_color.shape[0]
        imgw = depth_color.shape[1]
        self.img_new = np.zeros((imgh,imgw),np.uint8)
        self.img_new2 = np.zeros((imgh,imgw),np.uint8)
        self.img_new = np.where(depth_color <= 300 ,125,self.img_new)
        self.img_new = np.where(depth_color >= 500 ,125,self.img_new)
       
        self.img_new2 = np.where(self.img_new == 0 ,255,self.img_new2)
        cv2.imshow('self.img_new2',self.img_new2)

        t1 = time.time()
        print(f'T1 Done. ({t1 - t0:.3f}s)')

        img3 = cv2.bitwise_and(img3,img3, mask= self.img_new2)
        img2 = cv2.inRange(img3,  np.array([0, 0, 0]),  np.array([255, 255, 255]))
        res = cv2.bitwise_and(img3,img3, mask= img2)
        if boxLR == 0:
            res = img3[int(imgh/2 - addY):int(imgh/2 + addY),int(imgw/2 - addX - addLRX):int(imgw/2 + addX)]
            cv2.rectangle(img,(int(imgw/2 - addX - addLRX),int(imgh/2 - addY)), (int(imgw/2 + addX),int(imgh/2 + addY)), (0, 255, 0), 2)
        else:
            res = img3[int(imgh/2 - addY):int(imgh/2 + addY),int(imgw/2 - addX):int(imgw/2 + addX + addLRX)]
            cv2.rectangle(img,(int(imgw/2 - addX),int(imgh/2 - addY)), (int(imgw/2 + addX +addLRX),int(imgh/2 + addY)), (0, 255, 0), 2)
        
        cv2.imshow('self.rectangle',img)
        resh = res.shape[0]
        resw = res.shape[1]        
        kernel = np.ones((10,10),np.uint8)  #设置kenenel大小
        res = cv2.morphologyEx(res,cv2.MORPH_CLOSE,kernel)#MORPH_CLOSE MORPH_OPEN
        res = cv2.GaussianBlur(res, (3, 3), 0)
        gray = cv2.cvtColor(res, cv2.COLOR_BGR2GRAY)
        cv2.imshow("gray", gray)
        edges = cv2.Canny(gray, 20,80)
        kernel = np.ones((2, 2), np.uint8)
        edges = cv2.dilate(edges, kernel, iterations = 1)
        kernel = np.ones((2,2),np.uint8)  #设置kenenel大小
        edges = cv2.morphologyEx(edges,cv2.MORPH_CLOSE,kernel)#MORPH_CLOSE MORPH_OPEN
        cv2.imshow("canny", edges)
        lines = cv2.HoughLinesP(edges,1,np.pi/180,int(resh/4),minLineLength=int(resh/3),maxLineGap=resh-1)

        t2 = time.time()
        print(f'T2 Done. ({t2 - t1:.3f}s)')
        if lines is None:
            return
        if boxLR == 0:
            midX = int(imgw)
        else:
            midX = 0        
        midY = int(imgh/2)
        midA = 0
        listA = []
        pt1 = [0,0]
        pt2 = [0,0]
        for line in lines:
            x1,y1,x2,y2 = line[0]
            a = calLineAngle(x1,y1,x2,y2)
            if abs(a) <= 70:
                continue
            ptIntrsect = calculateLineIntersection((0,int(resh)),(resw,int(resh)),(x1,y1),(x2,y2))
            #ptIntrsect = calculateLineIntersection((int(resw/2),0),(int(resw/2),resh),(x1,y1),(x2,y2))
            if ptIntrsect is None:
                continue
            if a < 0:
                a = -90 - a
            else:
                a = 90 - a
            listA.append(a)
            if boxLR == 0:
                if ptIntrsect[0] < midX:
                    midX = ptIntrsect[0]
                    midY = int(imgh/2 + addY)
            else:
                if ptIntrsect[0] > midX:
                    midX = ptIntrsect[0]
                    midY = int(imgh/2 + addY)
        _,midA = findMostConcentratedValue(listA)
        #midY = midY + int(imgh/2 - addY) addLRX
        if boxLR == 0:
            midX = midX + int(imgw/2 - addX - addLRX)
        else:
            midX = midX + int(imgw/2 - addX)        
        # 计算直线的斜率
        slope = -np.tan(np.radians(midA))
        intercept_b = midY - slope * midX
        x1 = (int(midX) - 50)
        x2 = (int(midX) + 50)
        y1 = int(slope * x1 + intercept_b)
        y2 = int(slope * x2 + intercept_b)
        cv2.circle(img,(midX,midY),2,(255,0,0),2)
        cv2.line( img,(x1,y1),(x2,y2),(125,125,0),1)

        distance_list = []
        min_val = 30
        mid_pos = [midX, midY] #确定索引深度的中心像素位置左上角和右下角相加在/2
        getDistTime = time.time()
        randnum = 100
        while len(distance_list) <= 1:
            for i in range(randnum):
                biasY = random.randint(-80, 80)
                if boxLR == 0:
                    biasX = random.randint(0, min_val)
                else:
                    biasX = random.randint(-min_val, 0)
                dist = depth_color[int(mid_pos[1] + biasY), int(mid_pos[0] + biasX)]
                if 500 > dist > 300 :
                    distance_list.append(dist)
                    cv2.circle(img,(int(mid_pos[0] + biasX),int(mid_pos[1] + biasY)),1,(0,125,0),1)
            if abs(getDistTime - time.time()) > 1:
                return None
        print(distance_list)
        mean_d = np.mean(distance_list)
        distance_list = np.array(distance_list)
        distance_list = np.sort(distance_list)[randnum//2-randnum//4:randnum//2+randnum//4] #冒泡排序+中值滤波
        if math.isnan(np.mean(distance_list)):
            z = int(mean_d)
        else:
            z = int(np.mean(distance_list))

        pos = [midX,midY,z,midA]
        ConfigGS.VisResult = 1
        cv2.imshow("img", img)
        return pos

    def get_box(self,depth_color,img_color):
        imgh = depth_color.shape[0]
        imgw = depth_color.shape[1]
        self.img_new = np.zeros((imgh,imgw),np.uint8)
        #print(img_new.shape)
        self.img_new = np.where(depth_color <= 800,125,self.img_new)
        self.img_new = np.where(depth_color >= 1000,125, self.img_new)
        self.ShapeDetection(self.img_new,img_color)

    def center_rectangle(self,img,box,line_point1,line_point2):
        angle = []
        angle.append(math.atan2(box[0][1]-360,box[0][0]-640)/math.pi*180)
        angle.append(math.atan2(box[1][1]-360,box[1][0]-640)/math.pi*180)
        angle.append(math.atan2(box[2][1]-360,box[2][0]-640)/math.pi*180)
        angle.append(math.atan2(box[3][1]-360,box[3][0]-640)/math.pi*180)

        for i in range(0,4):
            for j in range (i+1,4):
                if angle[i]> angle[j]:
                     angle_1 = angle[i]
                     angle[i] = angle[j]
                     angle[j] = angle_1
                     box_1 = np.array([box[i][0],box[i][1]])
                     box[i] = np.array([box[j][0],box[j][1]])
                     box[j] = box_1
        center1 = []
        center2 = []
        if (box[0][0]-box[1][0])**2 + (box[0][1]-box[1][1])**2>(box[1][0]-box[2][0])**2 + (box[1][1]-box[2][1])**2:
            center1.append([int((box[0][0]+box[3][0])/2),int((box[0][1]+box[3][1])/2)])
            center1.append([int((box[1][0]+box[2][0])/2),int((box[1][1]+box[2][1])/2)])

            center2.append([int((box[0][0]+box[1][0])/2),int((box[0][1]+box[1][1])/2)])
            center2.append([int((box[2][0]+box[3][0])/2),int((box[2][1]+box[3][1])/2)])
        else:
            center1.append([int((box[0][0]+box[1][0])/2),int((box[0][1]+box[1][1])/2)])
            center1.append([int((box[2][0]+box[3][0])/2),int((box[2][1]+box[3][1])/2)])

            center2.append([int((box[0][0]+box[3][0])/2),int((box[0][1]+box[3][1])/2)])
            center2.append([int((box[1][0]+box[2][0])/2),int((box[1][1]+box[2][1])/2)])
        point = [int((box[0][0]+box[1][0]+box[2][0]+box[3][0])/4),int((box[0][1]+box[1][1]+box[2][1]+box[3][1])/4)]
        x = point[0]
        y = point[1]
        point = [x,y]
        str_distance = math.sqrt(((center2[0][0]-center2[1][0])**2) + ((center2[0][1]-center2[1][1])**2))/20
        if line_point1[0] - line_point2[0] == 0:
            distance = line_point2[0]-point[0]
        elif line_point1[1] - line_point2[1] == 0:
            distance = line_point2[1]-point[1]
        else:
            k3 = (line_point1[1] - line_point2[1]) / (line_point1[0] - line_point2[0])
            b3 = line_point2[1] - k3 * line_point2[0]

            k4 = -k3
            b4 = point[1] - k4 * point[0]            
            x1 = (b3 - b4) / (k4 - k3)
            y1 = k3 * x1 + b3
            point1=[x1,y1]
            #print('point1=',point1)
            distance = math.sqrt(((point[0] - x1) ** 2) + ((point[1] - y1) ** 2))
            #print("distance =", distance)
        cv2.line(img, (center1[0][0], center1[0][1]), (center1[1][0], center1[1][1]), (255, 0, 0), 1) 
        cv2.line(img, (center2[0][0], center2[0][1]), (center2[1][0], center2[1][1]), (0, 255, 0), 1) 
        cv2.imshow('centet_lines', img)
        list = []
        if str_distance > distance :
            line = [line_point1, line_point2]
            list = line
        return list

    def get(self):
        return self.camera_coordinate1,self.camera_coordinate2,self.camera_coordinate3,self.camera_coordinate4,self.camera_coordinate5,self.camera_coordinate6

    def clear(self):
        self.camera_coordinate1=[]
        self.camera_coordinate2=[]
        self.camera_coordinate3=[]
        self.camera_coordinate4=[]
        self.camera_coordinate5=[]
        self.camera_coordinate6=[]
        self.state = 0

    def get_state(self):
        return self.state

    def traversal(self):
        #print("box = ",self.box)
        for i in range(3):
            if self.box[i][0]>480:
                self.box[i][0]=480
            if self.box[i][1]>640:
                self.box[i][1]=640
            if self.box[i][1]<0:
                self.box[i][1]=-self.box[i][1]
        for i in range(self.box[0][0],self.box[1][0]):
            for j in range(self.box[1][1],self.box[2][1]):
                self.dis = self.depth_frame.get_distance(i,j)*1000
                #print("dis=",self.dis)
                if self.dis>=800 and self.dis<=1160:
                    self.depth = self.depth+self.dis
                    self.depth_count = self.depth_count+1

        if self.depth_count !=0:
            self.avg_depth =self.depth/self.depth_count
            self.depth=0
            self.depth_count=0
            self.camera_coordinate6 = rs.rs2_deproject_pixel_to_point(self.depth_intrin, self.box[0], self.avg_depth)
            self.camera_coordinate5 = rs.rs2_deproject_pixel_to_point(self.depth_intrin, self.box[1], self.avg_depth)
            self.camera_coordinate3 = rs.rs2_deproject_pixel_to_point(self.depth_intrin, self.box[2], self.avg_depth)
            self.camera_coordinate4 = rs.rs2_deproject_pixel_to_point(self.depth_intrin, self.box[3], self.avg_depth)
            self.state = 1

    def saveCsv(self,img,rawImg,datas,mode,com,result,imageId,startTime,depthImg=None,diagnostic=None):
        if ConfigGS.testParam['saveMode']:
            print('saveData')
            saveData = list()
            #识别开始时间
            #识别计数原始图像
            #imageId = 1
            #识别结束时间
            endTime = time.time()
            #识别使用时间
            useTime = endTime - startTime
            #文件名
            saveTime = time.strftime('_%Y_%m_%d_%H_%M_%S')
            saveName = str(mode) + "_" + str(imageId) + "_"  + saveTime
            saveRawImgName = 'raw_'+ saveName
            #存储计数和日期
            saveData.append(imageId)
            saveData.append(saveTime)
            #存储数据
            saveData.append(mode)
            saveData.append(com)
            saveData.append(result)
            saveData.append(useTime)
            try:

                if type(datas) == list:
                    for data in datas:
                        if type(data) == list:
                            for _data in data:
                                if type(_data) == dict:
                                    for key,value in _data.items():
                                        saveData.append(key)
                                        saveData.append(value)
                                else:
                                    saveData.append(_data)
                        elif type(data) == dict:
                            for key,value in data.items():
                                saveData.append(key)
                                saveData.append(value)
                        else:
                            saveData.append(data)

                elif type(datas) == dict:
                    for key,value in datas.items():
                        saveData.append(key)
                        saveData.append(value)
                else:
                    saveData.append(datas)

                '''
                print(dates)
                if type(dates) == int:
                    print(1)
                    print(dates)
                    saveData.append(dates)
                else:
                    print(type(dates))
                    for date in dates:
                        print(type(date))
                        if type(date) == dict:
                            for key,value in date.items():
                                if type(value) == dict:
                                    for _key,_value in value.items():
                                        saveData.append(_key)
                                        saveData.append(_value)
                                        print(2)
                                        print(_value)
                                else:
                                    saveData.append(key)
                                    saveData.append(value)
                                    print(3)
                                    print(value)
                        else:
                            for i in date:
                                if type(date) == dict:
                                    for key,value in date.items():
                                        if type(value) == dict:
                                            for _key,_value in value.items():
                                                saveData.append(_key)
                                                saveData.append(_value)
                                                print(4)
                                                print(_value)
                                        else:
                                            saveData.append(key)
                                            saveData.append(value)
                                            print(5)
                                            print(value)
                                else:
                                    print(type(i))
                                    saveData.append(i)
                                    print(6)
                                    print(i)
                '''
            #存储识别使用时间
            #保存图片
                directory = VIS_IMAGE_ROOT
                today = datetime.datetime.now().strftime("%Y%m%d")
                folderPath = os.path.join(directory, today)
                if not os.path.exists(folderPath):
                    os.makedirs(folderPath)

                # folderPath = "./image"
                # if not os.path.exists(folderPath):
                #     os.makedirs(folderPath)
                filePath = os.path.join(folderPath, saveName + ".jpg")
                cv2.imwrite(filePath, img)
                rawFilePath = os.path.join(folderPath, saveRawImgName + ".jpg")
                cv2.imwrite(rawFilePath, rawImg)
                #深度图独立开关：保存为16-bit PNG
                if depthImg is not None and ConfigGS.testParam.get('saveDepth', False):
                    depthPath = os.path.join(folderPath, 'depth_' + saveName + '.png')
                    cv2.imwrite(depthPath, depthImg)

                if diagnostic is not None:
                    with open(os.path.join(folderPath, saveName + '.json'), 'w', encoding='utf-8') as metadata:
                        json.dump(diagnostic, metadata, ensure_ascii=False, indent=2)

                WriteDataFile = os.path.join(folderPath, 'Data.csv')
                #WriteDataFile = 'Data.csv'
                with open(WriteDataFile, "a+", newline='') as f:
                    # with open(birth_weight_file, "w") as f:
                    writer = csv.writer(f)
                    writer.writerow(saveData)
                    f.close()
            except Exception as e:
                print("saveCsv error: {}".format(e))


def movingAverage(a,n):
    if a is not None:
        if len(a) <= n:
            ret,mean_n = findMostConcentratedValue(a)
            if np.isnan(mean_n):
                print(a)                
            return False,mean_n
        else:
            ret,mean_n = findMostConcentratedValue(a)
            a.remove(a[0])
            #a.remove(np.min(a))
            #a.remove(np.max(a))  
            if np.isnan(mean_n):
                print(a)              
            return ret,mean_n
    else:
        return False,0

def findMostConcentratedValue(arr):
    if arr is None:
        return False,0
    # 计算数组的均值和标准差（方差开根号）
    mu, std = norm.fit(arr)
    if len(arr) <= 2:
        mean_in_range = np.mean(arr)
        return True,mean_in_range
    # 找到“最集中”的区间
    interval = norm.interval(0.68, mu, std)
    if np.isnan(interval[0]) or np.isnan(interval[1]):
        mean_in_range = np.mean(arr)
        if np.isnan(mean_in_range):
            print(arr)
    else:
        # 计算范围内的平均值并显示在图像上
        arr_t = [i for i in arr if interval[0] <= i <= interval[1]]
        if len(arr_t) >= 1:
            mean_in_range = np.mean(arr_t)
        else:
            mean_in_range = np.mean(arr)

        if np.isnan(mean_in_range):
            print(arr)
    return True,mean_in_range

def midPoint(ptA, ptB):
    return (int((ptA[0] + ptB[0]) * 0.5), int((ptA[1] + ptB[1]) * 0.5))

def calculateLineIntersection(segment1Start, segment1End, segment2Start, segment2End):
    segment1Vector = np.array(segment1End) - np.array(segment1Start)
    segment2Vector = np.array(segment2End) - np.array(segment2Start)
    segment1Perpendicular = np.array([-segment1Vector[1], segment1Vector[0]])
    coefficientMatrix = np.column_stack((segment1Vector, -segment2Vector))
    if np.linalg.det(coefficientMatrix) == 0:
        # 线段平行，无交点
        return None    
    # 计算线段交点的参数
    parameter = np.linalg.solve(coefficientMatrix, np.array(segment2Start) - np.array(segment1Start))    
    # 检查交点是否位于两个线段之间
    #if 0 <= parameter[0] <= 1 and 0 <= parameter[1] <= 1:
    intersectionPoint = np.array(segment1Start) + parameter[0] * segment1Vector
    return intersectionPoint.astype("int")

def sortMultiDimensionalArray(array):
    try:
        sortedArray = array[array[:,0].argsort()]
        return sortedArray
    except Exception as e:
        print("sortMultiDimensionalArray Error:" + str(e.args))

def areaToRect(img,x1,y1,x2,y2):
    imgh = img.shape[0]
    imgw = img.shape[1]
    img[0:y1,0:imgw] = 0
    img[y2:imgh,0:imgw] = 0
    img[0:imgh,0:x1] = 0
    img[0:imgh,x2:imgw] = 0
    return img

def searchMidDepth(depth_color,x,y,min_val = 50,randnum = 50,maxD = 900,minD = 750 ,img = None):
    distance_list = []
    mid_pos = [x, y] #确定索引深度的中心像素位置左上角和右下角相加在/2
    getDistTime = time.time()
    while len(distance_list) <= 1:
        for i in range(randnum):
            biasX = random.randint(-min_val, min_val)
            biasY = random.randint(-min_val, min_val)
            adX = int(mid_pos[0] + biasX)
            adY = int(mid_pos[1] + biasY)
            adX = adX if adX > 0 else 0
            adX = 1279 if adX > 1279 else adX
            adY = adY if adY > 0 else 0
            adY = 719 if adY > 719 else adY
            
            dist = depth_color[adY, adX]
            if maxD > dist > minD :
                distance_list.append(dist)
                if img is not None:
                    cv2.circle(img,(adX,adY),1,(0,255,0),1)
        if abs(getDistTime - time.time()) > 1:
            return None

    mean_d = np.mean(distance_list)
    distance_list = np.array(distance_list)
    distance_list = np.sort(distance_list)[randnum//2-randnum//4:randnum//2+randnum//4] #冒泡排序+中值滤波
    if math.isnan(np.mean(distance_list)):
        z = int(mean_d)
    else:
        z = int(np.mean(distance_list))
    return z
'''
def searchHookDepth(depth_color,x,y,TB = 1,minValX = 30,minValY = 30,randnum = 60,maxD = 500,minD = 200 ,img = None):
    distance_list = []
    mid_pos = [x, y] #确定索引深度的中心像素位置左上角和右下角相加在/2
    getDistTime = time.time()
    while len(distance_list) <= 1:
        for i in range(randnum):
            biasX = random.randint(-minValX, minValX)            
            biasY = abs(random.randint(0, minValY))*TB
            if TB == 0:
                biasY = random.randint(-minValY, minValY)
            adX = int(mid_pos[0] + biasX)
            adY = int(mid_pos[1] + biasY)
            adX = adX if adX > 0 else 0
            adX = 1279 if adX > 1279 else adX
            adY = adY if adY > 0 else 0
            adY = 719 if adY > 719 else adY
            
            dist = depth_color[adY, adX]
            if maxD > dist > minD :
                distance_list.append(dist)
                if img is not None:
                    cv2.circle(img,(adX,adY),1,(0,255,0),1)
        if abs(getDistTime - time.time()) > 1:
            return None
        #if len(distance_list)<= (randnum * 0.15):
        #    return None
    mean_d = np.mean(distance_list)
    distance_list = np.array(distance_list)
    distance_list = np.sort(distance_list)[randnum//2-randnum//4:randnum//2+randnum//4] #冒泡排序+中值滤波
    if math.isnan(np.mean(distance_list)):
        z = int(mean_d)
    else:
        z = int(np.mean(distance_list))
    return z
'''
def calLineAngle(x1, y1, x2, y2):
    if x2 > x1:
        dx = x2 - x1
        dy = y2 - y1
    else:
        dx = x1 - x2
        dy = y1 - y2
    angle = math.atan2(dy, dx)
    angle_degrees = math.degrees(angle)
    angle_rounded = round(angle_degrees, 1)
    return angle_rounded

def calDist(pt1, pt2):
    x1, y1 = pt1
    x2, y2 = pt2
    return int(math.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2))

def extendLineToY(x1, y1, x2, y2, target_y,target_y2):
    # 计算线段延伸到目标y的点的x坐标
    extended_x = int(x1 + (x2 - x1) * (target_y - y1) / (y2 - y1))
    extended_x2 = int(x1 + (x2 - x1) * (target_y2 - y1) / (y2 - y1))
    return extended_x,target_y,extended_x2,target_y2

def findPointOnLineSegment(x1, y1, x2, y2, p):
    # 计算点C的坐标
    c_x = int(x1+(x2-x1)*p)
    c_y = int(y1+(y2-y1)*p)
    
    return c_x, c_y
def calculateDistance3d(x1, y1, z1, x2, y2, z2):
    distance = math.sqrt((x2 - x1)**2 + (y2 - y1)**2 + (z2 - z1)**2)
    return int(distance)

def findYZVector(a, b, c):
    normal_vector = np.cross(b - a, c - a)  
    perpendicular = np.cross(normal_vector, b - a)
    z_vector = normal_vector / np.linalg.norm(normal_vector)
    y_vector = perpendicular / np.linalg.norm(perpendicular)
    if z_vector[2] < 0:
        z_vector = -z_vector
    if y_vector[1] < 0:
        y_vector = -y_vector
    return z_vector,y_vector

def findDataSegment(data,threshold = 50, size = 10):
    data_sorted = sorted(data)  # 对数据进行排序
    segment_start = None
    segment_end = None
    
    for i in range(len(data_sorted) - threshold):
        if abs(data_sorted[i] - data_sorted[i+threshold]) < size:
            return data_sorted[i:i+threshold]
    return None

def findPointD(a, b, c):
    # 计算向量 AC 和 AB
    ac = c - a
    ab = b - a

    # 计算向量 AC 在向量 AB 上的投影
    ac_ab_proj = np.dot(ac, ab) / np.dot(ab, ab) * ab

    # 计算向量 CD
    cd = ac - ac_ab_proj

    # 计算点 D 的坐标
    d = c - cd

    return d

def getHooksPt(D):
    allPixX = [row[0] for row in D]
    allPixY = [row[1] for row in D]
    allPosX = [row[2] for row in D]
    allPosY = [row[3] for row in D]
    allPosZ = [row[4] for row in D]
    _,PixX = findMostConcentratedValue(allPixX)
    _,PixY = findMostConcentratedValue(allPixY)
    _,PosX = findMostConcentratedValue(allPosX)
    _,PosY = findMostConcentratedValue(allPosY)
    _,PosZ = findMostConcentratedValue(allPosZ)
    return [int(PixX),int(PixY),int(PosX),int(PosY),int(PosZ)]

def getAveragePoints(contour, box, num_segments):
    # box是minAreaRect返回的矩形顶点
    # num_sections是要分割的部分数，这里是11，所以分割线数是10
    height = abs(box[2][1] - box[0][1])  # 矩形的高度
    print("height",height)
    segment_height = height / num_segments  # 每个分段的高度
    segment_positions = [box[0][1] + i * segment_height for i in range(1, num_segments)]

  
    # 存储交点坐标
    intersection_points = []
    meetPts = []
    # 对于每条分割线
    for height in segment_positions:
        # 创建一个从左到右的射线，用于找到交点
        # 这里只是一个示例，实际应用中需要根据矩形的旋转角度调整射线的方向

        meetPt = []
        # 找到射线与轮廓的交点
        # 使用cv2.pointPolygonTest来检测点是否在轮廓上
        for point in contour:
            if (point[0][1]) == int(height):
                meetPt.append(point[0])
                '''
                found = False
                if len(meetPt) > 0: 
                    for x,y in meetPt:
                        if x == point[0][0]:
                            found = True
                    if found == False:
                        meetPt.append(point[0])
                else:
                    meetPt.append(point[0])
                    #print(f'point[0] = {point[0]}')
                '''
                #if point[0].all() not in meetPt:
                 #   meetPt.append(point[0])
                # 这里需要添加逻辑来确定点是否在射线上
                # 如果在射线上，将其添加到交点列表中
        #print(meetPt)
        if len(meetPt) == 2 and abs(meetPt[0][0] - meetPt[1][0]) >= 10:
            meetPtAve = [int((meetPt[0][0] + meetPt[1][0]) / 2 ),int((meetPt[0][1] + meetPt[1][1]) / 2 )]
            meetPts.append(meetPtAve)
        #else:
            #print(meetPt)
    
    # 计算平均值
    # 这里需要添加逻辑来计算所有交点的平均值
    
    # 返回平均值列表
    return meetPts

def searchHookDepth(mask,depth_color,x,y,TB = 1,minValX = 30,minValY = 30,randnum = 60,maxD = 500,minD = 200 ,img = None):
    distance_list = []
    mid_pos = [x, y] #确定索引深度的中心像素位置左上角和右下角相加在/2
    getDistTime = time.time()
    while len(distance_list) <= 1:
        for i in range(randnum):
            biasX = random.randint(-minValX, minValX)            
            biasY = abs(random.randint(0, minValY))*TB
            if TB == 0:
                biasY = random.randint(-minValY, minValY)
            adX = int(mid_pos[0] + biasX)
            adY = int(mid_pos[1] + biasY)
            adX = adX if adX > 0 else 0
            adX = 1279 if adX > 1279 else adX
            adY = adY if adY > 0 else 0
            adY = 719 if adY > 719 else adY
            if mask[adY, adX] == 0:
                continue
            dist = depth_color[adY, adX]
            if maxD > dist > minD :
                distance_list.append(dist)
                if img is not None:
                    cv2.circle(img,(adX,adY),1,(0,255,0),1)
        if abs(getDistTime - time.time()) > 0.15:
            return None
        #if len(distance_list)<= (randnum * 0.15):
        #    return None
    mean_d = np.mean(distance_list)
    distance_list = np.array(distance_list)
    distance_list = np.sort(distance_list)[randnum//2-randnum//4:randnum//2+randnum//4] #冒泡排序+中值滤波
    if math.isnan(np.mean(distance_list)):
        z = int(mean_d)
    else:
        z = int(np.mean(distance_list))
    return z

def calLinePtC(pt1, pt2, d):
    L = calDist(pt1, pt2)
    p = d/L
    x = pt1[0] + (pt2[0] - pt1[0]) * p
    y = pt1[1] + (pt2[1] - pt1[1]) * p
    return int(x),int(y)

def extendLineToYZ(x1, y1, z1, x2, y2, z2, target_y,target_y2):
    # 计算线段延伸到目标y的点的x坐标
    extended_x = int(x1 + (x2 - x1) * (target_y - y1) / (y2 - y1))
    extended_x2 = int(x1 + (x2 - x1) * (target_y2 - y1) / (y2 - y1))
    extended_z = int(z1 + (z2 - z1) * (target_y - y1) / (y2 - y1))
    extended_z2 = int(z1 + (z2 - z1) * (target_y2 - y1) / (y2 - y1))
    return extended_x,target_y,extended_z,extended_x2,target_y2,extended_z2
