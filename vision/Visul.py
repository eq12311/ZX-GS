#!/usr/bin/env python3
# coding:utf-8
from ast import Return
from base64 import b16decode
from copy import deepcopy
from re import T
from stringprep import c22_specials
from unittest import result
import pyrealsense2 as rs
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
import datetime
import inspect
import ctypes
import random
import ConfigGS
import traceback
import math
import queue
from struct import pack , unpack
from scipy.stats import norm
import numpy as np
import csv
import imutils
from imutils import perspective
from imutils import contours
from scipy.spatial import distance as dist

class VisConnect(threading.Thread):
    def __init__(self):
        threading.Thread.__init__(self, name="VisConnect")
        self.lock = threading.Lock()

        useBag = True#False True
        if useBag:
            bag_file = '/home/jyzn/Downloads/20240427_171207.bag'
            # 20240312_153227 20240312_153413
            ConfigGS = rs.ConfigGS()
            rs.ConfigGS.enable_device_from_file(ConfigGS, bag_file, repeat_playback=False)
            self.pipeline = rs.pipeline()
            profile = self.pipeline.start(ConfigGS)

            ConfigGS.enable_stream(rs.stream.depth, 1280, 720, rs.format.z16,1)
            ConfigGS.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8,1)
        else:
            self.pc = rs.pointcloud()
            self.points = rs.points()

            self.pipeline = rs.pipeline()
            config1 = rs.ConfigGS()
            config1.enable_stream(rs.stream.depth, 1280, 720, rs.format.z16, 6)
            config1.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 6)

            # Start streaming
            self.pipe_profile = self.pipeline.start(config1)
            
        self.align_to = rs.stream.color
        self.align = rs.align(self.align_to)        
        self.GetImgthread = threading.Thread(target=self.GetImg, name='GetImgthread', daemon=True)
        self.state = threading.Condition()
        self.sendPaused = True

    def run(self):
        self.depth_scale  = None
        self.GetImgthread.start()
        while True:
            try:
                self.frames = self.pipeline.wait_for_frames()
                self.aligned_frames = self.align.process(self.frames)
                self.depth_frame = self.aligned_frames.get_depth_frame()
                self.color_frame = self.aligned_frames.get_color_frame()
                if self.depth_scale is None:
                    self.depth_scale = self.depth_frame.get_units()
                    self.depth_intrin = self.depth_frame.profile.as_video_stream_profile().intrinsics
                    self.color_intrin = self.color_frame.profile.as_video_stream_profile().intrinsics
                    self.depth_to_color_extrin = self.depth_frame.profile.get_extrinsics_to(self.color_frame.profile)

                    self.intr_matrix = np.array([
                        [self.color_intrin.fx, 0, self.color_intrin.ppx], [0, self.color_intrin.fy, self.color_intrin.ppy], [0, 0, 1]
                    ])
                    # 相机畸变系数(intr.coeffs)
                    self.intr_coeffs = np.array(self.color_intrin.coeffs)

                self.img_color = np.asanyarray(self.color_frame.get_data())
                self.img_depth = np.asanyarray(self.depth_frame.get_data())

                cv2.imshow('self.img_color', self.img_color)
                time.sleep(0.01)
                key = cv2.waitKey(1)
                if key == 27:
                    cv2.destroyAllWindows()
                    break         
            except OSError:
                cv2.waitKey(0)
                cv2.destroyAllWindows()
                self.pipeline.stop()
            except Exception as e:
                cv2.waitKey(0)
                cv2.destroyAllWindows()
                self.pipeline.stop()

    def GetImg(self):
        time.sleep(0.5)
        viscount = 0
        while True:
            #try:
                time.sleep(0.1)
                
                ConfigGS.realsenseMode = 0x82
                ConfigGS.realsenseExecEnd =  False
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

                if ConfigGS.realsenseExecEnd ==  False:   
                    if ConfigGS.realsenseMode !=0:
                        Img_depth = deepcopy(self.img_depth)
                        Img_color = deepcopy(self.img_color)
                    if False:
                        #0x83 识别缝隙坐标
                        if ConfigGS.realsenseMode == 0x83:
                            try:
                                startTime = time.time()
                                ConfigGS.FailNum = 0
                                viscount+=1
                                count = 0
                                dates = []
                                poss = []
                                imgSave = deepcopy(self.img_color)
                                for i in range (0,5):
                                    Img_depth = deepcopy(self.img_depth)
                                    Img_color = deepcopy(self.img_color)
                                    ret,pos = self.get_spindle_pos_0x83(Img_color,Img_depth)
                                    key = cv2.waitKey(1)
                                    if ret:
                                        count = count+1
                                        poss.append(pos) 
                                if count <= 0:
                                    ConfigGS.FailNum = 1
                                    ConfigGS.VisResult = 1                                
                                else:                                
                                    pos = np.zeros(7,np.float64)
                                    for i in range (0,count):
                                        pos += np.array(poss[i])*(1/count)
                                    ConfigGS.lineBox = []
                                    PointTop = self.pixelToPoint( int(pos[2]), int(pos[3]), abs(int(pos[6])))
                                    PointBottom = self.pixelToPoint( int(pos[4]), int(pos[5]), abs(int(pos[6])))
                                    #Point = self.pixelToPoint( int(pos[i][0]), int(pos[i][1]), abs(int(posz)))
                                    posTopX = -PointTop[1]
                                    posTopY = -PointTop[0]
                                    posTopZ = -pos[6]
                                    posBottomX = -PointBottom[1]
                                    posBottomY = -PointBottom[0]
                                    posBottomZ = -pos[6]
                                    dates.append(np.array([posTopX,posTopY,posTopZ]))
                                    dates.append(np.array([posBottomX,posBottomY,posBottomZ]))

                                    ConfigGS.lineBox.append({'x': int(posTopX*10),'y':int(posTopY*10),'z':int(posTopZ*10),'angle':int(0*10)})    
                                    ConfigGS.lineBox.append({'x': int(posBottomX*10),'y':int(posBottomY*10),'z':int(posBottomZ*10),'angle':int(0*10)})
                                    cv2.circle(Img_color,(int(pos[0]),int(pos[1])),2,(255,0,0),1)
                                    cv2.line(Img_color, [int(pos[2]),int(pos[3])], [int(pos[4]),int(pos[5])], (255, 0, 255), 1)


                                    cv2.putText(Img_color,"x:"+str(round(int(posTopX*10)/100, 1)), (int(pos[2]),int(pos[3])+25), cv2.FONT_HERSHEY_SIMPLEX, 
                                        0.4,(255,0,0), 1, cv2.LINE_AA)
                                    cv2.putText(Img_color,"y:"+str(round(int(posTopY*10)/100, 1)), (int(pos[2]),int(pos[3])+50), cv2.FONT_HERSHEY_SIMPLEX, 
                                        0.4,(255,0,0), 1, cv2.LINE_AA)
                                    cv2.putText(Img_color,"z:"+str(round(int(posTopZ*10)/100, 1)), (int(pos[2]),int(pos[3])+75), cv2.FONT_HERSHEY_SIMPLEX, 
                                        0.4,(255,0,0), 1, cv2.LINE_AA)
                                    cv2.putText(Img_color,"x:"+str(round(int(posBottomX*10)/100, 1)), (int(pos[4]),int(pos[5])+25), cv2.FONT_HERSHEY_SIMPLEX, 
                                        0.4,(255,0,0), 1, cv2.LINE_AA)
                                    cv2.putText(Img_color,"y:"+str(round(int(posBottomY*10)/100, 1)), (int(pos[4]),int(pos[5])+50), cv2.FONT_HERSHEY_SIMPLEX, 
                                        0.4,(255,0,0), 1, cv2.LINE_AA)
                                    cv2.putText(Img_color,"z:"+str(round(int(posBottomZ*10)/100, 1)), (int(pos[4]),int(pos[5])+75), cv2.FONT_HERSHEY_SIMPLEX, 
                                        0.4,(255,0,0), 1, cv2.LINE_AA)
                                    ConfigGS.VisResult = 1
                                self.saveCsv(Img_color, ConfigGS.lineBox,"D435","0X83",1,viscount,startTime)
                                saveName = "0x83"
                                cv2.imwrite("./image_error/" + saveName + ".jpg", imgSave)
                            except Exception as e:
                                print("0x83Error:" + str(e.args))
                                print("识别纸箱中缝失败")
                        #0x84 识别缝隙偏移坐标
                        if ConfigGS.realsenseMode == 0x84:
                            try:
                                startTime = time.time()
                                ConfigGS.FailNum = 0
                                viscount+=1
                                count = 0
                                dates = []
                                poss = []
                                pN = 20
                            
                                for i in range (0,5):
                                    Img_depth = deepcopy(self.img_depth)
                                    Img_color = deepcopy(self.img_color)
                                    saveImage,pos = self.get_spindle_pos2(Img_color,Img_depth,posN = pN,boxLR = ConfigGS.boxLR)
                                    key = cv2.waitKey(1)
                                    if ConfigGS.VisResult == 1:
                                        count = count+1
                                        poss.append(pos) 

                                if count <= 0 and ConfigGS.boxLR <= 1:
                                    ConfigGS.boxLR += 2
                                    ConfigGS.FailNum = 1
                                    for i in range (0,3):
                                        Img_depth = deepcopy(self.img_depth)
                                        Img_color = deepcopy(self.img_color)
                                        saveImage,pos = self.get_spindle_pos2(Img_color,Img_depth,posN = pN,boxLR = (ConfigGS.boxLR))
                                        key = cv2.waitKey(1)
                                        if ConfigGS.VisResult == 1:
                                            count = count+1
                                            poss.append(pos)

                                # 获取当前时间
                                current_time = datetime.datetime.now()

                                # 将时间格式化为字符串
                                time_string = current_time.strftime("%Y%m%d-%H%M%S")
                                saveImgText = "0x84-"+ str(ConfigGS.boxLR) + time_string
                                cv2.imwrite("./image_0x84/" + saveImgText + ".jpg", saveImage)

                                if count <= 0:
                                    ConfigGS.FailNum = 1
                                    ConfigGS.VisResult = 1
                                else:
                                    imgSave = deepcopy(self.img_color)
                                    pos = np.zeros((pN,3),np.float64)
                                    for i in range (0,count):
                                        pos += np.array(poss[i])*(1/count)
                                    ConfigGS.lineBox = []
                            
                                    posz = (pos[8][2]+pos[9][2]+pos[10][2]+pos[11][2]+pos[12][2])/5

                                    for i in range(0,len(pos)):
                                        angle = math.atan2((pos[0][1]-pos[1][1]),(pos[1][0]-pos[0][0]))/math.pi*180
                                
                                        Point = self.pixelToPoint( int(pos[i][0]), int(pos[i][1]), abs(int(pos[i][2])))
                                        #Point = self.pixelToPoint( int(pos[i][0]), int(pos[i][1]), abs(int(posz)))
                                        pos_x = -Point[1]
                                        pos_y = -Point[0]
                                        pos_z = pos[i][2]
                                        dates.append(np.array([pos_x,pos_y,pos_z]))
                               
                                        ConfigGS.lineBox.append({'x': int(pos_x*10),'y':int(pos_y*10),'z':int(pos_z*10),'angle':int(angle*10)})           
                                        cv2.circle(Img_color,(int(pos[i][0]),int(pos[i][1])),2,(255,0,0),1)
                                        if ConfigGS.boxLR == 1:
                                            putTextX = pos[i][0] + 10
                                        else:
                                            putTextX = pos[i][0] - 10
                                        cv2.putText(Img_color,"x:"+str(round(int(pos_x*10)/100, 1)), (int(putTextX),int(pos[i][1])-75), cv2.FONT_HERSHEY_SIMPLEX, 
                                            0.4,(255,0,0), 1, cv2.LINE_AA)
                                        cv2.putText(Img_color,"y:"+str(round(int(pos_y*10)/100, 1)), (int(putTextX),int(pos[i][1])-50), cv2.FONT_HERSHEY_SIMPLEX, 
                                            0.4,(255,0,0), 1, cv2.LINE_AA)
                                        cv2.putText(Img_color,"z:"+str(round(int(pos_z*10)/100, 1)), (int(putTextX),int(pos[i][1])-25), cv2.FONT_HERSHEY_SIMPLEX, 
                                            0.4,(255,0,0), 1, cv2.LINE_AA)
                                        cv2.putText(Img_color,"LR=:"+str(ConfigGS.boxLR), (50,50), cv2.FONT_HERSHEY_SIMPLEX, 
                                            1,(0,255,0), 1, cv2.LINE_AA)
                                        #ConfigGS.boxLR
                                    cv2.line(Img_color, [int(pos[0][0]),int(pos[0][1])], [int(pos[pN-1][0]),int(pos[pN-1][1])], (255, 0, 255), 1)
                                    cv2.imshow('Img_color', Img_color)

                                self.saveCsv(Img_color,dates,"D435","0X84",ConfigGS.boxLR,viscount,startTime)

                                saveName = "0x84"+str(ConfigGS.boxLR)
                                cv2.imwrite("./image_error/" + saveName + ".jpg", imgSave)

                            except Exception as e:
                                print("0x84Error:" + str(e.args))
                                print("识别切缝失败")

                        #0x85 识别全局纱锭坐标
                        if ConfigGS.realsenseMode == 0x85:
                            startTime = time.time()
                            ConfigGS.FailNum = 0
                            viscount+=1
                            spindlZ = 860
                            #直径参数
                            #ConfigGS.diameter = 190
                            getSpindleN = 0
                            getSpindleT = 0
                            for i in range(0,6):
                                time.sleep(0.1)
                                Img_depth = deepcopy(self.img_depth)
                                Img_color = deepcopy(self.img_color)
                                ret,allSpindlePos = self.getAllSpindlePostion(Img_depth, Img_color, ConfigGS.diameter,spindlZ)
                                if ret:
                                    if getSpindleN == len(allSpindlePos):
                                        getSpindleT += 1
                                    else:
                                        getSpindleN = len(allSpindlePos)
                                        getSpindleT = 1
                                    if getSpindleT >= 3:
                                        break
                            imgSave = deepcopy(self.img_color)
                            if getSpindleT >= 3:
                                ConfigGS.circles = []
                                spindleCnt = 0
                                for (x,y,r) in allSpindlePos:
                                    spindleCnt += 1
                                    dP = rs.rs2_deproject_pixel_to_point(self.depth_intrin, [int(x),int(y)], spindlZ)
                                    spindlePosResult = {'x':-int(dP[1]),'y':-int(dP[0]),'z': -spindlZ}
                                    ConfigGS.circles.append(spindlePosResult)
                                    cv2.circle(Img_color,(int(x),int(y)),1,(255,0,0),1)
                                    cv2.putText(Img_color,"x:"+str(round(int(-int(dP[1])*10)/100, 1)), (int(x),int(y-75)), cv2.FONT_HERSHEY_SIMPLEX, 
                                        0.7,(255,0,0), 1, cv2.LINE_AA)
                                    cv2.putText(Img_color,"y:"+str(round(int(-int(dP[0])*10)/100, 1)), (int(x),int(y-50)), cv2.FONT_HERSHEY_SIMPLEX, 
                                        0.7,(255,0,0), 1, cv2.LINE_AA)
                                    cv2.putText(Img_color,"z:"+str(round(int(-spindlZ*10)/100, 1)), (int(x),int(y-25)), cv2.FONT_HERSHEY_SIMPLEX, 
                                        0.7,(255,0,0), 1, cv2.LINE_AA)

                                if spindleCnt < 12:
                                    spindlePosResult = {'x':0,'y':0,'z':0}
                                    for i in range(12 - spindleCnt):
                                        ConfigGS.circles.append(spindlePosResult)
                                ConfigGS.spindlesCnt = spindleCnt
                                ConfigGS.VisResult = 1
                                if spindleCnt != 6:
                                    cv2.waitKey(1)
                            else:
                                spindlePosResult = {'x':0,'y':0,'z':0,'w':0}
                                for i in range(12):
                                    ConfigGS.circles.append(spindlePosResult)
                                ConfigGS.VisResult = 0
                                ConfigGS.result = 0
                                ConfigGS.realsenseExecEnd = True

                            cv2.imshow("Circle Detection", Img_color)
                            cv2.waitKey(1)
                            self.saveCsv(Img_color, ConfigGS.circles,"D435","0X85",1,viscount,startTime)
                            saveName = "0x85"
                            cv2.imwrite("./image_error/" + saveName + ".jpg", imgSave)
                        #0x86 识别单个纱锭坐标
                        if ConfigGS.realsenseMode == 0x86:
                            viscount+=1
                            startTime = time.time()
                            ConfigGS.FailNum = 0
                            #直径参数
                            #ConfigGS.diameter = 190
                            ConfigGS.result = 0
                            cirs = []
                            minCirs = []
                            spindlZ = 430
                            for i in range (0,15):
                                time.sleep(0.08)
                                Img_depth = deepcopy(self.img_depth)
                                Img_color = deepcopy(self.img_color)
                                radius,res2,data,data2 = self.getSingleSpindlePostion(Img_depth ,Img_color,ConfigGS.diameter,deptH = spindlZ )#
                                if ConfigGS.VisResult== 1:
                                    cirs.append(data)
                                    minCirs.append(data2)
                                    if len(cirs) >= 8:
                                        break
                            cirs2 = []
                            imgSave = deepcopy(self.img_color)
                            if len(cirs)>6:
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
                                _,minCirX = findMostConcentratedValue(minCirsX)
                                _,minCirY = findMostConcentratedValue(minCirsY)
                                _,minCirR = findMostConcentratedValue(minCirsR)

                                mincir = [int(cirX),int(cirY),int(cirR)]
                                mincir2 = [int(minCirX),int(minCirY),int(minCirR)]
                                dP = rs.rs2_deproject_pixel_to_point(self.depth_intrin, [int(cirX),int(cirY)], spindlZ)
                                min_dP = rs.rs2_deproject_pixel_to_point(self.depth_intrin, [int(minCirX),int(minCirY)], spindlZ-30)
                                pos_z = -spindlZ
                                pos_x = -int(min_dP[1])
                                pos_y = -int(min_dP[0])

                                ConfigGS.circle={'x':pos_x,'y':pos_y,'z': pos_z}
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
                                cv2.putText(Img_color,"z1:"+str(round(int(spindlZ*10)/100, 1))+"z2:"+str(round(int((spindlZ - 30)*10)/100, 1)), (int(cirX),int(cirY-25)), cv2.FONT_HERSHEY_SIMPLEX, 
                                    0.7,(255,0,0), 1, cv2.LINE_AA)
                                cv2.imshow('0X86_Img_color', Img_color)
                                now = datetime.datetime.now()
                                ConfigGS.result = 1
                                dates = []
                                dates.append(np.array([pos_x,pos_y, pos_z]))
                                i = 0
                                self.saveCsv(Img_color,dates,"D435","0X86",ConfigGS.result,viscount,startTime)
                                saveName = "0x86"
                                cv2.imwrite("./image_error/" + saveName + ".jpg", imgSave)
                            else:
                                dates = []
                                #dates.append(np.array([pos_x,pos_y, pos_z]))
                                i = 0
                                self.saveCsv(Img_color,dates,"D435","0X86",ConfigGS.result,viscount,startTime)
                                ConfigGS.result = 0    

                        if ConfigGS.realsenseMode == 0x87:
                            ConfigGS.realsenseExecEnd = True
                        if ConfigGS.realsenseMode == 0x88:
                            ConfigGS.realsenseExecEnd = True
                    
                        #0x89 识别托盘坐标
                        if ConfigGS.realsenseMode == 0x89:
                            ConfigGS.FailNum = 0
                            viscount+=1
                            startTime = time.time()
                            ConfigGS.result = 0
                            palletPos = []
                            for i in range (0,6):
                                time.sleep(0.13)
                                Img_depth = deepcopy(self.img_depth)
                                Img_color = deepcopy(self.img_color)
                                ret,pallet_pos = self.get_pallet_pos(Img_depth,Img_color)
                                if ret:
                                    palletPos.append(pallet_pos)
                            imgSave = deepcopy(self.img_color)
                            if len(palletPos)>4:
                                print(palletPos)
                                allPosX = [row[0] for row in palletPos]
                                allPosY = [row[1] for row in palletPos]
                                allPosW = [row[2] for row in palletPos]
                                _,posX = findMostConcentratedValue(allPosX)
                                _,posY = findMostConcentratedValue(allPosY)
                                _,posW = findMostConcentratedValue(allPosW)
                                ConfigGS.VisResult = 1

                                pos_z = -1600
                                mid_depth_point = rs.rs2_deproject_pixel_to_point(self.depth_intrin, [int(posX),int(posY)], 1600)
                                palletPosResult = {'x':int(mid_depth_point[0])*10,'y':int(mid_depth_point[1])*10,'z': 16000,'w':int(posW)}
                                ConfigGS.circles.append(palletPosResult)
                                ConfigGS.result = 0                            
                                cv2.putText(self.img_color, "x = {:.1f}cm".format(int(mid_depth_point[0])/10),
                                        (int(posX + 10), int(posY + 30)), cv2.FONT_HERSHEY_SIMPLEX,
                                        0.65, (255, 255, 0), 2)
                                cv2.putText(self.img_color, "y = {:.1f}cm".format(int(mid_depth_point[1])/10),
                                        (int(posX + 10), int(posY + 50)), cv2.FONT_HERSHEY_SIMPLEX,
                                        0.65, (255, 255, 0), 2)
                                cv2.putText(self.img_color, "z = {:.1f}cm".format(160),
                                        (int(posX + 10), int(posY + 70)), cv2.FONT_HERSHEY_SIMPLEX,
                                        0.65, (255, 255, 0), 2)
                                cv2.putText(self.img_color, "w = {:.1f}'".format(posW/10),
                                        (int(posX + 10), int(posY + 90)), cv2.FONT_HERSHEY_SIMPLEX,
                                        0.65, (255, 255, 0), 2)
                                cv2.circle(self.img_color, (640,360), 2, (255, 0, 0), 2)  # 画圆心
                                cv2.circle(self.img_color, (int(posX),int(posY)), 2, (125, 0, 0), 2)  # 画圆心
                                cv2.imshow("0x89", self.img_color)
                                cv2.waitKey(1)
                            else:
                                palletPosResult = {'x':0,'y':0,'z':0,'w':0}
                                ConfigGS.circles.append(palletPosResult)
                                i = 0
                                ConfigGS.VisResult = 0
                                ConfigGS.result = 0
                                ConfigGS.realsenseExecEnd = True
                            self.saveCsv(self.img_color, ConfigGS.circles,"D435","0X89",1,viscount,startTime)
                            saveName = "0x89"
                            cv2.imwrite("./image_error/" + saveName + ".jpg", imgSave)
                        if ConfigGS.realsenseMode == 0x8A:
                            ConfigGS.FailNum = 0
                            startTime = time.time()
                            self.putVis(self.img_depth ,self.img_color)
                            imgSave = deepcopy(self.img_color)
                            self.saveCsv(self.img_color, ConfigGS.hight,"D435","0X8A",1,viscount,startTime)
                            saveName = "0x8A"
                            cv2.imwrite("./image_error/" + saveName + ".jpg", imgSave)
                        #0x8B 识别托盘空满位置
                        if ConfigGS.realsenseMode == 0x8B:
                            ConfigGS.FailNum = 0
                            startTime = time.time()
                            imgSave = deepcopy(self.img_color)
                            self.get_placement_pos(Img_depth,Img_color,ConfigGS.diameter)
                            self.saveCsv(self.img_color, ConfigGS.circles,"D435","0X8B",1,viscount,startTime)
                            ConfigGS.realsenseExecEnd = True
                            saveName = "0x8B"
                            cv2.imwrite("./image_error/" + saveName + ".jpg", imgSave)
                            time.sleep(1)


                    #0x8E 识别二维码
                    if ConfigGS.realsenseMode == 0x82:
                        ConfigGS.FailNum = 0
                        try:
                            startTime = time.time()
                            viscount+=1
                            count = 0
                            poss = []
                            
                            ConfigGS.arucoLength = 40
                            ConfigGS.arucoID = [1,35]
                            aruco_id_len = len(ConfigGS.arucoID)
                            for i in range (0,5):
                                Img_depth = deepcopy(self.img_depth)
                                Img_color = deepcopy(self.img_color)
                                pos = self.get_aurco_pos(Img_color,Img_depth,self.intr_matrix,self.intr_coeffs,arucoLength = 0.001 * ConfigGS.arucoLength,arucoID = ConfigGS.arucoID)#,121])
                                if pos is None:
                                    continue
                                key = cv2.waitKey(1)
                                if ConfigGS.VisResult == 1:
                                    count = count+1
                                    poss.append(pos)
                            imgSave = deepcopy(self.img_color)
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
                                    ConfigGS.circles.append({'x': int(pos_x*10),'y':int(pos_y*10),'z':int(pos_z*10),'w':0}) 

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
                                    d = 113
                                    D = A + d * (AB / np.linalg.norm(AB))
                                    yAdd = -42
                                    zAdd = 45
                                    E = D+(32 + yAdd) * yVector + (-45 + zAdd) * zVector
                                    pt = rs.rs2_project_point_to_pixel(self.depth_intrin,[E[0],E[1],E[2]])
                                    cv2.circle(Img_color,(int(pt[0]),int(pt[1])),2,(0,255,255),1)

                                    hooksPts = []
                                    hooksPts.append(D + (32  + yAdd) * yVector + (-45  + zAdd) * zVector)
                                    hooksPts.append(D + (0   + yAdd) * yVector + (-45  + zAdd) * zVector)
                                    hooksPts.append(D + (0   + yAdd) * yVector + (0    + zAdd) * zVector)
                                    hooksPts.append(D + (150 + yAdd) * yVector + (-10  + zAdd) * zVector)
                                    hooksPts.append(D + (290 + yAdd) * yVector + (-90  + zAdd) * zVector)
                                    hooksPts.append(D + (195 + yAdd) * yVector + (-255 + zAdd) * zVector)
                                    num = 0
                                    pt_5 = None
                                    for hooksPt in hooksPts:
                                        num +=1
                                        pt = rs.rs2_project_point_to_pixel(self.depth_intrin,[hooksPt[0],hooksPt[1],hooksPt[2]])
                                        if np.isnan(pt[0]):
                                            continue
                                        if num == 5:
                                            pt_5 = int(pt[0]),int(pt[1])
                                        if num == 6:
                                            pt_6 = int(pt[0]),int(pt[1])
                                            if pt_5 is not None:
                                                cv2.line(Img_color,pt_5,pt_6, (0, 255, 255), 2)
                                        cv2.circle(Img_color,(int(pt[0]),int(pt[1])),1,(0,0,255),1)
                                        cv2.putText(Img_color,str(num), (int(pt[0]),int(pt[1])-10), cv2.FONT_HERSHEY_SIMPLEX, 
                                            0.7,(0,0,255), 1, cv2.LINE_AA)
                                        cv2.putText(Img_color,"x:"+str(round(int(hooksPt[0]*10)/100, 1)), (int(pt[0]),int(pt[1])-75), cv2.FONT_HERSHEY_SIMPLEX, 
                                            0.4,(0,255,0), 1, cv2.LINE_AA)
                                        cv2.putText(Img_color,"y:"+str(round(int(hooksPt[1]*10)/100, 1)), (int(pt[0]),int(pt[1])-50), cv2.FONT_HERSHEY_SIMPLEX, 
                                            0.4,(0,255,0), 1, cv2.LINE_AA)
                                        cv2.putText(Img_color,"z:"+str(round(int(hooksPt[2]*10)/100, 1)), (int(pt[0]),int(pt[1])-25), cv2.FONT_HERSHEY_SIMPLEX, 
                                            0.4,(0,255,0), 1, cv2.LINE_AA)
                                print(dLR)
                                cv2.imshow('Img_color', Img_color)
                                cv2.waitKey(1)
                                ConfigGS.VisResult = 1
                                #self.saveCsv(Img_color,dates,"D435","0X8E",1,viscount,startTime)
                                #saveName = "0x8E"
                                #cv2.imwrite("./image_error/" + saveName + ".jpg", imgSave)
                        except Exception as e:
                            print("0x8E Error:" + str(e.args))
                            print("识别二维码失败")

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
                            cv2.imshow('Img_color', Img_color)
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
                            cv2.imshow('Img_color', Img_color)
                            cv2.waitKey(1)
                            ConfigGS.VisResult = 1
                            print("识别成功")
                        else:
                            ConfigGS.VisResult = 1
                            #self.saveCsv(Img_color_bak,dates,"D435","0X97",1,viscount,startTime)
                            print("识别失败")


                    if ConfigGS.realsenseMode !=0 and  ConfigGS.VisResult == 1:

                        ConfigGS.realsenseExecEnd = True

                    key = cv2.waitKey(1)
                    if key == 27:
                        cv2.destroyAllWindows()
                        break               
            #except OSError:
            #    traceback.print_exc()
            #    self.threadPause()
            #except Exception as e:
            #    print('other error occur:{}'.format(str(e)))
            #    traceback.print_exc()
            #    self.threadPause()

    def pixelToPoint(self, x, y, z):
        if z > 0 and self.depth_intrin is not None:
            return rs.rs2_deproject_pixel_to_point(self.depth_intrin, [x, y], z)
        else:
            return None

    def cardBoardCheck(self,lPt,rPt,img,h = 100):
        t0 = time.time()


    def getHooks(self,depthColor,imgColor,Showimages = True):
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

            se = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 15))
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, se)

            if Showimages:
                cv2.imshow("mask", mask)
                cv2.imshow("imgColor", imgColor)
                cv2.waitKey(1)
            
            maskImgColor = cv2.bitwise_and(imgColor,imgColor,mask = mask)

            hsv = cv2.cvtColor(maskImgColor,cv2.COLOR_BGR2HSV)
            #lower_hsv = np.array([15, 100, 160])#色彩范围h s v三变量的最小取值
            #upper_hsv = np.array([50, 200, 230])#色彩范围h s v三变量的最小取值
            lower_hsv = np.array([0, 0, 30])#色彩范围h s v三变量的最小取值
            upper_hsv = np.array([130, 150, 255])#色彩范围h s v三变量的最小取值
            imgHsvMask = cv2.inRange(hsv,lowerb=lower_hsv,upperb=upper_hsv)#进行色值去范围，取出对应的色彩范围进行过滤
            se = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 15))
            imgHsvMask = cv2.morphologyEx(imgHsvMask, cv2.MORPH_CLOSE, se)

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
            bottomX = int(tltrX + (blbrX - tltrX) * 0.7)
            bottomY = int(tltrY + (blbrY - tltrY) * 0.7)

            t1 = time.time()
            print(f'T1 Done. ({t1 - t0:.3f}s)')
            ValX = calDist((tlblX, tlblY), (trbrX, trbrY))
            topZ = searchHookDepth(depthColor,int(tltrX), int(tltrY),TB = 1,minValX = ValX,minValY = 15,randnum = 200,maxD = 500,minD = 200 ,img = imgColor)
            bottomZ = searchHookDepth(depthColor,int(bottomX), int(bottomY),TB = -1,minValX = ValX,minValY = 15,randnum = 200,maxD = 500,minD = 200 ,img = imgColor)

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


            maskMaxX = 1279 if midx + 300 > imgW else midx + 300
            maskMinX = 0 if midx - 300 < 0 else midx - 300

            mask[0:imgH,maskMaxX:imgW]=0
            mask[0:imgH,0:maskMinX]=0
            if Showimages:
                cv2.imshow("mask_d", mask)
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
            
            t3 = time.time()
            print(f'T3 Done. ({t3 - t2:.3f}s)')
            se2 = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, se2)#MORPH_OPEN MORPH_CLOSE
            if Showimages:
                cv2.imshow("mask_result", mask)
            edge = cv2.Canny(mask, 60, 80)
            imgBlur = cv2.GaussianBlur(edge, (3, 3), 1)
            imgCanny = cv2.Canny(imgBlur, 20, 80)
            if Showimages:
                cv2.imshow("mask_imgCanny", imgCanny)
            contours,hierarchy = cv2.findContours(imgCanny,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE) 
            largestContour = max(contours, key=cv2.contourArea)
            area = cv2.contourArea(largestContour)
            if area <= 400:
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
            if abs(L - 190)<= 5:
                return True,Dpt,Ept
            return False,None,None
        except Exception as e:
            
            print("0x97 Error:" + str(e.args))
            print("识别挂钩")
            return False,None,None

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

    def getSingleSpindlePostion(self,img_depth ,img_color,diameter,deptH = 430 ,midD = 65):
        i = []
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
        
        for times in range(0,1):                    
            radius = int(dToPix * 0.85)
            if radius >= 360:
                radius = 360
            roi = img_color[360-radius:360+radius, 640-radius:640+radius]
            roih = roi.shape[0]
            roiw = roi.shape[1]
            #cv2.imshow('roi', roi)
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
            #midCir = cv2.HoughCircles(dst, cv2.HOUGH_GRADIENT, 1, 600, param1=60, param2=20, minRadius=int(midRPix*0.85),maxRadius=int(midRPix*1.15))
            #circles = cv2.HoughCircles(gray, cv2.HOUGH_GRADIENT, 1, 150, param1=60, param2=20, minRadius=(rPix - 10),maxRadius=(rPix + 10))
            circles1 = cv2.HoughCircles(v, cv2.HOUGH_GRADIENT, 1, midRPix, param1=60, param2=20, minRadius=(rPix - 10),maxRadius=(rPix + 15))
            #circles1 = cv2.HoughCircles( Blur,cv2.HOUGH_GRADIENT,1,600,param1 = 60,param2 = 20,minRadius = 80,maxRadius = 110)
            #circles1 = cv2.HoughCircles( gray,cv2.HOUGH_GRADIENT,1,600,param1 = 60,param2 = 20,minRadius = 100,maxRadius =120)
            if circles1 is not None:
                circles = circles1[0,:,:]
                circles = np.uint16(np.around(circles))
                for i in circles[:]: 
                    if abs(i[0]- roiw/2) <= (roiw/3) and abs(i[1]- roih/2) <= (roih/3):
                        midAdd = int(midRPix * 0.8)
                        roiMid = v[i[1] - midRPix - midAdd:i[1] + midRPix + midAdd,i[0]- midRPix - midAdd:i[0] + midRPix + midAdd]
                        edges = cv2.Canny(roiMid, 10,100)
                        cv2.imshow('edgesMid', edges)
                        
                        cv2.imshow('roi', roiMid)
                        cv2.waitKey(1)
                        #px = 640 - radius + (i[0] - midRPix - midAdd + j[0])
                        #py = 360 - radius + (i[1] - midRPix - midAdd + j[1])
                        px = 640 - radius + i[0]
                        py = 360 - radius + i[1]
                        pr = i[2]
                        pos = [px,py,pr]
                        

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
                                ConfigGS.VisResult = 1   
                                cv2.imshow('roi', roiMid)
                                cv2.waitKey(1)
                                px = 640 - radius + (i[0] - midRPix - midAdd + j[0])
                                py = 360 - radius + (i[1] - midRPix - midAdd + j[1])
                                #px = 640 - radius + i[0]
                                #py = 360 - radius + i[1]
                                pr = j[2]
                                pos2 = [px,py,pr]
                                return radius,res,pos,pos2
        return radius,res,0,0


    #0x85 识别全局纱锭坐标
    def getAllSpindlePostion(self,img_depth ,img_color ,diameter,spindlZ):
        ConfigGS.VisResult = 0
        count = 0
        minX,maxX,minY,maxY = 200,1050,80,680
            
        img = img_color
        hsv = cv2.cvtColor(img,cv2.COLOR_BGR2HSV)
        h, s, v = cv2.split(hsv)

        img = cv2.GaussianBlur(img, (5, 5), 0)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        clahe3 = cv2.createCLAHE(clipLimit=4.0, tileGridSize=(5,5))
        contrast3 = clahe3.apply(gray)        
        cv2.imshow('contrast3',contrast3)
        edges = cv2.Canny(contrast3, 10,100)
        #gray = cv2.cvtColor(res,cv2.COLOR_BGR2GRAY)
        cv2.imshow('gray', gray)
        dst = cv2.equalizeHist(gray)
        #cv2.imshow('dst', dst)
        Blur = cv2.GaussianBlur(dst, (9, 9), 0)   
        cv2.imshow('Blur', Blur)
        #edges = cv2.Canny(Blur, 10,100)
        #minX,maxX,minY,maxY
        edges = areaToRect(edges,minX,minY,maxX,maxY)
        cv2.imshow('edges', edges)
        minR = int(diameter / 2 - 15)
        maxR = int(diameter / 2 + 15)

        pxTL = [-int(diameter/2),-int(diameter/2)]
        pxBR = [int(diameter/2),int(diameter/2)]
        ptTL = rs.rs2_project_point_to_pixel(self.depth_intrin,[pxTL[0],pxTL[1],spindlZ])
        ptBR = rs.rs2_project_point_to_pixel(self.depth_intrin,[pxBR[0],pxBR[1],spindlZ])
        dToPix = int(abs(ptTL[0] - ptBR[0]))
        rPix = int(dToPix / 2)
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
                i+=1
                cir = [x,y,r]
                result_circles.append(cir)
                cv2.putText(img, str(i),(int(x), int(y)), cv2.FONT_HERSHEY_SIMPLEX,
                                        0.65, (255, 255, 0), 2)
                cv2.circle(img, (x, y), r, (0, 255, 0), 4)
                cv2.circle(img, (x, y), 3, (0, 0, 255), -1)
            cv2.circle(img, (1000, 629), 3, (0, 0, 255), -1)
            cv2.circle(img, (253, 146), 3, (0, 0, 255), -1)
            #if x > 1000 or x < 253 or y > 629 or y < 146:

            cv2.rectangle(img,(minX,minY),(maxX,maxY),(255,255,0),5)
            cv2.imshow("Circle Detection2", img)
            cv2.waitKey(1)
            ConfigGS.VisResult = 1
            return True,result_circles
        else:
            return False,None

    #0x8B 识别托盘空满位置
    def get_placement_pos(self,depth_color,img_color,d,w = 1330, h = 870):
        ConfigGS.spindlesCnt = 0

        ConfigGS.circles = []
        ConfigGS.circles.append({'x':0,'y':0,'z': 0})
        ConfigGS.circles.append({'x':0,'y':0,'z': 0})
        ConfigGS.circles.append({'x':0,'y':0,'z': 0})
        ConfigGS.circles.append({'x':0,'y':0,'z': 0})
        ConfigGS.circles.append({'x':0,'y':0,'z': 0})
        ConfigGS.circles.append({'x':0,'y':0,'z': 0})

        ConfigGS.VisResult = 0
        d += 50
        wCnt = w // d
        hCnt = h // d
        startPointMm = [-int(d * wCnt / 2 + (d / 2)),-int(d * hCnt / 2 + (d / 2))]
        startPonitPix = rs.rs2_project_point_to_pixel(self.depth_intrin,[startPointMm[0],startPointMm[1],1350])

        pxTL = [-int(d * wCnt / 2 ),-int(d * hCnt / 2 )]
        pxBR = [int(d * wCnt / 2 ),int(d * hCnt / 2 )]
        ptTL = rs.rs2_project_point_to_pixel(self.depth_intrin,[pxTL[0],pxTL[1],1350])
        ptBR = rs.rs2_project_point_to_pixel(self.depth_intrin,[pxBR[0],pxBR[1],1350])
        dToPix = int(abs(ptTL[0] - ptBR[0]) / wCnt)

        cv2.rectangle(img_color, (int(ptTL[0]),int(ptTL[1])), (int(ptBR[0]),int(ptBR[1])), (0, 255, 0), 2)
        
        imgh = depth_color.shape[0]
        imgw = depth_color.shape[1]
        self.imgMask = np.zeros((imgh,imgw),np.uint8)
        self.imgMask = np.where((1100 < depth_color) & (1380 > depth_color) ,125 ,self.imgMask)
        ret, binary = cv2.threshold(self.imgMask, 25, 255, cv2.THRESH_BINARY)
        cv2.imshow("self.binary0",binary)
        se1 = cv2.getStructuringElement(cv2.MORPH_RECT, (10, 10))
        #se = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (30, 10), (-1, -1))
        se = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (10, 10), (-1, -1))
        se2 = cv2.getStructuringElement(cv2.MORPH_RECT, (2, 1))        
        binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, se)
        cv2.imshow("self.binary1",binary)
        binary = cv2.morphologyEx(binary, cv2.MORPH_OPEN, se1)
        cv2.imshow("self.binary2",binary)
        cv2.waitKey(1)

        for i in range(0,hCnt):
            for j in range(0,wCnt):
                if ConfigGS.spindlesCnt >= 6 :
                    ConfigGS.VisResult = 1
                    cv2.imshow("img_color",img_color)
                    cv2.waitKey(1)
                    return
                rectangleStartX = int(ptTL[0]) + j * dToPix
                rectangleStartY = int(ptTL[1]) + i * dToPix
                if np.any(binary[rectangleStartY:rectangleStartY + dToPix, rectangleStartX:rectangleStartX + dToPix] == 255):
                    cv2.rectangle(img_color,(rectangleStartX, rectangleStartY), 
                              (rectangleStartX + dToPix ,rectangleStartY + dToPix), (0, 0, 255), 2)
                else:                    
                    ConfigGS.circles[ConfigGS.spindlesCnt]['x'] = startPointMm[0] + j * d
                    ConfigGS.circles[ConfigGS.spindlesCnt]['y'] = startPointMm[1] + i * d
                    ConfigGS.circles[ConfigGS.spindlesCnt]['z'] = 1350
                    ConfigGS.spindlesCnt += 1
                    
                    cv2.rectangle(img_color,(rectangleStartX, rectangleStartY), 
                              (rectangleStartX + dToPix ,rectangleStartY + dToPix), (255, 0, 0), 2)
        ConfigGS.VisResult = 1
        cv2.imshow("img_color",img_color)
        cv2.waitKey(1)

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
    def get_aurco_pos(self,img,depth,intr_matrix,intr_coeffs,arucoLength = 0.045,arucoID = []):
        ConfigGS.VisResult = 0
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        aruco_dict = aruco.Dictionary_get(cv2.aruco.DICT_APRILTAG_36h11)
        parameters = aruco.DetectorParameters_create()
        arucoPos = []
        for i in arucoID:
            arucoPos.append([0,0,0,0,i])
        font = cv2.FONT_HERSHEY_SIMPLEX
        corners, ids, rejected_img_points = aruco.detectMarkers(gray, aruco_dict, parameters=parameters)#,cameraMatrix=intr_matrix, distCoeff=intr_coeffs)

        if np.all(ids != None):
            ids = ids.flatten()
            rvec, tvec, markerPoints = aruco.estimatePoseSingleMarkers(corners, arucoLength, intr_matrix, intr_coeffs)
            #for i in range(0, ids.size):
            #    # draw axis for the aruco markers
            #    cv2.drawFrameAxes(img, intr_matrix, intr_coeffs, rvec[i], tvec[i], 0.1)
            aruco.drawDetectedMarkers(img, corners)
            for (markerCorner, markerID) in zip(corners, ids):
                if markerID in  arucoID:
                    id_index = arucoID.index(markerID)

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
                    cZ = depth[cY,cX]
                    randnum = 50
                    min_val = int(np.sqrt((topRight[0] - bottomLeft[0])**2 + (topRight[1] - bottomLeft[1])**2) / 3)

                    distance_list = []
                    mid_pos = [cX, cY] #确定索引深度的中心像素位置左上角和右下角相加在/2
                    cv2.circle(img,mid_pos, 2, (255, 0, 0), 2)
                    getDistTime = time.time()
                    while len(distance_list) <= 1:
                        for i in range(randnum):
                            biasX = random.randint(-min_val, min_val)
                            biasY = random.randint(-min_val, min_val)
                            dist = depth[int(mid_pos[1] + biasY), int(mid_pos[0] + biasX)]
                            if (cZ + 200) > dist > (cZ - 200) :
                                distance_list.append(dist)
                        if abs(getDistTime - time.time()) > 1:
                            return None
                    mean_d = np.mean(distance_list)
                    distance_list = np.array(distance_list)
                    distance_list = np.sort(distance_list)[randnum//2-randnum//4:randnum//2+randnum//4] #冒泡排序+中值滤波
                    if math.isnan(np.mean(distance_list)):
                        cZ = int(mean_d)
                    else:
                        cZ = int(np.mean(distance_list))
                    if 250 < cZ < 2500:
                        arucoPos[id_index] = [cX,cY,cZ,1,markerID]
                        #pos = [cX,cY,cZ]
            total = 0
            for sublist in arucoPos:               
                total += sublist[3]
            if total!= 0 and total == len(arucoID):
                ConfigGS.VisResult = 1
                return arucoPos
        return None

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

    def saveCsv(self,img,dates,mode,com,result,imageId,startTime):
        saveData = list()
        #识别开始时间
        #识别计数
        #imageId = 1
        #识别结束时间
        endTime = time.time()
        #识别使用时间
        useTime = endTime - startTime
        #文件名
        saveTime = time.strftime('_%Y_%m_%d_%H_%M_%S')
        saveName = str(imageId) + saveTime
        #存储计数和日期
        saveData.append(imageId)
        saveData.append(saveTime)
        #存储数据
        saveData.append(mode)
        saveData.append(com)
        saveData.append(result)
        saveData.append(useTime)
        try:
            if type(dates) == int:
                saveData.append(dates)
            else:
                for date in dates:
                    if type(date) == dict:
                        for key,value in date.items():
                            saveData.append(value)
                    else:
                        for i in date:
                            saveData.append(i)
        #存储识别使用时间        
        #保存图片 
            cv2.imwrite("./image/" + saveName + ".jpg", img)
            WriteDataFile = 'Data.csv'
            with open(WriteDataFile, "a+", newline='') as f:
                # with open(birth_weight_file, "w") as f:
                writer = csv.writer(f)
                writer.writerow(saveData)
                f.close()
        except Exception as e:
            print("An error occurred: {}".format(e))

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


