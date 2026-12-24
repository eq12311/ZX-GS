#!/usr/bin/env python3
# coding:utf-8
import onnxruntime
import numpy as np
import random
import cv2
import time
import os
import math


class YOLOv8_Onnx:
    def __init__(self, conf_thres=0.4, iou_thres=0.4):
        self.conf_threshold = conf_thres
        self.iou_threshold = iou_thres
        path = '/home/jyagv/jyagv_params/amr_visual/best.onnx'#'./best.onnx' bestdb
        # Initialize model
        self.initialize_model(path)
        self.colors = []
        self.labels = ["tube"]
        self.mode = "all"
        # 生成缺陷种类数量的随机颜色值
        for _ in range(len(self.labels)):
            self.color = (random.randint(0, 255), random.randint(0, 255), random.randint(0, 255))
            self.colors.append(self.color)

    def initialize_model(self, path):
        self.session = onnxruntime.InferenceSession(path)

    def __call__(self, image,mode):
        self.h,self.w = image.shape[:2]
        img = image.copy()
        self.mode = mode
        return self.detect_objects(img)
        
    def detect_objects(self, image):
        try:
            # 图像预处理
            input_tensor = self.prepare_input(image)
            # 模型推理
            output = self.process_output(input_tensor)
            # 筛选推理结果缺陷位置和缺陷置信系数、缺陷类型、缺陷置信系数一一对应
            select, typ, thresh = self.select(output)
            if len(select) <= 0 or len(typ) <= 0 or len(thresh) <= 0:
                return image,None
            # 缺陷位置还原
            result1 = self.back(select, typ, thresh)
            # 去除重叠缺陷
            result2 = self.nms_box(result1)
            #去除异常方框
            result3 = self.del_box(result2)
            # 绘制缺陷方框
            #self.draw_bbox(image, result3)
            return image,result3
        except Exception as e:
            print('detect_objects error:{}'.format(str(e)))
            return image,None

    def prepare_input(self, image):
        h, w = image.shape[:2]
        image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        # 尺寸变换
        if h > w:
            img = cv2.resize(image, (int(w / h * 640) , 640))
        else:
            img = cv2.resize(image, (640 , int(h / w * 640)))

        # 创建单色背景图像
        background = np.zeros((640, 640, 3), np.uint8)
        background[:] = (255, 0, 0)  
        # 将图像居中放置
        x_offset = (640 - img.shape[1]) // 2
        y_offset = (640 - img.shape[0]) // 2
        background[y_offset:y_offset+img.shape[0], x_offset:x_offset+img.shape[1]] = img
        # 将像素值转换为浮点数，并将其归一化到0~1之间
        img = background.astype(np.float32) / 255.0   

        # 将图像从HWC格式转换为CHW格式
        img = np.transpose(img, (2, 0, 1))

        # 将图像从CHW格式转换为NCHW格式，批次大小为1
        img = np.expand_dims(img, axis=0)
        return img

    def process_output(self, image):        
        # onnx测试
        inputs = {self.session.get_inputs()[0].name: image}
        logits = self.session.run(None, inputs)[0]
        # 将输出转换为二维数组
        # 将(1, 5, 8400)的形状转换为(5, 8400)的形状
        output = logits.reshape((5, -1))
        # 将二维数组转置为(8400, 5)的形状
        output = output.transpose((1, 0))
        return output

    def select(self,num):        
        # 缺陷位置和缺陷置信系数
        selected = np.zeros((0, 5))
        # 缺陷置信系数
        Thresh = np.zeros((0, 1))
        # 缺陷类型
        typ = np.zeros((0, 1), dtype=int)
        # 根据第4列进行降序排序的索引
        sorted_indices = np.argsort(num[:, 4])[::-1]

        # 使用索引对原数组进行重新排序
        num = num[sorted_indices]

        i = 0
        # 循环遍历每一行,筛选大于阈值的缺陷
        for n in range(num.shape[0]):
            # 如果第4~8列中有大于阈值的元素
            if np.any(num[n, 4:] >= self.conf_threshold):
                # 将这一行添加到selected数组中
                selected = np.vstack((selected, num[n]))

                # 如果第4列大于阈值
                if selected[i, 4] == max(selected[i, 4:]):
                    # 将type数组第i个元素赋值为缺陷类型0
                    typ = np.vstack((typ, 0))
                    # 将Thresh数组第i个元素赋值为缺陷类型0的阈值
                    Thresh = np.vstack((Thresh, selected[i, 4]))
                i = i + 1
            else:
                break
        typ = typ.flatten()
        Thresh = Thresh.flatten()
        return selected , typ , Thresh

    def back(self,select, typ, thresh):
        h = self.h
        w = self.w
        # 获取selected数组的第0、1、2和3列，分别对应缺陷中心x，y坐标，宽度，高度
        x_center = select[:, 0]
        y_center = select[:, 1]
        width = select[:, 2]
        height = select[:, 3]

        # 计算左上角坐标
        x_min = x_center - width / 2
        y_min = y_center - height / 2

        # 创建bbox数组，将左上角坐标和宽度、高度存储进去
        bbox = np.zeros((select.shape[0], 6))
        bbox[:, 0] = x_min
        bbox[:, 1] = y_min
        bbox[:, 2] = width
        bbox[:, 3] = height
        # 将type数组和Thresh数组分别添加到bbox数组的第4列和第5列
        bbox[:, 4] = typ
        bbox[:, 5] = thresh
        # 图像比例恢复
        if h > w:
            bbox[:, :4] *= (h/640)
            bbox[:, 0] -= (h/2-w/2)
        else:
            bbox[:, :4] *= (w/640)
            bbox[:, 1] -= (w/2-h/2)
        
        # 将二维数组转换为二维列表
        my_list = [list(row) for row in bbox]
        # 将 0~4 列转换为 int 型，5 列转换为 float 型
        for i in range(len(my_list)):
            for j in range(len(my_list[i])):
                if j < 5:
                    my_list[i][j] = int(my_list[i][j])
                else:
                    my_list[i][j] = float(my_list[i][j])        
        return my_list

    def nms_box(self,bbox):
        threshold = self.iou_threshold
        i = 0
        bbox = sorted(bbox, key=lambda x: x[0])
        while i < (len(bbox) - 1):
            if bbox[i][4] == bbox[i + 1][4]:
                j = i + 1
                while j < (len(bbox)):
                    x1 = max(bbox[i][0], bbox[j][0])
                    y1 = max(bbox[i][1], bbox[j][1])
                    x2 = min(bbox[i][0] + bbox[i][2], bbox[j][0] + bbox[j][2])
                    y2 = min(bbox[i][1] + bbox[i][3], bbox[j][1] + bbox[j][3])
                    if x1 > x2 and y1 > y2:
                        j = j + 1
                        continue

                    intersection = (x2 - x1) * (y2 - y1)
                    area1 = bbox[i][2] * bbox[i][3]
                    area2 = bbox[j][2] * bbox[j][3]
                    nms = 1 - intersection / (area1 + area2 - intersection)

                    if nms > threshold or nms < 0:
                        j = j + 1
                    elif nms < threshold and bbox[i][5] >= bbox[j][5]:
                        del bbox[j]
                    elif nms < threshold and bbox[i][5] < bbox[j][5]:
                        bbox[i] = bbox[j]
                        del bbox[j]
                if j >= (len(bbox)):
                    i = i + 1
            else:
                i = i + 1
        return bbox
    
    def del_box(self, bbox_list):
        boxs = []
        for bbox in bbox_list:
            # 获取方框的左上角坐标和宽度、高度
            x, y, w, h = bbox[:4]
            p = min(w,h)/max(w,h)
            if p > 0.85:
                boxs.append(bbox)
        if self.mode == "mid":
            midPt = (int(self.w/2),int(self.h/2))
            midBox = []
            minD = self.w
            for bbox in boxs:
                x, y, w, h = bbox[:4]
                boxMidPt = (int(x+w/2),int(y+h/2))
                d = self.calDistance(midPt[0],midPt[1],boxMidPt[0],boxMidPt[1])
                if d < minD:
                    minD = d
                    midBox = bbox
            return midBox
        else:
            return boxs

    def draw_bbox(self,img, bbox_list):
        # 循环遍历 bbox 列表中的每一行
        if self.mode == "mid":
            # 获取方框的左上角坐标和宽度、高度
            x, y, w, h = bbox_list[:4]
            # 在方框左上角上加上缺陷类型和置信系数
            defect_type = bbox_list[4]
            confidence = bbox_list[5]
            
            # 绘制方框
            #cv2.rectangle(img, (x, y), (x + w, y + h), self.colors[defect_type], 2)
            cv2.circle(img, (int(x+w/2), int(y+h/2)),int((w+h)/4),self.colors[defect_type],2)
            cv2.circle(img, (int(x+w/2), int(y+h/2)), 2, self.colors[defect_type], 2)
            str_confidence = "{:.3f}".format(confidence)
            boxText = self.labels[defect_type] + ' ' + str_confidence + ' ' + "x = {:d} ".format(int(x+w/2)) + "y = {:d} ".format(int(y+h/2))
            cv2.putText(img, boxText, (x, y - 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, self.colors[defect_type], 2)            
            cv2.circle(img, (int(x+w/2), int(y+h/2)), 2, self.colors[defect_type], 2)
            
        else:
            for bbox in bbox_list:
                # 获取方框的左上角坐标和宽度、高度
                x, y, w, h = bbox[:4]
                # 在方框左上角上加上缺陷类型和置信系数
                defect_type = bbox[4]
                confidence = bbox[5]
            
                # 绘制方框
                cv2.rectangle(img, (x, y), (x + w, y + h), self.colors[defect_type], 2)
                str_confidence = "{:.3f}".format(confidence)      
                cv2.putText(img, self.labels[defect_type] + ' ' + str_confidence, (x, y - 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 1, self.colors[defect_type], 2)
            cv2.putText(img, "num = {:}".format(len(bbox_list)), (50, 50),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, self.colors[defect_type], 2)

    def calDistance(self, x1, y1, x2, y2):
        return int(math.sqrt((x2 - x1)**2 + (y2 - y1)**2))



#if __name__ == "__main__":    
    
#    yolov8_detector = YOLOv8_Onnx()
    #showImg,resultBoxs = yolov8_detector(img1,"mid")


