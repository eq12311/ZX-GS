#!/usr/bin/env python3
# coding:utf-8
import rospy

from jyzn_msgs.msg import Coordinates
from jyzn_msgs.msg import IdentificationControl
from jyzn_msgs.msg import IdentificationResult
import time
import threading
import traceback
import copy
import math
from datetime import datetime
import queue
import config

# 视觉识别通信接收超时（秒）。
# 视觉端内部识别超时为 timeout_s=10.0s，实测整轮超时任务的回包耗时在 10.01~10.12s 才完成，
# 再加上 ROS 发布/订阅传输延迟，回包到达机器人侧约在 10.1~10.2s。
# 原来这里只等 10.0s，会在视觉回包到达前超时放弃、丢弃刚到的结果；因此改为 12.5s。
# 需要临时调整可直接改此常量，或单条视觉 link 里传 'timeout' 覆盖（不改 ActionSingle 默认行为）。
VIS_RECV_TIMEOUT_SEC = 12.5

class upperConnectVisual(threading.Thread):
    def __init__(self):
        super().__init__(name="visualConnect")
        self.subscriber = rospy.Subscriber('/visualFeedback', IdentificationResult, self.visualFeedback_callback)
        self.upper_pub = rospy.Publisher('/visualCommand', IdentificationControl, queue_size=10)
        rate = rospy.Rate(10)
        self.visualFeedback = IdentificationResult()
        self.visualCommand = IdentificationControl() 
        self.recvQueue = queue.Queue()                           
        self.singletime = 2
        self.init = False
        self.count = 0
        self.number = 0
        
    def run(self):
        self.sendthread = threading.Thread(target=self.Sender, name='visualSender', daemon=True)
        self.sendthread.start()
        print("upperConnectVis")
        while not rospy.is_shutdown():  # 检查 ROS 是否已关闭
            
            try:                                                       
                time.sleep(self.singletime)

                #self.vis_commuications(Command)   
                time.sleep(1)              
            except Exception as e:
                print('other error occur:{}'.format(str(e)))
                time.sleep(1)  
                                              
    def Sender(self):
        control = 0
        while not rospy.is_shutdown():  # 检查 ROS 是否已关闭            
            try:                                                                                                       
                
                time.sleep(self.singletime)
            except Exception as e:
                print('other error occur:{}'.format(str(e)))
                time.sleep(1) 
                
    def pubTest(self):
        self.visualCommand = IdentificationControl()
        self.visualCommand.Mode = 0x10
        fails = 0                      # 握手失败次数；日志限流，避免视觉未就绪时刷屏
        while 1:
            try:
                self.recvQueue.queue.clear()
                self.upper_pub.publish(self.visualCommand)

                rdata = self.recvQueue.get(timeout = 3)
                if rdata.Mode == 0x10:
                    if fails:
                        config.log.logger.info("-----VISUAL OK -------- (此前失败 %d 次)" % fails)
                    else:
                        config.log.logger.info("-----VISUAL OK --------")
                    break
                else:
                    fails += 1
                    if fails == 1 or fails % 10 == 0:
                        config.log.logger.info("-----VISUAL Error -------- 第%d次" % fails)
                    time.sleep(1)
            except Exception as e:
                fails += 1
                if fails == 1 or fails % 50 == 0:
                    config.log.logger.info("----- VISUAL Error -------- 第%d次" % fails)
                time.sleep(0.1)

    def vis_commuications(self,link):            
        try:
            current_time = datetime.now()
            formatted_time = current_time.strftime('%Y%m%d%H%M%S')
            self.number += 1   
            Command = IdentificationControl()
            Command.Mode = link['Mode']
            Command.visualType = link['visualType']
            Command.ID = link['ID']
            Command.InnerD = link['InnerD']
            Command.OutsideD = link['OutsideD']
            Command.SpindlesId = link['SpindlesId']
            Command.SpindlesHeight = link['SpindlesHeight']
            Command.CameraHeight = link['CameraHeight']
            Command.BarcodeLeft = link['BarcodeLeft']
            Command.BarcodeRight = link['BarcodeRight']                                 
            self.visualCommand = copy.deepcopy(Command)
            self.visualCommand.ID = Command.ID +'_'+ formatted_time +'_' + "{:06d}".format(self.number)
            self.recvQueue.queue.clear()
            wait_timeout = float(link.get('timeout', VIS_RECV_TIMEOUT_SEC))
            t_send = time.time()
            self.upper_pub.publish(self.visualCommand)
            rdata = self.recvQueue.get(timeout = wait_timeout)
            if rdata.ID == self.visualCommand.ID and rdata.Results == True:
                config.log.logger.info("--------------------------")
                #print(self.visualCommand)
                config.log.logger.info(str(self.visualCommand))
                config.log.logger.info("--------------------------")
                #print(rdata)
                config.log.logger.info(str(rdata))
                return True,rdata
            else:
                return False,rdata                             
        except Exception as e:
            # 超时/异常时立即返回失败，不再额外 sleep(1)（原逻辑 10s 超时后还要白等 1s 共 11s）
            try:
                elapsed = time.time() - t_send if 't_send' in locals() else -1.0
                config.log.logger.info("视觉通信超时/异常: ID={} 已等待={:.3f}s 上限={}s 异常={}".format(
                    getattr(getattr(self, 'visualCommand', None), 'ID', ''), elapsed,
                    link.get('timeout', VIS_RECV_TIMEOUT_SEC) if isinstance(link, dict) else VIS_RECV_TIMEOUT_SEC,
                    str(e)))
            except Exception:
                pass
            return False,IdentificationResult()
            
    def visualFeedback_callback(self, data):
        if data.ID == self.visualCommand.ID :
            self.recvQueue.put(copy.deepcopy(data))

def main():
    rospy.init_node('upperConnectVisual', anonymous=True)
    ucv = upperConnectVisual()
    ucv.start() 
    rospy.spin()  # 保持节点运行直到关闭

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
