#!/usr/bin/env python3
# coding:utf-8
import rospy
from sensor_msgs.msg import Joy
#from armControl.msg import armControl
from jyzn_msgs.msg import armControl
from jyzn_msgs.msg import armControlData
from jyzn_msgs.msg import armCurrentData
from jyzn_msgs.msg import armCurrentStatus
import time
import threading
import traceback
import copy
import math
from jyzn_msgs.srv import armHoming  

class JoySubscriber(threading.Thread):
    def __init__(self):
        super().__init__(name="ManagementConnect")
        self.subscriber1 = rospy.Subscriber('/joy', Joy, self.joy_callback1)
        self.subscriber2 = rospy.Subscriber('/armCurrentStatus', armCurrentStatus, self.joy_callback2)
        self.count = 0
        self.count2 = 10000
        self.up = False
        self.down = False
        self.foront = False
        self.later = False
        self.split = False
        self.merge = False
        self.left = False
        self.right = False 
        self.back = False
        
        self.singletime = 0.1
        self.up_maxPos = 0
        self.foront_maxPos = 10000*10*20
        self.split_maxPos = 10000*10*20
        self.left_maxPos = 10000*10*20  
        
        self.up_minPos = -10000*7
        self.foront_minPos = 0
        self.split_minPos = 0
        self.left_minPos = 0
 
        self.up_velocity = 20
        self.foront_velocity = 60*20
        self.split_velocity = 60*20
        self.left_velocity = 60*20
        
        self.up_derPos = self.up_velocity/60*10000*self.singletime
        self.foront_derPos = self.foront_velocity/60*10000*self.singletime
        self.split_derPos = self.split_velocity/60*10000*self.singletime
        self.left_derPos = self.split_velocity/60*10000*self.singletime

        self.init = False
        self.up_coefficient = 0
        self.foront_coefficient = 0
        self.split_coefficient = 0
        self.left_coefficient = 0
        self.motor_control = armControl()
        self.motor_read = armCurrentStatus()
        self.homing_value = 0
        self.result = 0
        
    def run(self):
        self.sendthread = threading.Thread(target=self.Sender, name='ManagementSender', daemon=True)
        self.sendthread.start()
        
        while not rospy.is_shutdown():  # 检查 ROS 是否已关闭
            try:
                if self.back == True:
                    self.result = self.call_arm_homing_service(self.homing_value)
                #self.count2 += 1
                #print(self.count2)                                                          
                time.sleep(1)
            except Exception as e:
                print('other error occur:{}'.format(str(e)))
                time.sleep(1)  

    def limitation(self):
        if self.motor_control.control[0].TargetPosition > self.foront_maxPos:
            self.motor_control.control[0].TargetPosition = self.foront_maxPos
        if self.motor_control.control[0].TargetPosition < self.foront_minPos:
            self.motor_control.control[0].TargetPosition = self.foront_minPos            
        if self.motor_control.control[1].TargetPosition > self.foront_maxPos:
            self.motor_control.control[1].TargetPosition = self.foront_maxPos
        if self.motor_control.control[1].TargetPosition < self.foront_minPos:
            self.motor_control.control[1].TargetPosition = self.foront_minPos    
        if self.motor_control.control[2].TargetPosition > self.up_maxPos:
            self.motor_control.control[2].TargetPosition = self.up_maxPos
        if self.motor_control.control[2].TargetPosition < self.up_minPos:
            self.motor_control.control[2].TargetPosition = self.up_minPos    
        if self.motor_control.control[3].TargetPosition > self.up_maxPos:
            self.motor_control.control[3].TargetPosition = self.up_maxPos
        if self.motor_control.control[3].TargetPosition < self.up_minPos:
            self.motor_control.control[3].TargetPosition = self.up_minPos  
        if self.motor_control.control[4].TargetPosition > self.split_maxPos:
            self.motor_control.control[4].TargetPosition = self.split_maxPos
        if self.motor_control.control[4].TargetPosition < self.split_minPos:
            self.motor_control.control[4].TargetPosition = self.split_minPos   
        if self.motor_control.control[5].TargetPosition > self.split_maxPos:
            self.motor_control.control[5].TargetPosition = self.split_maxPos
        if self.motor_control.control[5].TargetPosition < self.split_minPos:
            self.motor_control.control[5].TargetPosition = self.split_minPos               
        if self.motor_control.control[6].TargetPosition > self.left_maxPos:
            self.motor_control.control[6].TargetPosition = self.left_maxPos
        if self.motor_control.control[6].TargetPosition < self.left_minPos:
            self.motor_control.control[6].TargetPosition = self.left_minPos  

                         
    def call_arm_homing_service(self,homing_value):
        #rospy.wait_for_service('arm_homing')  # 等待服务可用
        try:
            rospy.wait_for_service('arm_homing', timeout=5)
            arm_homing_client = rospy.ServiceProxy('arm_homing', armHoming)  # 创建服务代理对象
        # 准备请求参数
            request = armHoming.Request(homing=homing_value)  # 发送homing参数
            response = arm_homing_client(request)  # 调用服务并获取响应            
            print("Arm Homing Result:", response.result)  # 输出寻零操作的结果
            return response.result
        except rospy.ServiceException as e:
            print("Service call failed: %s"%e)
            return 0            
            
    def Sender(self):
        control = 0
        while not rospy.is_shutdown():  # 检查 ROS 是否已关闭
            
            try:           
                
                if self.init == True:
                    if self.foront == True or self.later == True:
                        self.motor_control.control[0].TargetPosition += int(self.foront_derPos*self.foront_coefficient)
                        self.motor_control.control[1].TargetPosition += int(self.foront_derPos*self.foront_coefficient)                                                
                        control = 1              
                    if self.up == True or self.down == True:
                        self.motor_control.control[2].TargetPosition += int(self.up_derPos*self.up_coefficient)
                        self.motor_control.control[3].TargetPosition += int(self.up_derPos*self.up_coefficient)                                                
                        control = 1
                    if self.split == True or self.merge == True:
                        self.motor_control.control[4].TargetPosition += int(self.split_derPos*self.split_coefficient)
                        self.motor_control.control[5].TargetPosition += int(self.split_derPos*self.split_coefficient)                                                
                        control = 1
                    if self.left == True or self.right == True:
                        self.motor_control.control[6].TargetPosition += int(self.left_derPos*self.left_coefficient)                        
                        control = 1                        
                        
                    self.motor_control.control[0].TargetVelocity = int(self.foront_velocity*self.foront_coefficient)
                    self.motor_control.control[1].TargetVelocity = int(self.foront_velocity*self.foront_coefficient)
                    self.motor_control.control[2].TargetVelocity = int(self.up_velocity*self.up_coefficient)
                    self.motor_control.control[3].TargetVelocity = int(self.up_velocity*self.up_coefficient)
                    self.motor_control.control[4].TargetVelocity = int(self.split_velocity*self.split_coefficient)
                    self.motor_control.control[5].TargetVelocity = int(self.split_velocity*self.split_coefficient)
                    self.motor_control.control[6].TargetVelocity = int(self.left_velocity*self.left_coefficient)
                    
                    self.limitation()

                    if control == 1 and self.back == False:
                        laneline_info_pub = rospy.Publisher('/armControl', armControl, queue_size=10)
                        rate = rospy.Rate(10)
                        laneline_info_pub.publish(self.motor_control)                                                                             
                                                                    
                    self.limitation()
                time.sleep(self.singletime)
            except Exception as e:
                print('other error occur:{}'.format(str(e)))
                time.sleep(1) 




    def joy_callback1(self, data):
        if self.init == False:
            return
        self.up_coefficient = copy.deepcopy(data.axes[1])
        self.foront_coefficient = copy.deepcopy(data.axes[3])
        self.split_coefficient = copy.deepcopy(data.axes[4])
    
        if data.axes[1]>0 :
    	    if self.up == False:   	           	        
    	        self.motor_control.control[2].TargetPosition = min(self.motor_read.motor[2].Position,self.motor_read.motor[3].Position)+int(self.up_derPos*self.up_coefficient*2)
    	        self.motor_control.control[3].TargetPosition = min(self.motor_read.motor[2].Position,self.motor_read.motor[3].Position)+int(self.up_derPos*self.up_coefficient*2)
    	        self.up = True     	    
    	    rospy.loginfo("up:%s", data.axes[1]) 
        else:
            self.up = False 
            
        if data.axes[1]<0 :
            if self.down == False:                
                self.motor_control.control[2].TargetPosition = min(self.motor_read.motor[2].Position,self.motor_read.motor[3].Position)+int(self.up_derPos*self.up_coefficient*2)
                self.motor_control.control[3].TargetPosition = min(self.motor_read.motor[2].Position,self.motor_read.motor[3].Position)+int(self.up_derPos*self.up_coefficient*2)
                self.down = True   	                
            rospy.loginfo("down:%s", data.axes[1])
        else:
            self.down = False  
                          
        if data.axes[3]>0 :
    	    if self.foront == False:
    	        self.motor_control.control[0].TargetPosition = min(self.motor_read.motor[0].Position,self.motor_read.motor[1].Position)+int(self.foront_derPos*self.foront_coefficient*2)
    	        self.motor_control.control[1].TargetPosition = min(self.motor_read.motor[0].Position,self.motor_read.motor[1].Position)+int(self.foront_derPos*self.foront_coefficient*2)
    	        self.foront = True    	    
    	    rospy.loginfo("foront:%s", data.axes[3])
        else:
            self.foront = False
            
        if data.axes[3]<0 :            
            if self.later == False:
                self.motor_control.control[0].TargetPosition = min(self.motor_read.motor[0].Position,self.motor_read.motor[1].Position)+int(self.foront_derPos*self.foront_coefficient*2)
                self.motor_control.control[1].TargetPosition = min(self.motor_read.motor[0].Position,self.motor_read.motor[1].Position)+int(self.foront_derPos*self.foront_coefficient*2)
                self.later = True            
            rospy.loginfo("later:%s", data.axes[3])
        else:
    	    self.later = False   
    	    
        if data.axes[4]>0 :
            if self.split == False:
                self.motor_control.control[4].TargetPosition = min(self.motor_read.motor[4].Position,self.motor_read.motor[5].Position)+int(self.split_derPos*self.split_coefficient*2)
                self.motor_control.control[5].TargetPosition = min(self.motor_read.motor[4].Position,self.motor_read.motor[5].Position)+int(self.split_derPos*self.split_coefficient*2)
                self.split = True
            rospy.loginfo("split:%s", data.axes[5])
        else:
    	    self.split = False
    	    
        if data.axes[4]<0 :
    	    if self.merge == False:
    	        self.motor_control.control[4].TargetPosition = min(self.motor_read.motor[4].Position,self.motor_read.motor[5].Position)+int(self.split_derPos*self.split_coefficient*2)
    	        self.motor_control.control[5].TargetPosition = min(self.motor_read.motor[4].Position,self.motor_read.motor[5].Position)+int(self.split_derPos*self.split_coefficient*2)
    	        self.merge = True
    	    rospy.loginfo("merge:%s", data.axes[5])
        else:
            self.merge = False

        
        if data.axes[5]>0 :
    	    self.motor_control.gripperLeft = True
    	    self.motor_control.gripperRight = True
    	    rospy.loginfo("opean:%s", data.axes[4])

        if data.axes[5]<0 :
    	    self.motor_control.gripperLeft = False
    	    self.motor_control.gripperRight = False
    	    rospy.loginfo("close:%s", data.axes[4])            
            
        if data.buttons[4]>0 :
    	    self.motor_control.rollerLeft = 1
    	    self.motor_control.rollerRight = 1
    	    rospy.loginfo("Forward:%s", data.buttons[4])
    	    
        if data.buttons[5]>0 :
    	    self.motor_control.rollerLeft = -1
    	    self.motor_control.rollerRight = -1
    	    rospy.loginfo("Reverse:%s", data.buttons[5])   
 
        if data.buttons[4] == 0 and data.buttons[5] == 0:
            self.motor_control.rollerLeft = 0
            self.motor_control.rollerRight = 0
                         
    	     	        	                
        if data.buttons[0]>0 :
            if self.left == False:
                self.left_coefficient = 1
                self.motor_control.control[6].TargetPosition = self.motor_read.motor[6].Position+int(self.left_derPos*self.left_coefficient*2)
                self.left = True                
            rospy.loginfo("left:%s", data.buttons[0])
        else:
    	    self.left = False
    	      	    
        if data.buttons[2]>0 :
    	    if self.right == False:
    	        self.left_coefficient = -1
    	        self.motor_control.control[6].TargetPosition = self.motor_read.motor[6].Position+int(self.left_derPos*self.left_coefficient*2)
    	        self.right = True    	        
    	    rospy.loginfo("right:%s", data.buttons[2])
        else:
            self.right = False
                        
        if self.right == False and self.left == False:
            self.left_coefficient = 0
            
        if data.buttons[8]>0 :                                                                        
    	    for i in range(0,len(self.motor_read.motor)):
    	        self.motor_control.control[i].TargetPosition = self.motor_read.motor[i].Position
    	    self.homing_value = 0x3F
    	    self.back = True
    	    rospy.loginfo("back:%s", data.buttons[8])   	        	          	    
        else:
            self.homing_value = 0
            self.back = False
            
    def joy_callback2(self, data):               
        self.motor_read = data
        if self.init == False:
            for i in range(0,len(self.motor_read.motor)):
                ControlData = armControlData()
                ControlData.TargetPosition = self.motor_read.motor[i].Position
                ControlData.TargetVelocity = 0
                self.motor_control.control.append(ControlData)
            self.motor_control.gripperLeft = True
            self.motor_control.gripperRight = True
            self.motor_control.rollerLeft = 0
            self.motor_control.rollerRight = 0            
            self.init = True              
    	#print(data) 	        	        	       	    
        # 在这里处理接收到的Joy消息，例如更新发布的话题内容或其他操作

def main():
    rospy.init_node('joy_subscriber', anonymous=True)
    joy_subscriber = JoySubscriber()
    joy_subscriber.start()
    
    # ROS 自带的信号处理，按下 Ctrl+C 将触发 ROS 关闭
    rospy.on_shutdown(lambda: print("\nClosing the node..."))
        
    rospy.spin()  # 保持节点运行直到关闭

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
