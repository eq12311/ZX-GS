


from cmath import pi
from turtle import distance
import numpy as np
import math
import copy



class calculation(object):
    def __init__(self,RotationMatrix):
        self.RotationMatrix = RotationMatrix
        #码垛托盘起始点   
        print("RotationMatrix")   
        print(RotationMatrix)

    """
    euler 欧拉角
    vector 向量
    函数功能：求出欧拉变换后的向量
    """
    def revolve(self,euler,vector):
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

    """
    euler 欧拉角
    函数功能：求出旋转矩阵
    """
    def rotation_matrix(self,euler):
        u = euler['u'] / 180 * math.pi
        v = euler['v'] / 180 * math.pi
        w = euler['w'] / 180 * math.pi

        a = np.array([[1,0,0],[0,math.cos(u),-math.sin(u)],[0,math.sin(u),math.cos(u)]])
        b = np.array([[math.cos(v),0,math.sin(v)],[0,1,0],[-math.sin(v),0,math.cos(v)]])
        c = np.array([[math.cos(w),-math.sin(w),0],[math.sin(w),math.cos(w),0],[0,0,1]])

        d = np.dot(c, b)
        d = np.dot(d, a)

        return d


    """
    ident_point 识别点
    visual_coordinate 视觉坐标
    ident_euler 识别姿态
    camera_T 相机偏移矩阵
    函数名：获取物体的实际位置
    """
    def GetRealPoint(self,ident_point,visual_coordinate,ident_euler,camera_T,rotation_matrix=None):#获取物体的实际位置
        R = self.RotationMatrix if rotation_matrix is None else rotation_matrix
        camera_T_R = self.revolve(ident_euler,camera_T)
        visual_coordinate_R = self.revolve(ident_euler,R@visual_coordinate)   
        real_point = ident_point + camera_T_R + visual_coordinate_R 

        return copy.deepcopy(real_point)


    """
    real_point 物体的实际位置
    clamp_euler 夹爪夹取姿态
    clamp_T 夹爪偏移矩阵
    函数名：获取夹取点
    """
    def GetThePinchPoint(self,real_point,clamp_euler,clamp_T):#获取夹取点
        clamp_T_R = self.revolve(clamp_euler,clamp_T)    
        clamp_point = real_point - clamp_T_R

        return copy.deepcopy(clamp_point)

    """
    real_point 物体的实际点位
    camera_T 相机偏移
    ident_euler 二次识别时的姿态
    hight 再次识别物体，相机与物体的高度
    函数名：获取再次识别点
    """
    def GetTwiceIdentPoint(self,real_point,camera_T,ident_euler,hight,rotation_matrix=None):#获取二次识别点位
        R = self.RotationMatrix if rotation_matrix is None else rotation_matrix
        vector_target = self.revolve(ident_euler,R@np.array([0,0,hight]))
        camera_T_R = self.revolve(ident_euler,camera_T)
        twice_ident_point = real_point - vector_target - camera_T_R 
        
        return copy.deepcopy(twice_ident_point)

    """
    real_point 物体的实际点位
    camera_T 相机偏移
    ident_euler 二次识别时的姿态
    hight 再次识别物体，相机与物体的高度
    函数名：获取再次识别点
    """
    def GetTwiceIdentPoint2(self,real_point,camera_T,ident_euler,vispoint,rotation_matrix=None):#获取二次识别点位
        R = self.RotationMatrix if rotation_matrix is None else rotation_matrix
        vector_target = self.revolve(ident_euler,R@vispoint)
        camera_T_R = self.revolve(ident_euler,camera_T)
        twice_ident_point = real_point - vector_target - camera_T_R 
        
        return copy.deepcopy(twice_ident_point)

        

    """
    input_list 输入列表
    limit 误差范围
    函数功能：实现将输入列表中误差范围小于指定范围的点归一化
    """
    def GetOneList(self,input_list,limit):
        output_list = []
        while len(input_list)!=0:
            first = input_list[0]
            flag = 0
            for i in output_list:
                distanceItoFirst = ((first[0]-i[0])**2+(first[1]-i[1])**2+(first[2]-i[2])**2)**0.5
                if distanceItoFirst <= limit:
                    flag = 1
                    break
            if flag == 0:
                output_list.append(copy.deepcopy(first))
            input_list.remove(first)

        return output_list

    """
    input_list 输入列表
    lenth 长度
    函数功能：计算出与上挂钩端点距离为lenth长度的一个点
    """
    def GetAboveVector(self,input_list,lenth):
        P0 = np.array([input_list[0][0],input_list[0][1],input_list[0][2]]) #二维码坐标1
        P1 = np.array([input_list[1][0],input_list[1][1],input_list[1][2]]) #二维码坐标2
        P2 = np.array([input_list[2][0],input_list[2][1],input_list[2][2]]) #挂钩1起点
        P3 = np.array([input_list[3][0],input_list[3][1],input_list[3][2]]) #挂钩1终点

        a = P3 - P2         #挂钩方向向量                                                       
        b = P1 - P0         #二维码方向向量
        c = np.cross(a, b)  #公垂向量
        d = np.array([[a[0],a[1],a[2]],[b[0],b[1],b[2]],[c[0],c[1],c[2]]]) 
        inverse_d = np.linalg.inv(d) 

        e = inverse_d@(P0 - P2) #求三个方向系数

        P4 = P2 + a*e[0]        #公垂线与挂钩交点
        P6 = P0 - b*e[1]        #公垂线与二维码连线交点        

        P5 = P4 + a/np.linalg.norm(a)*lenth  #与上挂钩端点距离lenth长度的一个点

        return P5

    """
    input_list 输入列表
    lenth 长度
    函数功能：计算出与上挂钩端点距离为lenth长度的一个点
    """
    def GetBelowVector(self,input_list,hight,lenth):
        P0 = np.array([input_list[0][0],input_list[0][1],input_list[0][2]])#二维码坐标1
        P1 = np.array([input_list[1][0],input_list[1][1],input_list[1][2]])#二维码坐标2
        P2 = np.array([input_list[2][0],input_list[2][1],input_list[2][2]])#挂钩起点
        P3 = np.array([input_list[3][0],input_list[3][1],input_list[3][2]])#挂钩终点

        a = P3 - P2         #挂钩方向向量                                                       
        b = P1 - P0         #二维码方向向量
        c = np.cross(a, b)  #公垂向量
        d = np.array([[a[0],a[1],a[2]],[b[0],b[1],b[2]],[c[0],c[1],c[2]]]) 
        inverse_d = np.linalg.inv(d) 

        e = inverse_d@(P0 - P2) #求三个方向系数

        P4 = P2 + a*e[0]        #公垂线与挂钩交点
        P6 = P0 - b*e[1]        #公垂线与二维码连线交点        
       
        h = b[2]                                 #二维码高度差                                                      
        l = (b[0]**2+b[1]**2)**0.5               #二维码距离差
        angle = math.atan2(h,l)                  #两二维码连线倾斜角（即横杠在机械臂坐标系的倾斜角）
        Hight = hight*math.cos(angle)            #挂钩与二维码的距离差（机械臂坐标系中）

        r = P3 - P2                              #挂钩1方向向量
        P8  = P2+r*((P6[2]-Hight-P2[2])/(r[2]))  #挂钩1真实起点
        P11 = P8 +r/np.linalg.norm(r)*lenth      #与挂钩1下挂钩端点距离为lenth的点

        return P11

    #"""
    #input_list 输入列表
    #lenth 长度
    #函数功能：计算出与上挂钩端点距离为lenth长度的一个点
    #"""
    #def GetBelowVector(self,input_list,hight,lenth):
    #    P0 = np.array([input_list[0][0],input_list[0][1],input_list[0][2]])#二维码坐标1
    #    P1 = np.array([input_list[1][0],input_list[1][1],input_list[1][2]])#二维码坐标2
    #    P2 = np.array([input_list[2][0],input_list[2][1],input_list[2][2]])#挂钩起点
    #    P3 = np.array([input_list[3][0],input_list[3][1],input_list[3][2]])#挂钩终点

    #    e = P1 - P0                           #二维码方向向量         
    #    a = P0-0.5*e                          #挂钩1在二维码直线上的投影点
        
    #    h = e[2]                              #二维码高度差                                                      
    #    l = (e[0]**2+e[1]**2)**0.5            #二维码距离差
    #    angle = math.atan2(h,l)               #两二维码连线倾斜角（即横杠在机械臂坐标系的倾斜角）
    #    Hight = hight*math.cos(angle)         #挂钩与二维码的距离差（机械臂坐标系中）

    #    r = P3 - P2                           #挂钩1方向向量
    #    P8  = P2+r*((a[2]-Hight-P2[2])/(r[2]))  #挂钩1真实起点
    #    P11 = P8 +r/np.linalg.norm(r)*lenth   #与挂钩1下挂钩端点距离为lenth的点

    #    return P11


    """
    input_list 输入列表
    lenth 长度
    函数功能：计算出所有上挂钩点位
    """
    def GetAllAboveVector(self,input_list,lenth1,lenth2):
        output_list = []

        for i in range(0,int((len(input_list)-2)/2)):
            input_list2 = []
            input_list2.append(input_list[0])
            input_list2.append(input_list[1])
            input_list2.append(input_list[2*i+2])
            input_list2.append(input_list[2*i+3])
            pos1 = self.GetAboveVector(input_list2,lenth1)
            pos2 = self.GetAboveVector(input_list2,lenth2)
            output_list.append(pos1)
            output_list.append(pos2) 
            
        return output_list

    """
    input_list 输入列表
    lenth 长度
    函数功能：计算出所有下挂钩点位
    """
    def GetAllBelowVector(self,input_list,hight,lenth1,lenth2):
        output_list = []
        for i in range(0,int((len(input_list)-2)/2)):
            input_list2 = []
            input_list2.append(input_list[0])
            input_list2.append(input_list[1])
            input_list2.append(input_list[2*i+2])
            input_list2.append(input_list[2*i+3])
            pos1 = self.GetBelowVector(input_list2,hight,lenth1)
            pos2 = self.GetBelowVector(input_list2,hight,lenth2)
            output_list.append(pos1)
            output_list.append(pos2)
            
        return output_list

    #"""
    #input_list 输入列表
    #lenth 长度
    #函数功能：计算出所有下挂钩点位
    #"""
    #def GetAllBelowVector(self,input_list,hight,lenth1,lenth2):
    #    output_list = []
    #    for i in range(0,(len(input_list)-2)/2):
    #        input_list2 = []
    #        input_list2.append(input_list[0])
    #        input_list2.append(input_list[1])
    #        input_list2.append(input_list[2*i+2])
    #        input_list2.append(input_list[2*i+3])
    #        pos1 = self.GetBelowVector(input_list2,hight,lenth1)
    #        pos2 = self.GetBelowVector(input_list2,hight,lenth2)
    #        output_list.append(pos1,pos2)  
            
    #    return output_list


    """
    input1 坐标1
    input2 坐标2
    函数功能：计算旋转角度
    """
    def GetRevolveAngle(self,input1,input2):
        P0 = np.array([input1[0],input1[1],input1[2]])#坐标1
        P1 = np.array([input2[0],input2[1],input2[2]])#坐标2
        e = P1 - P0
        angle = math.atan2(e[1],e[0])/math.pi*180

        return angle






            



