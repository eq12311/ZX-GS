from cmath import pi
from errno import errorcode
from pickletools import float8
from turtle import distance
import numpy as np
import math
import copy
import os

class QRCode(object):
    def __init__(self,ID,x,y,z):
        self.id = ID
        self.x = x
        self.y = y
        self.z = z

class DataMatrix(object):
    def __init__(self):
        self.count = 0

    def readfile(self,fileName):#提取尺寸参数表
        DataMatrixInfo = []
        errorCode = 0

        if os.path.exists(fileName):            
            print("大圆机信息存在")
        else:
            errorCode = 20
            print("大圆机信息不存在")
            return False,errorCode

        with open(fileName, 'r', encoding='utf-8') as file:
            for line in file:
                # 这里每次循环得到一行内容
                  # strip() 用于去除每行末尾的换行符
                data = line.strip().split(',')
                if data[0] == '大圆机编码':
                    continue
                if len(data) == 26:
                    enpy = {
                        'machineNumber':data[0],
                        'storageNumber':data[1],
                        'DataMatrix1Number':int(data[2]),
                        'DataMatrix2Number':int(data[3]),
                        'hook1Number':int(data[4]),
                        'hook2Number':int(data[5]),
                        'hook3Number':int(data[6]),
                        'hook4Number':int(data[7]),
                        'hook5Number':int(data[8]),
                        'hook6Number':int(data[9]),
                        'distance1':float(data[10]),
                        'distance2':float(data[11]),
                        'distance3':float(data[12]),
                        'distance4':float(data[13]),
                        'distance5':float(data[14]),
                        'distance6':float(data[15]),
                        'distance7':float(data[16]),
                        'distance8':float(data[17]),
                        'distance9':float(data[18]),
                        'distance10':float(data[19]),
                        'distance11':float(data[20]),
                        'distance12':float(data[21]),
                        'distance13':float(data[22]),
                        'distance14':float(data[23]),
                        'distance15':float(data[24]),
                        'distance16':float(data[25])
                        }
                    DataMatrixInfo.append(enpy)
                else:
                    print("大圆机信息错误")
                    errorCode = 21
                    return False,errorCode
                #print(data)
            #print(DataMatrixInfo)
            return True,DataMatrixInfo

    def getHookNumber(self,DataMatrixInfo,DataMatrixLocation,targetHook):#提取挂钩个数及尺寸
        
        info = []
        if len(DataMatrixLocation) >= 2:
            for i in DataMatrixInfo:
                DataMatrixMsg = []
                for j in range(0,len(DataMatrixLocation)):
                    if i['DataMatrix1Number'] == DataMatrixLocation[j].id:   
                        DataMatrixMsg.append(DataMatrixLocation[j])
                        break
                for j in range(0,len(DataMatrixLocation)):
                    if i['DataMatrix2Number'] == DataMatrixLocation[j].id:   
                        DataMatrixMsg.append(DataMatrixLocation[j])  
                        break
                if len(DataMatrixMsg) == 2:
                    info = i
                    break

        if len(DataMatrixMsg) == 2:   
            useHook = []
            for i in targetHook:
                if i == info['hook1Number'] or i == info['hook2Number'] or i == info['hook3Number'] or i == info['hook4Number'] or i == info['hook5Number'] or i == info['hook6Number'] :
                    useHook.append(i)
            useHook = list(set(useHook))#去除相同的元素
            useHook.sort()#列表从小到大排列
            if useHook != []:
                return True,DataMatrixMsg,info,useHook
            else:
                errorCode = 23
                return False,errorCode
        else:
            errorCode = 22
            return False,errorCode

    def getFirstLocation(self,DataMatrixMsg,info):#计算上下挂钩初定位坐标
        code1 = np.array([DataMatrixMsg[0].x,DataMatrixMsg[0].y,DataMatrixMsg[0].z])
        code2 = np.array([DataMatrixMsg[1].x,DataMatrixMsg[1].y,DataMatrixMsg[1].z])
        der = code2-code1
        v = -math.asin(der[2]/der[0])
        w = math.atan2(der[1],der[0])
        b = np.array([[math.cos(v),0,math.sin(v)],[0,1,0],[-math.sin(v),0,math.cos(v)]])
        c = np.array([[math.cos(w),-math.sin(w),0],[math.sin(w),math.cos(w),0],[0,0,1]])
        d = np.dot(c, b)
        upperStart1 = code1+d@np.array([-info['distance1']-4,-40,0])
        upperStop1 = code1+d@np.array([-info['distance1']-4,-55,-info['distance8']])
        upperStart2 = code2+d@np.array([-info['distance3']-4,-40,0])
        upperStop2 = code2+d@np.array([-info['distance3']-4,-55,-info['distance12']])
        upperStart3 = code2+d@np.array([info['distance4']+36,-40,0])
        upperStop3 = code2+d@np.array([info['distance4']+36,-55,-info['distance16']])
        bottomStart1 = code1+d@np.array([-info['distance1']-36,-30+info['distance5']+info['distance6']*math.cos(math.pi/6),40-info['distance6']*math.sin(math.pi/6)])
        bottomStop1 = code1+d@np.array([-info['distance1']-36,-30+info['distance5']+info['distance6']*math.cos(math.pi/6)-info['distance7']*math.sin(math.pi/6),40-info['distance6']*math.sin(math.pi/6)-info['distance7']*math.cos(math.pi/6)])
        bottomStart2 = code1+d@np.array([info['distance2']+4,-30+info['distance5']+info['distance6']*math.cos(math.pi/6),40-info['distance6']*math.sin(math.pi/6)])
        bottomStop2 = code1+d@np.array([info['distance2']+4,-30+info['distance5']+info['distance6']*math.cos(math.pi/6)-info['distance7']*math.sin(math.pi/6),40-info['distance6']*math.sin(math.pi/6)-info['distance7']*math.cos(math.pi/6)])
        bottomStart3 = code2+d@np.array([info['distance4']+4,-30+info['distance5']+info['distance6']*math.cos(math.pi/6),40-info['distance6']*math.sin(math.pi/6)])
        bottomStop3 = code2+d@np.array([info['distance4']+4,-30+info['distance5']+info['distance6']*math.cos(math.pi/6)-info['distance7']*math.sin(math.pi/6),40-info['distance6']*math.sin(math.pi/6)-info['distance7']*math.cos(math.pi/6)])
        hook = []
        hook.append(bottomStart1)
        hook.append(bottomStop1)
        hook.append(upperStart1)
        hook.append(upperStop1)
        hook.append(bottomStart2)
        hook.append(bottomStop2)
        hook.append(upperStart2)
        hook.append(upperStop2)
        hook.append(bottomStart3)
        hook.append(bottomStop3)
        hook.append(upperStart3)
        hook.append(upperStop3)
        return hook
def main():
    a = 1
    fileName = 'K56大圆机信息.txt'
    code = DataMatrix()
    result = code.readfile(fileName)
    print(result)
    if result[0] == True:
        print(result[1])
    DataMatrixInfo = result[1]
    DataMatrix1 = QRCode(3,-179,-78,687)
    DataMatrix2 = QRCode(4,118,-82,655)
    DataMatrixLocation = []
    DataMatrixLocation.append(DataMatrix1)
    DataMatrixLocation.append(DataMatrix2)
    targetHook = [7,10,11]
    result = code.getHookNumber(DataMatrixInfo,DataMatrixLocation,targetHook)
    if result[0] == True:
        print(result[0])
        print(str(result[1]))
        print(result[2])
        print(result[3])
        code.getFirstLocation(result[1],result[2])
    else:
        print(result[0])
        print(result[1])

if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        print("Main Error:" + str(e.args))



            



