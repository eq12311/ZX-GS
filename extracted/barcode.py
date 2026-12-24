from cmath import pi
from collections import UserList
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
                if len(data) >= 14:
                    enpy = {
                        'machineNumber':data[0],
                        'storageNumber':data[1],
                        'DataMatrixNumber':int(data[2]),
                        'leftHookNumber':int(data[3]),
                        'currentHookNumber':int(data[4]),
                        'rightHookNumber':int(data[5]),
                        'hootHype':data[6],
                        'distance1':int(data[7]),
                        'distance2':int(data[8]),
                        'distance3':int(data[9]),
                        'distance4':int(data[10]),
                        'distance5':float(data[11]),
                        'distance6':float(data[12]),
                        'distance7':float(data[13]),
                        'vector': [],
                        'yAdjust': 0.0          # 第18列：上挂钩首次识别位Y修正(mm)，可缺省
                        }
                    if len(data) >= 17 and data[14].strip() != '':
                        enpy['vector'] = np.array([float(data[14]),float(data[15]),float(data[16])])
                    if len(data) >= 18 and data[17].strip() != '':
                        enpy['yAdjust'] = float(data[17])
                    DataMatrixInfo.append(enpy)
                else:
                    print("大圆机信息错误")
                    errorCode = 21
                    return False,errorCode
                #print(data)
            #print(DataMatrixInfo)
            return True,DataMatrixInfo

    def getHookNumber(self,info,DataMatrixLocation,targetHook):#提取挂钩个数及尺寸

        min_element = min(DataMatrixLocation, key=lambda item: item.x)
        max_element = max(DataMatrixLocation, key=lambda item: item.x)

        code1 = np.array([min_element.x,min_element.y,min_element.z])
        code2 = np.array([max_element.x,max_element.y,max_element.z])

        der = code2-code1
        v = -math.asin(der[2]/der[0])
        w = math.atan2(der[1],der[0])
        b = np.array([[math.cos(v),0,math.sin(v)],[0,1,0],[-math.sin(v),0,math.cos(v)]])
        c = np.array([[math.cos(w),-math.sin(w),0],[math.sin(w),math.cos(w),0],[0,0,1]])
        d = np.dot(c, b)
        info2 = []

        hookList = []
        for i in DataMatrixLocation:#查找每个二维码对应的信息
            matching_dicts = [d for d in info if d.get('DataMatrixNumber') == i.id]
            if len( matching_dicts) == 1:
                info2 += matching_dicts

        for i in targetHook:
            leftHook = [d for d in info2 if d.get('leftHookNumber') == i]
            currentHook = [d for d in info2 if d.get('currentHookNumber') == i]
            rightHook = [d for d in info2 if d.get('rightHookNumber') == i]

            size = [d for d in info if d.get('currentHookNumber') == i]#挂钩信息
            if len(size) == 1:
                code = None
                if len(currentHook) == 1:
                    derXStart = -currentHook[0]['distance2']-4
                    derXEnd = -currentHook[0]['distance2']-4 
                    code =  next((item for item in DataMatrixLocation if item.id == currentHook[0]['DataMatrixNumber']), None)
                elif len(rightHook) == 1:
                    derXStart = rightHook[0]['distance3']-4
                    derXEnd = rightHook[0]['distance3']-4 
                    code =  next((item for item in DataMatrixLocation if item.id == rightHook[0]['DataMatrixNumber']), None)
                elif len(leftHook) == 1:
                    derXStart = -leftHook[0]['distance1']-4
                    derXEnd = -leftHook[0]['distance1']-4 
                    code =  next((item for item in DataMatrixLocation if item.id == leftHook[0]['DataMatrixNumber']), None)

                if size[0]['hootHype'] == 'level':
                    derYStart = -40
                    derYEnd = -55
                    derZStart = 10
                    derZEnd = -size[0]['distance4']
                else:
                    derYStart = -30+size[0]['distance5']+size[0]['distance6']*math.cos(math.pi/6)
                    derYEnd = -30+size[0]['distance5']+size[0]['distance6']*math.cos(math.pi/6)-size[0]['distance7']*math.sin(math.pi/6)
                    derZStart = 70-size[0]['distance6']*math.sin(math.pi/6)
                    derZEnd = 70-size[0]['distance6']*math.sin(math.pi/6)-size[0]['distance7']*math.cos(math.pi/6)

                if code is not None:
                    codeCoor = np.array([code.x,code.y,code.z])
                    startPoint = codeCoor + d@np.array([derXStart,derYStart,derZStart])
                    endPoint =  codeCoor + d@np.array([derXEnd,derYEnd,derZEnd])
                    if len(size[0]['vector']) > 0 and size[0]['hootHype'] == 'level':
                        endPoint = startPoint +size[0]['vector']/np.linalg.norm(size[0]['vector'])*size[0]['distance4']
                    elif len(size[0]['vector']) > 0:
                        endPoint = startPoint +size[0]['vector']/np.linalg.norm(size[0]['vector'])*size[0]['distance7']

                    hookList.append({'id':i,'hootHype':size[0]['hootHype'],'start':startPoint,'end':endPoint,
                                     'yAdjust':size[0].get('yAdjust', 0.0)})
        if len(hookList) > 0:
            uppermHooks = []
            bottomHooks = []
            useList = []
            for i in hookList:
                if i['hootHype'] == 'level':
                    uppermHooks.append(i['start'])
                    uppermHooks.append(i['end'])
                    useList.append(i['id'])
            for i in hookList:                
                if i['hootHype'] == 'slanting':
                    bottomHooks.append(i['start'])
                    bottomHooks.append(i['end'])
                    useList.append(i['id'])



            return True,hookList,useList,bottomHooks,uppermHooks
        else:
            errorCode = 23
            return False,errorCode
        
        
        #info = []
        #if len(DataMatrixLocation) >= 2:
        #    for i in DataMatrixInfo:
        #        DataMatrixMsg = []
        #        for j in range(0,len(DataMatrixLocation)):
        #            if i['DataMatrix1Number'] == DataMatrixLocation[j].id:   
        #                DataMatrixMsg.append(DataMatrixLocation[j])
        #                break
        #        for j in range(0,len(DataMatrixLocation)):
        #            if i['DataMatrix2Number'] == DataMatrixLocation[j].id:   
        #                DataMatrixMsg.append(DataMatrixLocation[j])  
        #                break
        #        if len(DataMatrixMsg) == 2:
        #            info = i
        #            break

        #if len(DataMatrixMsg) == 2:   
        #    useHook = []
        #    for i in targetHook:
        #        if i == info['hook1Number'] or i == info['hook2Number'] or i == info['hook3Number'] or i == info['hook4Number'] or i == info['hook5Number'] or i == info['hook6Number'] :
        #            useHook.append(i)
        #    useHook = list(set(useHook))#去除相同的元素
        #    useHook.sort()#列表从小到大排列
        #    if useHook != []:
        #        return True,DataMatrixMsg,info,useHook
        #    else:
        #        errorCode = 23
        #        return False,errorCode
        #else:
        #    errorCode = 22
        #    return False,errorCode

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

    def saveAangle(self,filename,point,ID):
        lines = []
        with open(filename, 'r', encoding='utf-8') as file:
            lines = file.readlines()

        number = 0
        for line in lines:            
            data = line.strip().split(',')
            if data[4] == str(ID):
                strData = str(data[0])
                for i in range(1,14):
                    strData += ','
                    strData += data[i]
                for i in range(0,3):
                    strData += ','
                    strData += str(point[i])
                for i in range(17, len(data)):   # 保留第18列等扩展字段（如 yAdjust）
                    strData += ','
                    strData += data[i]
                strData +=  '\n'
                lines[number] = strData
                break
            number += 1


        with open(filename, 'w', encoding='utf-8') as file:
            file.writelines(lines)



    def radiusAndHight(self,TallQRCode,ShortQRCode,RodCore):
        x1 = TallQRCode.pixelX
        y1 = TallQRCode.pixelY
        x2 = ShortQRCode.pixelX
        y2 = ShortQRCode.pixelY
        x3 = RodCore.pixelX
        y3 = RodCore.pixelY

        if x2 == x1:
            x4 = x2
            y4 = y3
        else:
            k1 = (y2-y1)/(x2-x1)
            b1 = y2 - k1*x2
            k2 = -(1/k1)
            b2 = y3 - k2*x3
            x4 = (b1 - b2)/(k2-k1)
            y4 = k2*x4 +b2

        ratio = self.distance/(((x2-x1)**2+(y2-y1)**2)**0.5)#像素距离比

        h = ((y4-y2)**2+(x4-x2)**2)**0.5*ratio  #棒芯与底部二维码的高度差
        l = ((y4-y3)**2+(x4-x3)**2)**0.5*ratio #棒芯与两二维码连线的距离
        
        radius = h+self.derh1  #胚布半径
        hight = self.derh2 - h #下降高度
        width = self.derl-l
        return radius,hight,width


def main():
    a = 1
    fileName = 'K56大圆机信息.txt'
    code = DataMatrix()
    result = code.readfile(fileName)
    print(result)
    if result[0] == True:
        print(result[1])
    DataMatrixInfo = result[1]
    DataMatrix1 = QRCode(2,-280,-93,641)
    DataMatrix2 = QRCode(3,-90,-94,642)
    DataMatrix3 = QRCode(4,90,-95,643)
    DataMatrix4 = QRCode(5,280,-96,644)
    DataMatrixLocation = []
    DataMatrixLocation.append(DataMatrix1)
    DataMatrixLocation.append(DataMatrix2)
    DataMatrixLocation.append(DataMatrix3)
    DataMatrixLocation.append(DataMatrix4)
    targetHook = [1,2,3,4,5,6]
    result = code.getHookNumber(DataMatrixInfo,DataMatrixLocation,targetHook)
    if result[0] == True:
        print(result[0])
        print(str(result[1]))
        code.getFirstLocation(result[1],result[2])
    else:
        print(result[0])
        print(result[1])

#if __name__ == "__main__":
#    try:
#        main()
#    except Exception as e:
#        print("Main Error:" + str(e.args))



            



