#!/usr/bin/env python3
# coding:utf-8
import rospy
from jyzn_msgs.msg import IdentificationControl, IdentificationResult, Coordinates

def publish_visual_command():
    rospy.init_node('visual_command_publisher', anonymous=True)

    defaultParam = {
        'testSW': True,
        'testMode': 0x83,
        'testType': 1,
        'testCnt':10,
        'innerD': 120,
        'outsideD': 130,
        'SpindlesHeight': 0,
        'CameraHeight': 624,
        'Rate': 0.5
    }
    tempParam = rospy.get_param('~commandParam', defaultParam)
    print("tempParam")
    print(tempParam)
    print("tempParam-")
    testParam = {**defaultParam, **tempParam}
    print(testParam)

    pub = rospy.Publisher('/visualCommand', IdentificationControl, queue_size=10)
    rate = rospy.Rate(testParam['Rate'])  # 1Hz
    sendCnt = 0
    while not rospy.is_shutdown():
        # 创建一个IdentificationControl消息实例并填充数据
        if testParam['testSW']:
            
            msg = IdentificationControl()
            msg.Mode = testParam['testMode']
            msg.visualType = testParam['testType']
            msg.ID = "testID"
            msg.InnerD = testParam['innerD']
            msg.OutsideD = testParam['outsideD']
            msg.SpindlesId = 5
            msg.SpindlesHeight = 0
            msg.CameraHeight = testParam['CameraHeight']
            msg.BarcodeLeft = 0
            msg.BarcodeRight = 0
            if sendCnt < testParam['testCnt']:
                # 发布消息
                pub.publish(msg)
                sendCnt+=1

                rospy.loginfo("Published visual command message")
        rate.sleep()

if __name__ == '__main__':
    try:
        publish_visual_command()
    except rospy.ROSInterruptException:
        pass





