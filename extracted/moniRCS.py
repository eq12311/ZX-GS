#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ROS 节点：发送“上纱”指令（Linux 兼容版）
功能：向 /arm_control 服务发送 TaskType=3 的上纱任务
作者：Qwen
"""

import rospy
import json
from std_msgs.msg import String
from jyzn_msgs.srv import ArmControl


def main():
    rospy.init_node('send_sha_shang', anonymous=True)

    # 等待机械臂控制服务
    rospy.loginfo("等待 arm_control 服务...")
    rospy.wait_for_service('arm_control')
    
    try:
        arm_proxy = rospy.ServiceProxy('arm_control', ArmControl)

        # 构造上纱任务（TaskType=3）
        task = {
            "TaskType": 3,
            "MaterialID": "",
            "count": 1,
            "startAddress": [{
                "location": "D08",
                "type": "0",
                "function": "0",
                "buffList": [15, 16, 17]
            }],
            "endAddress": [{
                "location": "K45",
                "type": "0",
                "function": "0",
                "buffList": [15, 16, 17]
            }],
            "palletInformation": [{
                "location": "D08",
                "number": "1",
                "fuction": "0",
                "count": 1,
                "stateList": ["empty"],
                "countList": [1],
                "Lock": "false"
            }]
        }

        command = {
            "sender": "RCS",
            "senderID": "1#",
            "recipient": "AMR",
            "recipientID": "1#",
            "type": "taskStart",
            "typeID": "1",
            "number": "UPPER_SHA_001",
            "task": task,
            "sendTime": "2026-01-14 16:40:00"
        }

        json_str = json.dumps(command, separators=(',', ':'), ensure_ascii=False)
        rospy.loginfo("发送上纱指令: %s", json_str)

        # 调用服务
        response = arm_proxy(json_str)
        rospy.loginfo("机械臂返回: %s", response.result)

        # 同时发布到 /RCSCommand（供其他节点订阅）
        pub = rospy.Publisher('/RCSCommand', String, queue_size=10, latch=True)
        msg = String()
        msg.data = json_str
        pub.publish(msg)
        rospy.sleep(0.2)  # 确保消息发出

    except rospy.ServiceException as e:
        rospy.logerr("调用 arm_control 服务失败: %s", str(e))
    except Exception as e:
        rospy.logerr("发送上纱指令出错: %s", str(e))


if __name__ == '__main__':
    main()