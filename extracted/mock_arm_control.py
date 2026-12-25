#!/usr/bin/env python3
import rospy
from jyzn_msgs.srv import ArmControl, ArmControlResponse
import json

def handle_arm_control(req):
    try:
        data = json.loads(req.command)
        task_type = data.get("task", {}).get("TaskType", "未知")
        rospy.loginfo("[Mock] 收到任务指令: TaskType=%s", task_type)
        rospy.loginfo("[Mock] 原始指令: %s", req.command)
    except Exception as e:
        rospy.logwarn("[Mock] 指令解析失败: %s", str(e))
    
    # 返回成功响应
    return ArmControlResponse(result="success")

if __name__ == '__main__':
    rospy.init_node('mock_arm_control')
    rospy.Service('arm_control', ArmControl, handle_arm_control)
    rospy.loginfo("✅ Mock arm_control 服务已启动！等待 RCS 指令...")
    rospy.spin()
