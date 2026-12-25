# upperConnectRCS.py (新版)
#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import socket
import struct
import json
import threading
import config
from datetime import datetime
from std_msgs.msg import String
from jyzn_msgs.srv import RobotCommand, RobotCommandResponse
import queue

SYNC_BYTE = 0xAC
PROTOCOL_VERSION = 1

class UpperConnectROS(threading.Thread):
    def __init__(self, task_queue=None):
        super().__init__(name="UpperROS_node")
        self.task_queue = task_queue or queue.Queue()
        self.CurrentStatus = "Idle"  # Idle, Busy, Paused, Error
        self.fault_locked = False     # 机械臂故障上报后置True：拒绝新任务、保持Error状态直至重启
        self._fault_reject_logged = False  # fault_locked 期间“拒绝覆盖状态”日志只打一次，避免刷屏
        self.current_act_id = None
        self.lock = threading.Lock()
        self.Action_reception_2200 = []
        

        self.robotstatus = {
                            "ret_code":0,
                            "create_time":"shuuu",
                            "err_msg":str(1),
                            "act_status":0,
                            "arm_status":0,
                            "act_name":"usn",
                            "act_id": "12200",
                            "act_data": {"progress":"2",
                                          "startAddress":[{"location":str(1),
                                                           "number":str(1),
                                                           "count":0,
                                                           "stateList":str(1)}],
                                          "endAddress":[{"location":str(1),
                                                           "number":str(1),
                                                           "count":0,
                                                           "stateList":str(1)}]}}
        # 服务
        self.service = rospy.Service('/robot_command', RobotCommand, self.handle_robot_command)
        
        # 话题
        self.status_pub = rospy.Publisher('/robot_status', String, queue_size=10)
        self.alarm_pub = rospy.Publisher('/robot_alarm', String, queue_size=10)

        # 控制信号队列（供 robot.py 使用）
        self.pause_event = threading.Event()
        self.cancel_flag = False
        self.emergency_stop = False
        
    # 👇 新增：供外部线程（如 Business）安全更新状态
    def update_status(self, kwargs):
        with self.lock:
            if self.fault_locked:
                # 统一兜底：机械臂已上报故障并锁定 Error 时，任何调用都不允许覆盖故障状态为完成/正常
                # 日志只打第一次，避免上层反复调用时刷屏
                if not self._fault_reject_logged:
                    self._fault_reject_logged = True
                    try:
                        config.log.logger.info("!!! 拒绝覆盖故障状态: fault_locked=True, 忽略 act_status={} arm_status={}".format(
                            kwargs.get('act_status'), kwargs.get('arm_status')))
                    except Exception:
                        pass
                return
            self.robotstatus = {
                            "ret_code":int(kwargs.get('ret_code',0)),
                            "create_time":rospy.Time.now().to_sec(),
                            "err_msg":str(kwargs.get('err_msg',0)),
                            "act_status":kwargs['act_status'],
                            "arm_status":kwargs['arm_status'],
                            "act_name":self.Action_reception_2200["act_name"],
                            "act_id": self.Action_reception_2200["act_id"],
                            "act_data": {"progress":str(kwargs['number']),
                                          "startAddress":[{"location":self.Action_reception_2200["act_parameter"]["startAddress"][0]['location'],
                                                           "number":self.Action_reception_2200["act_parameter"]["startAddress"][0]['number'],
                                                           "count":self.Action_reception_2200["act_parameter"]["startAddress"][0]['count']-kwargs['number'],
                                                           "stateList":kwargs.get('stateList', "half_full")}],
                                          "endAddress":[{"location":self.Action_reception_2200["act_parameter"]["endAddress"][0]['location'],
                                                           "number":self.Action_reception_2200["act_parameter"]["endAddress"][0]['number'],
                                                           "count":self.Action_reception_2200["act_parameter"]["endAddress"][0]['count']+kwargs['number'],
                                                           "stateList":self.Action_reception_2200["act_parameter"]["endAddress"][0]['stateList']}]}}

    def report_fault(self, code, msg="", number=0):
        """机械臂/动作故障上报：置 Error 并立即发布故障状态，禁止 RCS 误判任务完成而让 AMR 继续前进。
        注意 act_status 保持 2（未完成，绝不发4）、arm_status=2（异常）、ret_code=故障码、err_msg=说明。"""
        with self.lock:
            self.CurrentStatus = "Error"
            self.fault_locked = True
            try:
                act_name = self.Action_reception_2200.get("act_name", "")
                act_id = self.Action_reception_2200.get("act_id", "")
                act_param = self.Action_reception_2200.get("act_parameter", {})
                start = act_param.get("startAddress", [{}])[0]
                end = act_param.get("endAddress", [{}])[0]
                act_data = {
                    "progress": str(number),
                    "startAddress": [{"location": start.get("location", ""), "number": start.get("number", ""),
                                      "count": start.get("count", 0) - number, "stateList": start.get("stateList", "half_full")}],
                    "endAddress": [{"location": end.get("location", ""), "number": end.get("number", ""),
                                    "count": end.get("count", 0) + number, "stateList": end.get("stateList", "half_full")}],
                }
            except Exception:
                act_name = ""
                act_id = ""
                act_data = {}
            try:
                code_val = int(code)
            except (TypeError, ValueError):
                code_val = -1
            self.robotstatus = {
                "ret_code": code_val,
                "create_time": rospy.Time.now().to_sec(),
                "err_msg": str(msg) if msg else "arm motion fault code={}".format(code_val),
                "act_status": 2,   # 未完成/执行中：不发4，RCS不会当成完成而放行AMR
                "arm_status": 2,   # 0正常 1忙 -> 2异常
                "act_name": act_name,
                "act_id": act_id,
                "act_data": act_data,
            }
            try:
                m = String()
                m.data = json.dumps(self.robotstatus, ensure_ascii=False)
                self.status_pub.publish(m)
                a = String()
                a.data = json.dumps({"ret_code": code_val, "err_msg": self.robotstatus["err_msg"],
                                     "act_id": act_id}, ensure_ascii=False)
                self.alarm_pub.publish(a)
            except Exception:
                pass
            try:
                config.log.logger.info("!!! 故障上报RCS: ret_code={} arm_status=2 act_status=2 err_msg={}".format(code_val, self.robotstatus["err_msg"]))
            except Exception:
                pass

    def run(self):
        rate = rospy.Rate(1)
        while not rospy.is_shutdown():
            rate.sleep()
            msg = String()
            msg.data = json.dumps(self.robotstatus)
            #msg.data = "{OK:1}"
            self.status_pub.publish(msg)
            #alm = String()
            #alm.data = "{Error:1}"
            #self.alarm_pub.publish(alm)

    def handle_robot_command(self, req):

        rospy.loginfo(f"[ROS] service {req.code} : {req.cmd}")

        try:
            response = RobotCommandResponse()
            response.result = json.dumps(self._handle_message( req.code, req.cmd))
            return response
        except Exception as e:
            rospy.logerr(f"[ROS] Handle packet error: {e}")

    # 响应消息 2200 2201 2202 2203 5000
    def _handle_message(self, msg_type: int, buf):
        current_time = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
        resp = {"ret_code": 0, "create_time": current_time, "err_msg": ""}

        with self.lock:
            if msg_type == 2200:  # 接收动作指令
                payload = json.loads(buf)
                act_name = payload.get('act_name')
                act_id = payload.get('act_id')
                act_param = payload.get('act_parameter')
                print(act_param['gsMode'])
                rospy.loginfo(f"[ROS] 2200 act_name={act_name} materialID={act_param.get('materialID')}")
                self.Action_reception_2200 = payload

                if not all([act_name, act_id, isinstance(act_param, dict)]):
                    resp.update({"ret_code": -1, "err_msg": "Missing fields in 2200"})
                elif self.CurrentStatus not in ["Idle", "Error"] or self.fault_locked:
                    resp.update({"ret_code": -2, "err_msg": f"Busy/Locked: {self.CurrentStatus}"})
                else:
                    # 映射动作名到 TaskType
                    task_type_map = {
                        "SS": 1,   # 上纱 → tray_platform
                        "QSD": 0,  # 取纱锭 → platform_Yarn
                        "XX": 2,   # 下纱 → Yarn_platform
                        "HSST": 3  # 回收纱筒 → platform_tray
                    }
                    if act_name not in task_type_map:
                        resp.update({"ret_code": -3, "err_msg": f"Unknown act_name: {act_name}"})
                    else:
                        # 构造 project 结构（匹配 robot.py 的期望格式）
                        if task_type_map[act_name] == 1:
                            s = act_param['endAddress'][0]['number']
                        elif task_type_map[act_name] == 2:
                            s = act_param['startAddress'][0]['number']
                        else:
                            s = "sj100,sj101"
                        project = {
                            'number': act_id,
                            'task': {
                                'TaskType': task_type_map[act_name],
                                'count': act_param.get('count', 0),
                                'palletInformation': [],  # 可选，原逻辑会覆盖
                                "gsMode": act_param['gsMode'],
                                #'endAddress': act_param.get('endAddress', []),
                                'endAddress':[{
                                    "location": "K45",
                                    "type": "0",
                                    "function": "0",
                                    "buffList": [int(x[2:]) for x in s.split(',')]
                                    #"buffList": [100, 101]
                                }],
                                'startAddress': act_param.get('startAddress', []),
                                'materialID': act_param.get('materialID', '')
                            }
                        }
                        self.task_queue.put(project)
                        print(project)

                        self.CurrentStatus = "Busy"
                        self.current_act_id = act_id
                        self.cancel_flag = False
                        self.emergency_stop = False
                        self.pause_event.clear()
                        rospy.loginfo(f"[ROS] Started task {act_name} ID: {act_id}")

            elif msg_type == 5000:  # 软急停
                payload = json.loads(buf)
                if payload.get('status', False):
                    self.emergency_stop = True
                    self.CurrentStatus = "Error"
                    self.current_act_id = None
                    rospy.logwarn("[ROS] Soft emergency stop triggered!")

            elif msg_type == 2202:  # 暂停
                if self.CurrentStatus == "Busy":
                    self.CurrentStatus = "Paused"
                    self.pause_event.set()
                    rospy.loginfo("[ROS] Task paused")

            elif msg_type == 2203:  # 取消
                if self.CurrentStatus in ["Busy", "Paused"]:
                    self.cancel_flag = True
                    self.CurrentStatus = "Idle"
                    self.current_act_id = None
                    rospy.loginfo("[ROS] Task canceled")

            elif msg_type == 2201:  # 继续
                if self.CurrentStatus == "Paused":
                    self.CurrentStatus = "Busy"
                    self.pause_event.clear()
                    rospy.loginfo("[ROS] Task resumed")

            else:
                resp.update({"ret_code": -4, "err_msg": f"Unsupported type: {msg_type}"})

        return  (resp)

    def get_control_flags(self):
        """供 robot.py 查询控制状态"""
        with self.lock:
            return {
                'pause': self.pause_event.is_set(),
                'cancel': self.cancel_flag,
                'emergency': self.emergency_stop,
                'status': self.CurrentStatus
            }

    def set_idle(self):
        with self.lock:
            self.CurrentStatus = "Idle"
            self.current_act_id = None
