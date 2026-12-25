# upperConnectRCS.py (新版)
#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import socket
import struct
import json
import threading
from datetime import datetime
from std_msgs.msg import String
import queue

SYNC_BYTE = 0xAC
PROTOCOL_VERSION = 1

def parse_packet(data: bytes):
    if len(data) < 10:
        raise ValueError("Packet too short")
    if data[0] != SYNC_BYTE:
        raise ValueError("Invalid sync byte")
    version = data[1]
    if version != PROTOCOL_VERSION:
        raise ValueError(f"Unsupported protocol version: {version}")
    seq_num = struct.unpack('>H', data[2:4])[0]
    msg_type = struct.unpack('>H', data[4:6])[0]
    data_len = struct.unpack('>I', data[6:10])[0]
    if len(data) < 10 + data_len:
        raise ValueError("Incomplete packet")
    json_data = data[10:10+data_len]
    payload = json.loads(json_data.decode('utf-8'))
    return seq_num, msg_type, payload

def build_response(seq_num: int, msg_type: int, payload: dict) -> bytes:
    json_str = json.dumps(payload, separators=(',', ':'), ensure_ascii=False)
    data_bytes = json_str.encode('utf-8')
    data_len = len(data_bytes)
    header = struct.pack('>BBHHI', SYNC_BYTE, PROTOCOL_VERSION, seq_num, msg_type, data_len)
    return header + data_bytes

class UpperConnectRCS(threading.Thread):
    def __init__(self, host='0.0.0.0', port=8888, task_queue=None):
        super().__init__(name="RCSConnect")
        self.host = host
        self.port = port
        self.task_queue = task_queue or queue.Queue()
        self.socket = None
        self.CurrentStatus = "Idle"  # Idle, Busy, Paused, Error
        self.current_act_id = None
        self.lock = threading.Lock()
        self.status_pub = rospy.Publisher('/arm_status', String, queue_size=10)

        # 控制信号队列（供 robot.py 使用）
        self.pause_event = threading.Event()
        self.cancel_flag = False
        self.emergency_stop = False

    def run(self):
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            self.socket.bind((self.host, self.port))
            self.socket.listen(5)
            rospy.loginfo(f"[RCS Server] Listening on {self.host}:{self.port}")
        except Exception as e:
            rospy.logerr(f"[RCS] Bind error: {e}")
            return

        while not rospy.is_shutdown():
            try:
                conn, addr = self.socket.accept()
                threading.Thread(target=self.handle_client, args=(conn, addr), daemon=True).start()
            except Exception as e:
                if not rospy.is_shutdown():
                    rospy.logwarn(f"[RCS] Accept error: {e}")

    def handle_client(self, conn, addr):
        buffer = b""
        try:
            while not rospy.is_shutdown():
                data = conn.recv(1024)
                if not data: break
                buffer += data
                while len(buffer) >= 10:
                    sync_idx = buffer.find(bytes([SYNC_BYTE]))
                    if sync_idx != 0:
                        buffer = buffer[sync_idx:] if sync_idx != -1 else b""
                        if len(buffer) < 10: break
                    data_len = struct.unpack('>I', buffer[6:10])[0]
                    total_len = 10 + data_len
                    if len(buffer) < total_len: break
                    packet = buffer[:total_len]
                    buffer = buffer[total_len:]
                    try:
                        seq_num, msg_type, payload = parse_packet(packet)
                        response = self._handle_message(seq_num, msg_type, payload)
                        conn.sendall(response)
                    except Exception as e:
                        rospy.logerr(f"[RCS] Handle packet error: {e}")
                        break
        except Exception as e:
            rospy.logerr(f"[RCS] Client {addr} error: {e}")
        finally:
            conn.close()

    def _handle_message(self, seq_num: int, msg_type: int, payload: dict):
        current_time = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
        resp = {"ret_code": 0, "create_time": current_time, "err_msg": ""}

        with self.lock:
            if msg_type == 2200:  # 接收动作指令
                act_name = payload.get('act_name')
                act_id = payload.get('act_id')
                act_param = payload.get('act_parameter')

                if not all([act_name, act_id, isinstance(act_param, dict)]):
                    resp.update({"ret_code": -1, "err_msg": "Missing fields in 2200"})
                elif self.CurrentStatus not in ["Idle", "Error"]:
                    resp.update({"ret_code": -2, "err_msg": f"Busy: {self.CurrentStatus}"})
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
                        project = {
                            'number': act_id,
                            'task': {
                                'TaskType': task_type_map[act_name],
                                'count': act_param.get('count', 0),
                                'palletInformation': [],  # 可选，原逻辑会覆盖
                                #'endAddress': act_param.get('endAddress', []),
                                'endAddress':[{
                                    "location": "K45",
                                    "type": "0",
                                    "function": "0",
                                    "buffList": [15, 16]
                                }],
                                'startAddress': act_param.get('startAddress', []),
                                'materialID': act_param.get('materialID', '')
                            }
                        }
                        self.task_queue.put(project)

                        self.CurrentStatus = "Busy"
                        self.current_act_id = act_id
                        self.cancel_flag = False
                        self.emergency_stop = False
                        self.pause_event.clear()
                        rospy.loginfo(f"[RCS] Started task {act_name} ID: {act_id}")

            elif msg_type == 2300:  # 软急停
                if payload.get('status', False):
                    self.emergency_stop = True
                    self.CurrentStatus = "Error"
                    self.current_act_id = None
                    rospy.logwarn("[RCS] Soft emergency stop triggered!")

            elif msg_type == 2202:  # 暂停
                if self.CurrentStatus == "Busy":
                    self.CurrentStatus = "Paused"
                    self.pause_event.set()
                    rospy.loginfo("[RCS] Task paused")

            elif msg_type == 2203:  # 取消
                if self.CurrentStatus in ["Busy", "Paused"]:
                    self.cancel_flag = True
                    self.CurrentStatus = "Idle"
                    self.current_act_id = None
                    rospy.loginfo("[RCS] Task canceled")

            elif msg_type == 2201:  # 继续
                if self.CurrentStatus == "Paused":
                    self.CurrentStatus = "Busy"
                    self.pause_event.clear()
                    rospy.loginfo("[RCS] Task resumed")

            elif msg_type in [1024, 1013, 1007]:
                # 客户端上报，仅记录
                rospy.logdebug(f"[RCS] Report {msg_type}: {payload}")

            else:
                resp.update({"ret_code": -4, "err_msg": f"Unsupported type: {msg_type}"})

        return build_response(seq_num, msg_type, resp)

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
