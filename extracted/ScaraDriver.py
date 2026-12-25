#!/usr/bin/env python3
# coding:utf-8

import rospy

import sys
import socket
import threading
import config
import time
import os
import datetime
import inspect
import ctypes
import random
import traceback
import math
import queue
import json
import re
import ast
import serial as pyserial
import time
import threading
import serial

# ReadRobotState 轮询日志限流：状态不变时只在心跳间隔记一条，避免等待运动时刷屏
# （原实现每次轮询都记 send+recv，占整份现场日志约 52%）
LOG_STATE_HEARTBEAT = 30.0     # 秒；状态无变化时的心跳日志间隔
LOG_STATE_POLL_SKIP = True     # True=不记录轮询发出的 send 日志

# 20018 (command forbidden in this state) 瞬态保护：
# 前一条 WayPoint 刚发完、机械臂仍在运动时控制器会拒绝插入 WayPoint2，
# 等到位后原参数重发，最多 2 次；若等待期间出现真实报警/掉使能则不重试。
WP20018_RETRY_MAX = 2
WP20018_INPOS_TIMEOUT = 3.0

# ===== 逆解腕部翻转拦截（防止 J5 跳负支导致夹爪别劲撞停）=====
# 正常支 J5>0（实测 +21~+144），翻转支 J5<0（实测 -91~-133，J4≈-263、J6≈-62，夹爪取纱会撞停）。
# 检测到翻转解时，用等价正常支关节角 (J4+180, -J5, J6-180) 作初值重算一次 GetInverseKin；
# 重算仍翻转则按 IK_FLIP_FALLBACK 处理，绝不带着翻转姿态下探。
IK_AVOID_WRIST_FLIP = True
IK_FLIP_FALLBACK = 'fault'     # 'fault'=触发运动故障停机上报RCS；'allow'=仅记录日志放行
IK_FLIP_J5_MIN = 0.0           # 重算后的正常支判定阈值：J5 >= 此值才算正常支
IK_FLIP_TRIGGER_J5 = -10.0      # 原解触发翻转重算的死区阈值：仅 J5 < -10° 才触发（避免 J5≈-0.4° 触发 J4/J6 空转180°）
# 15:38 第1轴限位 10017 防护：原解 J5 < -120° 属大角度翻转，翻到正常支后 J5≈+130° 接近腕部限位，
# 后续 CP 直线下探/抬升易触发控制器轴限位违反(10017)。故大角度翻转直接按 fault 拦截，不做等价重算。
IK_FLIP_REJECT_J5 = -120.0      # 原解 J5 < 此值 → 直接拦截（不做翻转重算）

# 异常抬肩/背向逆解分支保护（防 17:54 由 J1=-97° 种子解出 J1=-90°、J2=+84.2° 越肩反够导致 10017）：
# 全天 1800 次逆解中，仅 17:54:43 那 1 条满足 J2>72° 或 |J1-atan2(y,x)|>95°，正常前向支零误伤。
IK_BRANCH_GUARD = True
IK_J2_MAX = 72.0               # J2（肩抬角）上限°；超过视为越肩/异常抬高
IK_J1_AZ_DIFF_MAX = 95.0       # J1 与目标方位角 atan2(y,x) 的最大允许偏差°；超过视为手臂背向目标
IK_NO_FLIP_NEAREST = True      # link['no_flip']=True（相机看纱）时：不强制 J5>0，而是在两等价腕部支中选离当前关节最近者

#机械臂通信收发类
class SCARAConnect(threading.Thread):
    # 轮询日志限流的类级默认值：子类/桩对象即使不调用 __init__ 也有这些属性
    _last_state_sig = None
    _last_state_log_t = 0.0

    def __init__(self,st_host,n_port):
        threading.Thread.__init__(self, name="SCARAConnect")
        self.lock = threading.Lock()
        self.st_host = st_host
        self.n_port = n_port
        # 发送接收数据队列
        self.rqueueGetPostion = queue.Queue()
        self.rqueueModifyOutput = queue.Queue()
        self.rqueueRewriteDataList = queue.Queue()
        self.rqueueSetSpeed = queue.Queue()
        self.rqueueStartButton = queue.Queue()
        self.rqueueStopButton = queue.Queue()
        self.rqueueActionStop = queue.Queue()
        self.rqueueModifyCounter = queue.Queue()

        self.squeue = queue.Queue()
        self.sck = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        # 发送线程
        self.sendthread = threading.Thread(target=self.Sender, name='SCARASender', daemon=True)
        self.state = threading.Condition()
        self.sendPaused = True
        self.rTimeErr = 0
        self.recvTag = 1
        self.rTime = 1
        self.connected = False          # 与控制器是否已建立连接（robot.py 启动前会等待）
        self.last_ik_fail = None        # 最近一次 GetInverseKin 失败信息 {'code','explain','target'}；成功后清空
        self.ik_fail_streak = 0         # 连续未拿到 OK 的次数（超时/异常保护）
        self.last_robot_fault = None    # 控制器报警信息 {'code','error','enable','stage':'ReadRobotState'}；正常时清空
        self.last_cmd_fail = None       # WayPoint/WayPoint2 明确拒绝信息 {'code','explain','cmd'}
        self._last_state_sig = None     # 上一次 ReadRobotState 状态签名；仅状态变化时记日志，避免轮询刷屏
        self._last_state_log_t = 0.0    # 上一次记录状态日志的时刻（状态不变时按 LOG_STATE_HEARTBEAT 间隔心跳）
    # 主线程，接收解析
    def run(self):
        # 启动发送线程
        self.sendthread.start()
        self.doConnect()
        while not rospy.is_shutdown():
            try:
                # wait recv
                data = self.sck.recv(1024)#接收数据
                if len(data) :
                    self.rTimeErr = 0
                    self.recvTag = 1
                    self.ParsePackage(data)
                    
            except OSError:
                traceback.print_exc()
                self.connected = False
                self.threadPause()
                time.sleep(2)
                config.log.logger.info('SCARA connect error, doing connect in 2s ....')
                self.sck = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                self.doConnect()
            except Exception as e:
                config.log.logger.info('other error occur:{}'.format(str(e)))
                traceback.print_exc()
                self.threadPause()
                time.sleep(4)
                if self.sck._closed:
                    self.sck = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                    self.doConnect()
                #if self.sck._closed:
                    

    # 重连
    def doConnect(self):
        while not rospy.is_shutdown():
            try:
                #self.sck.settimeout(10)
                self.sck.connect((self.st_host, self.n_port))
                self.connected = True
                self.threadResume()
                time.sleep(1)
                config.log.logger.info('connect to SCARA {}:{}'.format(self.st_host,self.n_port))
                break
            except ConnectionRefusedError:
                config.log.logger.info('SCARA refused or not started, reconnect to SCARA in 3s ...')
                time.sleep(3)

            except Exception as e:
                traceback.print_exc()
                config.log.logger.info('do connect error:{}'.format(str(e)))
                time.sleep(3)

    # 恢复线程运行
    def threadResume(self):
        with self.state:
            self.sendPaused = False
            self.state.notify()

    # 超时判断
    def TimeErr(self):
        if self.rTimeErr >= 30:
            self.threadPause()
            time.sleep(4)
            self.rTimeErr = 0
            self.sck = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.doConnect()

    # 接收数据解析
    def ParsePackage(self, data):
        self.rqueueRewriteDataList.put(data)

    """
        通用指令下发与应答解析（V6：失败回包带 ErrorExplanation）
        返回 (ok, code, explain)；其它报文忽略并继续等到超时。
    """
    def _cmd(self, msg, prefix, timeout=None):
        self.rqueueRewriteDataList.queue.clear()
        self.squeue.put(bytes(msg, encoding='utf8'))
        t0 = time.time()
        limit = self.rTime if timeout is None else timeout
        while time.time() - t0 < limit:
            try:
                remain = max(0.05, limit - (time.time() - t0))
                data = self.rqueueRewriteDataList.get(timeout=remain)
            except Exception as e:
                config.log.logger.info('modifyOutput error:{}'.format(str(e)))
                self.rTimeErr += 1
                return False, -1, ''
            text = data.decode('utf-8', 'ignore').strip().strip('\x00')
            config.log.logger.info('recv data:{}'.format(text))
            parts = [p.strip() for p in text.split(',') if p.strip() != '']
            if not parts or parts[0] != prefix:
                continue                      # 上一条指令的残留回包
            if len(parts) >= 2 and parts[1] == 'OK':
                self.last_cmd_fail = None
                return True, 0, ''
            if len(parts) >= 2 and parts[1] == 'Fail':
                code = -1
                explain = ''
                if len(parts) >= 3:
                    try:
                        code = int(parts[2])
                    except ValueError:
                        explain = parts[2]
                if len(parts) >= 4:
                    explain = parts[3]
                config.log.logger.info('{} fail: code={} explain={}'.format(prefix, code, explain))
                if code == 20018 or 'forbidden' in explain.lower():
                    # 控制器处于禁止指令状态（通常由前面的报警掉使能引起），记录给上层立即停机
                    self.last_cmd_fail = {'code': code, 'explain': explain, 'cmd': prefix, 'stage': 'WayPoint'}
                return False, code, explain
        return False, -1, 'timeout'

    # 读取控制器软件包版本（PackageVersion,OK,6.3.6.20240305,;）
    def packageVersion(self):
        self.rqueueRewriteDataList.queue.clear()
        self.squeue.put(bytes("PackageVersion,;", encoding='utf8'))
        try:
            data = self.rqueueRewriteDataList.get(timeout=self.rTime)
        except Exception as e:
            config.log.logger.info('rewriteDataList error:{}'.format(str(e)))
            self.rTimeErr += 1
            return "读取失败"
        text = data.decode('utf-8', 'ignore').strip()
        config.log.logger.info('recv data:{}'.format(text))
        parts = [p.strip() for p in text.split(',') if p.strip() != '']
        if len(parts) >= 3 and parts[1] == 'OK':
            return parts[2]
        return text

    # 读取当前机器人状态（V6 4.5.20，15 个字段）
    def readRobotStateEx(self):
        self.rqueueRewriteDataList.queue.clear()
        self.squeue.put(bytes("ReadRobotState,0,;", encoding='utf8'))
        try:
            data = self.rqueueRewriteDataList.get(timeout=self.rTime)
        except Exception as e:
            config.log.logger.info('rewriteDataList error:{}'.format(str(e)))
            self.rTimeErr += 1
            return None
        text = data.decode('utf-8', 'ignore').strip()
        parts = [p.strip() for p in text.split(',') if p.strip() != '']
        # ReadRobotState,OK,moving,enable,error,errcode,axis,break,pause,emg,safe,electrify,box,blend,inpos,
        if len(parts) < 15 or parts[1] != 'OK':
            config.log.logger.info('recv data:{}'.format(text))
            return None
        try:
            st = {'moving': int(parts[2]), 'enable': int(parts[3]),
                  'error': int(parts[4]), 'errcode': int(parts[5]),
                  'blend': int(parts[13]), 'inpos': int(parts[14])}
        except ValueError:
            config.log.logger.info('recv data:{}'.format(text))
            return None
        # 日志限流：状态签名变化、或到达心跳间隔时才记录，异常态（error/enable）每次都记
        sig = (st['moving'], st['blend'], st['inpos'], st['error'], st['errcode'], st['enable'])
        now = time.time()
        _prev_sig = getattr(self, '_last_state_sig', None)
        _prev_t = getattr(self, '_last_state_log_t', 0.0)
        if sig != _prev_sig or (now - _prev_t) >= LOG_STATE_HEARTBEAT \
                or st['error'] != 0 or st['enable'] == 0:
            config.log.logger.info('recv data:{}'.format(text))
            self._last_state_sig = sig
            self._last_state_log_t = now
        return st
        
    # 发送线程
    def Sender(self):
        while not rospy.is_shutdown():
            self.TimeErr()
            # wait for resume

            with self.state:
                if self.sendPaused:
                    self.state.wait()
            try:
                msg = self.squeue.get()
                # 轮询类指令（ReadRobotState/ReadActPos）不逐条记 send，避免等待运动时刷屏
                _skip_send_log = LOG_STATE_POLL_SKIP and (
                    msg.startswith(b'ReadRobotState') or msg.startswith(b'ReadActPos'))
                if not _skip_send_log:
                    config.log.logger.info("send:{}".format(msg))
                self.sck.send(msg)#发送数据
                # 限流               
                time.sleep(0.1)   
                self.recvTag = 0    
            except OSError:
                traceback.print_exc()
                self.threadPause()
            except Exception as e:
                config.log.logger.info('other error occur:{}'.format(str(e)))
                traceback.print_exc()
                self.threadPause()

    # 挂起线程
    def threadPause(self):
        with self.state:
            self.sendPaused = True
            
    #获取当前坐标和计数器信息
    def GetPostion(self):
         #
        msg = "ReadActPos,0,;"
        self.rqueueRewriteDataList.queue.clear()
        self.squeue.put(bytes(msg, encoding='utf8'))
         
        while True:
            try:
                data = self.rqueueRewriteDataList.get(timeout=self.rTime)
                if b"ReadActPos,OK," in data :
                    data = data.decode('utf-8')
                    a = data.split(',')
                    b = a[2:8]
                    c = [float(num) for num in b]
                    config.currentaxle = (c)
                    config.currentPos = ([float(num) for num in a[8:14]])
                    config.log.logger.info('recv data:{}'.format(data))
                    return True
                else:
                    config.log.logger.info('recv data:{}'.format(data))
                    return False
            except Exception as e:
                config.log.logger.info('rewriteDataListStr error:{}'.format(str(e)))
                self.rTimeErr += 1
                break
        return False

    #打开夹爪 
    def WriteHoldingRegistersg(self):
        #
        msg = "WriteHoldingRegisters,0,9,16,1000,1,1035,;"
        self.rqueueRewriteDataList.queue.clear()
        self.squeue.put(bytes(msg, encoding='utf8'))
        while True:
            try:
                # wait Response config.r_time
                data = self.rqueueRewriteDataList.get(timeout=self.rTime)
               # if data==b"WriteHoldingRegisters,OK,;" :
                config.log.logger.info('recv data:{}'.format(data))
                time.sleep(0.2)
                return True
               # else:
               #     config.log.logger.info('recv data:{}'.format(data))
                #    return False
            except Exception as e:
                config.log.logger.info('setSpeed error:{}'.format(str(e)))
                self.rTimeErr += 1
                break
            # 检查内容
            #
        return False

#使能（命令返回 OK 只代表已接受，必须轮询 ReadRobotState 确认 enable=1，否则重试）
    def GrpEnable(self):
        for _ in range(3):
            if self.readEnableState() == 1:
                return True
            ok, code, explain = self._cmd("GrpEnable,0,;", "GrpEnable")
            if not ok and code != 20018:
                config.log.logger.info('GrpEnable 失败 code={} {}'.format(code, explain))
            for _ in range(20):            # 最多等 2s 确认使能生效
                time.sleep(0.1)
                if self.readEnableState() == 1:
                    return True
            config.log.logger.info('GrpEnable 后使能未生效，重试')
        return False

    #读取使能状态：0 未使能 / 1 已使能，失败返回 None
    def readEnableState(self):
        st = self.readRobotStateEx()
        if not st:
            return None
        return st['enable']

    #使能（旧实现，保留兼容）
    def GrpEnable1(self):
        ok, code, explain = self._cmd("GrpEnable,0,;", "GrpEnable")
        return ok or code == 20018

#去使能
    def GrpDisable(self):
        ok, code, explain = self._cmd("GrpDisable,0,;", "GrpDisable")
        if ok:
            time.sleep(0.3)                # 给状态机切换留时间，避免紧接的 GrpEnable 无效
        return ok

#设置最高速度（V6 4.5.6 范围 0~2000，超范围会返回 20006；失败不阻断流程）
    def velocity(self):
        vel = getattr(config, 'linearMaxVel', 2000)
        try:
            vel = min(2000.0, max(0.0, float(vel)))
        except (TypeError, ValueError):
            vel = 2000.0
        ok, code, explain = self._cmd("SetLinearMaxVel,0,%s,;" % vel, "SetLinearMaxVel")
        if not ok:
            config.log.logger.info('SetLinearMaxVel(%s) 失败 code=%s %s，改用 2000 重试' % (vel, code, explain))
            ok, code, explain = self._cmd("SetLinearMaxVel,0,2000,;", "SetLinearMaxVel")
        if not ok:
            # 不阻断动作链（typeID 17 只有返回 True 才会继续），只记录
            config.log.logger.info('SetLinearMaxVel 最终失败 code=%s %s，继续执行' % (code, explain))
        return True

        #设置速度比（失败不阻断）
    def velocity1(self):
        msg = "SetOverride,0,%s,;" % getattr(config, 'override', 0.3)
        ok, code, explain = self._cmd(msg, "SetOverride")
        if not ok:
            config.log.logger.info('SetOverride 失败 code=%s %s，继续执行' % (code, explain))
        return True
        
#运动状态（V6：moving=0 且 blendingDone=1 视为路点运动结束；inPos 部分固件空闲时为 0，仅做记录）
    def ReadRobotState1(self):
        st = self.readRobotStateEx()
        if not st:
            # 字段不足时退回旧判定
            return self.ReadRobotState1Legacy()
        if st['error'] != 0 or st['enable'] == 0:
            # 控制器已报警/掉使能（如 errcode=10017）：不再把 moving=0 blend=1 当到位，立即记录故障停机
            self.last_robot_fault = {'code': st['errcode'], 'error': st['error'],
                                     'enable': st['enable'], 'stage': 'ReadRobotState'}
            config.log.logger.info('!!! 控制器报警: error={} errcode={} enable={} -> 停止后续指令'.format(
                st['error'], st['errcode'], st['enable']))
            return False
        self.last_robot_fault = None
        if st['moving'] == 0 and st['blend'] == 1:
            if st['inpos'] != 1:
                config.log.logger.info('ReadRobotState1: moving=0 blend=1 inpos=0（按到位处理）')
            return True
        return False

    #旧判定（仅字段解析失败时兜底）
    def ReadRobotState1Legacy(self):
        #
        msg = "ReadRobotState,0,;" 
        self.rqueueRewriteDataList.queue.clear()
        self.squeue.put(bytes(msg, encoding='utf8'))

        while True:
            try:
                # wait Response config.r_time
                data = self.rqueueRewriteDataList.get(timeout=self.rTime)
                if b"ReadRobotState,OK,0,1,0," in data:
                    self.last_robot_fault = None
                    if getattr(self, '_last_state_sig', None) != 'legacy_ok':
                        config.log.logger.info('recv data:{}'.format(data))
                        self._last_state_sig = 'legacy_ok'
                    return True
                else:
                    if b"ReadRobotState,OK," in data:
                        parts = [x.strip() for x in data.decode('utf-8','ignore').split(',')]
                        if len(parts) >= 6 and (parts[3] != '1' or parts[4] != '0'):
                            try:
                                code = int(parts[5])
                            except ValueError:
                                code = -1
                            self.last_robot_fault = {'code': code, 'error': parts[4],
                                                     'enable': parts[3], 'stage': 'ReadRobotState'}
                            config.log.logger.info('!!! 控制器报警(Legacy): error={} errcode={} enable={}'.format(
                                parts[4], code, parts[3]))
                    config.log.logger.info('recv data:{}'.format(data))
                    return False
            except Exception as e:
                config.log.logger.info('rewriteDataList error:{}'.format(str(e)))
                self.rTimeErr += 1
                break
            # 检查内容
            #
            config.log.logger.info('recv data:{}'.format(data))
            return True
        return False
   
    def yshi1(self,link):
        print(link)
        a = int(link['pos']) 
    
        time.sleep(a)
        config.log.logger.info('1S')
        return True
        
    #前往位置（直线，V6 4.10.5：24 字段，末位 strCmdID 留空）
    def WayPointEx1(self,link):
        speed = link.get('speed', getattr(config, 'lineSpeed', 1000))
        acc = link.get('acc', getattr(config, 'lineAcc', 2500))
        radius = link.get('radius', getattr(config, 'radius', 50))
        try:
            speed = min(float(speed), float(getattr(config, 'linearMaxVel', 2000)))
        except (TypeError, ValueError):
            pass

        def build(v):
            return ("WayPoint,0," + str(link['pos']) + ",0,0,90,0,90,0,TCP,Base,"
                    + "%s,%s,%s,1,0,0,0,0,0,;" % (v, acc, radius))

        return self._waypoint_speed_fallback(build, speed, 'linearMaxVel', 20.0)
        
    #前往位置(关节，V6 4.10.5：24 字段，末位 strCmdID 留空)
    def WayPointEx2(self,link):
        speed = link.get('speed', getattr(config, 'jointSpeed', 80))
        acc = link.get('acc', getattr(config, 'jointAcc', 360))
        radius = link.get('radius', getattr(config, 'radius', 50))
        try:
            speed = min(float(speed), float(getattr(config, 'jointSpeedMax', 180)))
        except (TypeError, ValueError):
            pass

        def build(v):
            return ("WayPoint,0,0,0,0,0,0,0," + str(link['pos']) + ",TCP,Base,"
                    + "%s,%s,%s,0,1,0,0,0,0,;" % (v, acc, radius))

        return self._waypoint_speed_fallback(build, speed, 'jointSpeedMax', 5.0)

    """
        速度超限自动降速：控制器返回 40082 out of max velocity limit 时，
        按 0.7 比例逐级下调重试，并把最终可用值记到 config.<limit_key>。
    """
    def _wait_inpos_for_20018(self, prefix, attempt):
        """20018 瞬态保护：轮询等待到位（最多 WP20018_INPOS_TIMEOUT 秒）。
        到位则清 last_cmd_fail 允许原参数重发；若期间出现控制器报警/掉使能
        （ReadRobotState1 会置 last_robot_fault）或等待超时，返回 False 按故障上报。"""
        deadline = time.time() + WP20018_INPOS_TIMEOUT
        while time.time() < deadline:
            if getattr(self, 'last_robot_fault', None) is not None:
                config.log.logger.info('%s 20018 等待期间已检测到控制器报警，不重试' % prefix)
                return False
            try:
                if self.ReadRobotState1():
                    if getattr(self, 'last_robot_fault', None) is not None:
                        return False
                    self.last_cmd_fail = None
                    config.log.logger.info('%s 20018 瞬态重试: 已确认到位，原参数重发(第%d次)' % (prefix, attempt))
                    return True
            except Exception as e:
                config.log.logger.info('%s 20018 等待到位异常: %s' % (prefix, str(e)))
                return False
            time.sleep(0.1)
        config.log.logger.info('%s 20018 等待到位超时(%.1fs)，按故障上报' % (prefix, WP20018_INPOS_TIMEOUT))
        return False

    def _waypoint_speed_fallback(self, build, speed, limit_key, floor, prefix="WayPoint"):
        cand = float(speed)
        transient_20018 = 0
        for _ in range(7):
            ok, code, explain = self._cmd(build(cand), prefix)
            if ok:
                if cand < float(speed):
                    config.log.logger.info('速度 %.1f 超限，实测可用 %.1f，并记为 %s'
                                           % (speed, cand, limit_key))
                    try:
                        setattr(config, limit_key, cand)
                    except Exception:
                        pass
                return True
            # 仅 WayPoint2（关节插补插入）受前一条 WayPoint 未到位影响；
            # WayPoint(WayPointEx1) 遇 20018 保持原有“立即停机上报故障”语义
            if code == 20018 and prefix == "WayPoint2" and transient_20018 < WP20018_RETRY_MAX:
                transient_20018 += 1
                if self._wait_inpos_for_20018(prefix, transient_20018):
                    continue
                return False
            if code == 40082 and cand > floor:
                cand = max(floor, round(cand * 0.7, 1))
                config.log.logger.info('WayPoint 40082，速度降到 %.1f 重试' % cand)
                continue
            return False
        return False
        
    @staticmethod
    def _ik_norm_angle(a):
        """把等价正常支关节角归一到控制器常用范围 (-360, 0]"""
        while a > 0:
            a -= 360.0
        while a <= -360.0:
            a += 360.0
        return a

    def _ik_query_once(self, pos, seed):
        """发一次 GetInverseKin 并等一条回包，返回 (ok, joints, raw_text)"""
        msg = "GetInverseKin,0," + str(pos) + "," + ', '.join(map(str, seed)) + ",0,0,0,0,0,0,0,0,0,0,0,0,;"
        self.rqueueRewriteDataList.queue.clear()
        self.squeue.put(bytes(msg, encoding='utf8'))
        try:
            data = self.rqueueRewriteDataList.get(timeout=self.rTime)
        except Exception as e:
            return None, None, 'timeout: ' + str(e)
        text = data.decode('utf-8', 'ignore')
        if b"GetInverseKin,OK," in data:
            a = text.split(',')
            return True, [float(num) for num in a[2:-1]], text
        return False, None, text

    @staticmethod
    def _ik_branch_reason(pos_str, c):
        """判断关节解是否属于“越肩抬高/背向”畸形分支；正常返回 ''，异常返回原因字符串。"""
        if c is None or len(c) < 6:
            return '关节数不足'
        if not IK_BRANCH_GUARD:
            return ''
        try:
            ps = str(pos_str).split(',')
            x, y = float(ps[0]), float(ps[1])
        except Exception:
            return ''
        az = math.degrees(math.atan2(y, x))
        da = abs((c[0] - az + 180.0) % 360.0 - 180.0)
        if c[1] > IK_J2_MAX:
            return 'J2={:.1f}°>{:.1f}°(抬肩过高)'.format(c[1], IK_J2_MAX)
        if da > IK_J1_AZ_DIFF_MAX:
            return 'J1={:.1f}°偏离目标方位{:.1f}°达{:.1f}°(背向目标)'.format(c[0], az, da)
        return ''

    @staticmethod
    def _ik_forward_seed(pos_str):
        """正常前向支种子：J1 指向目标方位 atan2(y,x)，其余取全天正常支中位附近值。"""
        try:
            ps = str(pos_str).split(',')
            az = math.degrees(math.atan2(float(ps[1]), float(ps[0])))
        except Exception:
            az = 90.0
        return [round(az, 2), 15.0, 105.0, -90.0, 45.0, -90.0]

    @staticmethod
    def _ik_wrap_near_angles(c, seed):
        """把腕部关节角环绕到离 seed 最近的 360° 整数倍位置（避免 0° 线性插补到 -266° 转整圈）。"""
        out = list(c)
        for j in (3, 4, 5):
            ref = seed[j] if j < len(seed) else 0.0
            out[j] = c[j] + 360.0 * round((ref - c[j]) / 360.0)
        return out

    #连贯动作的世界转关节
    def WayPointEx3(self,link):
        # 逆解保护(A)：明确 Fail 时立刻记录 last_ik_fail；超时/异常/其它回包连续 3 次也记录，避免上层无限重试
        config.poss_gj = ""
        self.last_ik_fail = None
        msg ="GetInverseKin,0,"
        msg += str(link['pos'])
        msg += ","
        try:
            _rs = link['pos1']
            _orig_seed = [float(x) for x in (_rs.split(',') if isinstance(_rs, str) else _rs) if str(x).strip() != '']
        except Exception:
            _orig_seed = []   # 种子格式异常时置空，no_flip 分支会自动跳过比较
        msg +=', '.join(map(str, link['pos1']))
        msg += ",0,0,0,0,0,0,0,0,0,0,0,0,;"
        self.rqueueRewriteDataList.queue.clear()
        self.squeue.put(bytes(msg, encoding='utf8'))
        while True:
            try:
                data = self.rqueueRewriteDataList.get(timeout=self.rTime)
                if b"GetInverseKin,OK," in data :
                    data = data.decode('utf-8')                        
                    a = data.split(',')
                    b = a[2:-1]
                    c = [float(num) for num in b]
                    config.log.logger.info('recv data:{}'.format(data))
                    # 异常抬肩/背向分支保护：若当前种子收敛到越肩/背向畸形分支，用“目标方位初值”重算一次；仍异常则不动作报故障
                    _br_bad = self._ik_branch_reason(link['pos'], c)
                    if _br_bad:
                        _fseed = self._ik_forward_seed(link['pos'])
                        _okb, _cb, _rawb = self._ik_query_once(link['pos'], _fseed)
                        _bad2 = self._ik_branch_reason(link['pos'], _cb) if _okb else '重算未返回OK'
                        config.log.logger.info('逆解异常分支重算: 原解={} 原因={} 初值={} -> {}'.format(
                            [round(x, 1) for x in c], _br_bad, _fseed, _rawb.strip()[:150]))
                        if _okb and not _bad2:
                            config.log.logger.info('!!! 异常逆解分支已纠正(方位重算): J2 {:.1f}->{:.1f}, J1 {:.1f}->{:.1f}'.format(
                                c[1], _cb[1], c[0], _cb[0]))
                            c = _cb
                        else:
                            msgf = '逆解落入异常抬肩/背向分支且方位重算失败({}): target={} 原解={}'.format(
                                _br_bad, link['pos'], [round(x, 1) for x in c])
                            config.log.logger.info('!!! ' + msgf)
                            self.last_ik_fail = {'code': 20031, 'explain': msgf, 'target': str(link['pos'])}
                            return False
                    # 相机看纱专用：不强制 J5>0，在“原解”与“等价翻腕支”里选离当前关节转动量最小者，杜绝腕部空转 180°~266°
                    if link.get('no_flip') and IK_NO_FLIP_NEAREST and len(c) >= 6 and len(_orig_seed) >= 6:
                        _c1 = self._ik_wrap_near_angles(c, _orig_seed)
                        _s2 = [c[0], c[1], c[2], self._ik_norm_angle(c[3] + 180.0), -c[4], self._ik_norm_angle(c[5] - 180.0)]
                        _ok2n, _c2n, _rawn = self._ik_query_once(link['pos'], _s2)
                        _cost1 = sum(abs(_c1[j] - _orig_seed[j]) for j in range(6))
                        _pick = _c1
                        if _ok2n and _c2n is not None and len(_c2n) >= 6 and not self._ik_branch_reason(link['pos'], _c2n):
                            _c2w = self._ik_wrap_near_angles(_c2n, _orig_seed)
                            _cost2 = sum(abs(_c2w[j] - _orig_seed[j]) for j in range(6))
                            if _cost2 < _cost1:
                                _pick = _c2w
                        else:
                            _cost2 = -1.0
                        config.log.logger.info('no_flip 最近腕部支选择: 原解J4/J5/J6={} cost1={:.1f} 等价支cost={} -> 选 J4/J5/J6={}'.format(
                            [round(c[3], 1), round(c[4], 1), round(c[5], 1)], _cost1,
                            ('%.1f' % _cost2) if _cost2 >= 0 else 'N/A',
                            [round(_pick[3], 1), round(_pick[4], 1), round(_pick[5], 1)]))
                        c = _pick
                    # 腕部翻转拦截：J5<0 时用等价正常支关节初值重算一次，正常支零改动（no_flip 看纱链接跳过）
                    if (not link.get('no_flip')) and IK_AVOID_WRIST_FLIP and len(c) >= 6 and c[4] < IK_FLIP_TRIGGER_J5:
                        # 大角度翻转直接拦截，不翻到接近限位的正常支（防 10017 轴限位违反）
                        if c[4] < IK_FLIP_REJECT_J5:
                            msgf = '大角度腕部翻转直接拦截: target={} 原解J5={:.1f}° (<{:.1f}°)，翻到正常支会接近轴限位触发10017'.format(
                                link['pos'], c[4], IK_FLIP_REJECT_J5)
                            config.log.logger.info('!!! ' + msgf)
                            if IK_FLIP_FALLBACK == 'fault':
                                self.last_ik_fail = {'code': 20031, 'explain': msgf, 'target': str(link['pos'])}
                                return False
                        normal_seed = [c[0], c[1], c[2],
                                       self._ik_norm_angle(c[3] + 180.0), -c[4], self._ik_norm_angle(c[5] - 180.0)]
                        ok2, c2, raw2 = self._ik_query_once(link['pos'], normal_seed)
                        config.log.logger.info('腕部翻转初值重算: target={} 原解J5={:.1f} 正常支初值={} -> {}'.format(
                            link['pos'], c[4], [round(x, 2) for x in normal_seed], raw2.strip()[:180]))
                        if ok2 and len(c2) >= 6 and c2[4] >= IK_FLIP_J5_MIN:
                            config.log.logger.info('!!! 腕部翻转已纠正: target={} J5 {:.1f} -> {:.1f} (正常支，继续使用原轨迹)'.format(
                                link['pos'], c[4], c2[4]))
                            c = c2
                        else:
                            msgf = '腕部翻转且正常支重算失败: target={} 原解J5={:.1f} 重算={}'.format(
                                link['pos'], c[4], raw2.strip()[:120])
                            config.log.logger.info('!!! ' + msgf)
                            if IK_FLIP_FALLBACK == 'fault':
                                self.last_ik_fail = {'code': 20031, 'explain': msgf, 'target': str(link['pos'])}
                                return False
                    # 最终兜底：确保下发 WayPoint2 前解不在异常抬肩/背向分支
                    _br_bad_final = self._ik_branch_reason(link['pos'], c)
                    if _br_bad_final:
                        msgf = '逆解异常分支保护拦截(翻转后仍异常: {}): target={} 关节={}'.format(
                            _br_bad_final, link['pos'], [round(x, 1) for x in c])
                        config.log.logger.info('!!! ' + msgf)
                        self.last_ik_fail = {'code': 20031, 'explain': msgf, 'target': str(link['pos'])}
                        return False
                    link['pos1'] = c
                    config.currentaxle = c
                    config.poss_gj = ','.join(str(x) for x in c)
                    self.ik_fail_streak = 0
                    return True
                if b"GetInverseKin,Fail" in data:
                    text = data.decode('utf-8', 'ignore').strip().strip('\x00')
                    parts = [p.strip() for p in text.split(',') if p.strip() != '']
                    code = -1
                    explain = ''
                    if len(parts) >= 3:
                        try:
                            code = int(parts[2])
                        except ValueError:
                            explain = parts[2]
                    if len(parts) >= 4:
                        explain = parts[3]
                    self.last_ik_fail = {'code': code, 'explain': explain, 'target': str(link['pos'])}
                    config.log.logger.info('GetInverseKin 逆解失败: code={} explain={} target={}'.format(code, explain, link['pos']))
                    return False
                config.log.logger.info('recv data:{}'.format(data))
                self.ik_fail_streak += 1
                if self.ik_fail_streak >= 3:
                    self.last_ik_fail = {'code': -1, 'explain': '连续3次未收到 GetInverseKin,OK', 'target': str(link['pos'])}
                return False
            except Exception as e:
                config.log.logger.info('rewriteDataListStr error:{}'.format(str(e)))
                self.ik_fail_streak += 1
                if self.ik_fail_streak >= 3:
                    self.last_ik_fail = {'code': -1, 'explain': 'GetInverseKin 超时/异常: ' + str(e), 'target': str(link['pos'])}
                break
        return False
        
    #前往位置（WayPoint2，V6 4.10.6：含 6 个辅助点位 + strCmdID）
    def WayPointEx4(self,link):
        speed = link.get('speed', getattr(config, 'jointSpeed', 80))
        acc = link.get('acc', getattr(config, 'jointAcc', 360))
        radius = link.get('radius', getattr(config, 'radius', 50))
        try:
            speed = min(float(speed), float(getattr(config, 'jointSpeedMax', 180)))
        except (TypeError, ValueError):
            pass

        def build(v):
            return ("WayPoint2,0,0,0,0,0,0,0," + str(link['pos']) + ",TCP,Base,"
                    + "%s,%s,%s,0,1,0,0,0,0,0,0,0,0,0,0,;" % (v, acc, radius))

        return self._waypoint_speed_fallback(build, speed, 'jointSpeedMax', 5.0, prefix="WayPoint2")

#坐标计算
    def WayPointEx30(self,link):
        #
        config.poss_zb = []
        for i in range(0,len(link['pos'])):

            msg ="GetInverseKin,0,"
            msg +=', '.join(ast.literal_eval(str(link['pos'][i])))
            msg += ","
            msg +=', '.join(map(str, link['pos1']))
            msg += ",0,0,0,0,0,0,0,0,0,0,0,0,;"
            
            self.rqueueRewriteDataList.queue.clear()
            self.squeue.put(bytes(msg, encoding='utf8'))

            while True:
                try:
                    data = self.rqueueRewriteDataList.get(timeout=self.rTime)
                    if b"GetInverseKin,OK," in data :
                        data = data.decode('utf-8')
                        a = data.split(',')
                        b = a[2:-1]
                        c = [float(num) for num in b]
                        link['pos1'] = c
                        config.poss_zb.append(c)
                        config.currentaxle = c
                        config.log.logger.info('recv data:{}'.format(data))
                        break
                    else:
                        config.log.logger.info('recv data:{}'.format(data))
                        return False
                except Exception as e:
                    config.log.logger.info('rewriteDataListStr error:{}'.format(str(e)))
                    self.rTimeErr += 1
                    break
            # 检查内容
            #
            #return True
        return True
    
# ==================== 轨迹指令（V6 新指令集，HR6.3.3+） ====================
# 新：InitPath -> PushPathPoints -> EndPushPathPoints -> ReadPathState -> MovePathJ
# 旧：StartPushMovePath -> PushMovePaths -> EndPushMovePath -> ReadMovePathState -> MovePath
# 由 config.useNewPath 切换；轨迹名必须 drag_ 开头（V6 要求）

    def _pathName(self, link):
        name = link.get('name') or 'drag_1'
        if not name.startswith('drag_'):
            name = 'drag_' + name
        return name

#初始化轨迹（typeID 8）
    def WayPointEx31(self,link):
        name = self._pathName(link)
        if getattr(config, 'useNewPath', True):
            ratio = link.get('ratio', getattr(config, 'pathSpeedRatio', 1.0))
            radius = link.get('radius', getattr(config, 'pathRadius', 50))
            msg = "InitPath,0,0,%s,%s,%s,;" % (name, ratio, radius)
            ok, code, explain = self._cmd(msg, "InitPath")
            if ok:
                return True
            # 旧固件（< HR6.3.3）不认识 InitPath，自动降级为旧指令集
            config.log.logger.info('InitPath 失败 code={} {}，固件过低，自动切换旧轨迹指令'.format(code, explain))
            config.useNewPath = False
        return self.WayPointEx31Legacy(name, link)

    def WayPointEx31Legacy(self,name,link):
        ratio = link.get('ratio', getattr(config, 'pathSpeedRatio', 1.0))
        radius = link.get('radius', getattr(config, 'pathRadius', 50))
        msg ="StartPushMovePath,0,%s,%s,%s,;" % (name, ratio, radius)
        ok, code, explain = self._cmd(msg, "StartPushMovePath")
        return ok

# 下发坐标（typeID 9）
    def WayPointEx32(self,link):
        name = self._pathName(link)
        if getattr(config, 'useNewPath', True):
            vals = [",".join(str(v) for v in list(p)[:6]) for p in link['pos']]
            msg = "PushPathPoints,0,%s,%s,;" % (name, ",".join(vals))
            ok, code, explain = self._cmd(msg, "PushPathPoints")
            return ok
        return self.WayPointEx32Legacy(name, link)

    def WayPointEx32Legacy(self,name,link):
        msg ="PushMovePaths,0,%s,0," % name
        msg += str(len(link['pos']))
        msg += ","
        msg += str(', '.join([', '.join(map(str, sublist)) for sublist in link['pos']]))
        msg += ",;"
        ok, code, explain = self._cmd(msg, "PushMovePaths")
        return ok

# 开始计算（typeID 10）
    def WayPointEx33(self,link=None):
        name = self._pathName(link or {})
        if getattr(config, 'useNewPath', True):
            ok, code, explain = self._cmd("EndPushPathPoints,0,%s,;" % name, "EndPushPathPoints")
            return ok
        ok, code, explain = self._cmd("EndPushMovePath,0,%s,;" % name, "EndPushMovePath")
        return ok

# 是否完成计算（typeID 11）：stateJ=3 才算完成；状态停在 4 超过 2s 时放行让 MovePath(J) 试一次
    def WayPointEx34(self,link=None):
        name = self._pathName(link or {})
        st = self.readPathState(name)
        if st == 3:
            self._st4_time = None
            return True
        if st == 4:
            # 旧固件（< HR6.3.3）结束示教后不再自动进入 2/3，只能放行后由启动指令返回真实错误
            now = time.time()
            if getattr(self, '_st4_time', None) is None:
                self._st4_time = now
            elif now - self._st4_time > 2.0:
                self._st4_time = None
                config.log.logger.info('path {} 状态停在4(示教完)，尝试直接启动轨迹'.format(name))
                return True
            return False
        self._st4_time = None
        return False

    # 读取轨迹状态：新固件 stateJ/errJ；旧固件退回 ReadMovePathState
    def readPathState(self,name='drag_1'):
        if not name.startswith('drag_'):
            name = 'drag_' + name
        use_new = getattr(config, 'useNewPath', True)
        if use_new:
            self.rqueueRewriteDataList.queue.clear()
            self.squeue.put(bytes("ReadPathState,0,%s,;" % name, encoding='utf8'))
            try:
                data = self.rqueueRewriteDataList.get(timeout=self.rTime)
            except Exception as e:
                config.log.logger.info('rewriteDataList error:{}'.format(str(e)))
                self.rTimeErr += 1
                return -1
            text = data.decode('utf-8', 'ignore').strip()
            config.log.logger.info('recv data:{}'.format(text))
            parts = [p.strip() for p in text.split(',') if p.strip() != '']
            # ReadPathState,OK,nStateJ,nErrorCodeJ,nStateL,nErrorCodeL,
            if len(parts) < 3 or parts[1] != 'OK':
                return -1
            try:
                sj = int(parts[2])
            except ValueError:
                return -1
            if sj == 5 and len(parts) >= 4:
                config.log.logger.info('轨迹计算错误 stateJ=5 ErrorCodeJ={}'.format(parts[3]))
            return sj
        # 旧固件
        self.rqueueRewriteDataList.queue.clear()
        self.squeue.put(bytes("ReadMovePathState,0,%s,;" % name, encoding='utf8'))
        try:
            data = self.rqueueRewriteDataList.get(timeout=self.rTime)
        except Exception as e:
            config.log.logger.info('rewriteDataList error:{}'.format(str(e)))
            self.rTimeErr += 1
            return -1
        text = data.decode('utf-8', 'ignore').strip()
        config.log.logger.info('recv data:{}'.format(text))
        parts = [p.strip() for p in text.split(',') if p.strip() != '']
        if len(parts) < 3 or parts[1] != 'OK':
            return -1
        try:
            return int(parts[2])
        except ValueError:
            return -1

    # 等待轨迹计算完成（stateJ=3），状态变化写日志
    def waitPathReady(self,name,timeout=60.0):
        t0 = time.time()
        last = None
        while time.time() - t0 < timeout:
            st = self.readPathState(name)
            if st != last:
                config.log.logger.info('path {} state={}'.format(name, st))
                last = st
            if st == 3:
                return True
            if st == 5:
                return False
            time.sleep(0.05)
        return False

# 启动轨迹（typeID 12）
    def WayPointEx35(self,link=None):
        name = self._pathName(link or {})
        if getattr(config, 'useNewPath', True):
            ok, code, explain = self._cmd("MovePathJ,0,%s,;" % name, "MovePathJ")
            return ok
        ok, code, explain = self._cmd("MovePath,0,%s,;" % name, "MovePath")
        return ok

