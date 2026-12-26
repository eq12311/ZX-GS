#!/usr/bin/env python3
# coding:utf-8
import rospy

import Sdatabase
import config
import copy
from sys import byteorder
import numpy as np
import math
from _socket import *
from threading import Thread ,Timer
import datetime
import time
import Tmodule
import threading
import os
from ScaraDriver import *
from SetLink import *
from calculation import calculation
from barcode import DataMatrix

# ===== 载台固定放置位（最终下发的法兰目标坐标 + 固定姿态，不再经视觉/夹爪标定换算）=====
# 依据：放置区 X[-380, 350]、Y[-930, -90]（84cm x 73cm），纱锭直径约 180mm
#       要求纱锭与边界间隙>=20mm、锭与锭间隙>=20mm -> 圆心到边界>=110mm、圆心间距>=200mm
# 纱锭落点排布：4 行 x 3 列，X 列 -215/-15/185（列距 200），Y 行 -810/-610/-410/-210（行距 200）
#       到边界最小余量：X 侧 165mm、Y 侧 120mm，均满足 20mm 间隙要求
# 法兰坐标 = 纱锭落点 - R(u,v,w)·clamp_T1，y_neg 组 clamp_T1=[139.199, -5.0, 144.164]
#       w=-90  : 法兰 = (x+5.0,   y+144.164, z+139.199)
#       w=0    : 法兰 = (x-144.164, y+5.0,   z+139.199)
#       w=-180 : 法兰 = (x+144.164, y-5.0,   z+139.199)
# 顺序：先放靠内 2 行（原 7~12），再放靠外 2 行（原 1~6）
# 说明：
#   原 1~6（w=-90）实测正确，数值保持不变；
#   原 7~12 原值是按 w=-90 的放置逻辑给的，与 w=0/-180 姿态不适配，已按同一纱锭落点换算：
#       w=0    : 法兰 = 原值 + offset(-90) - offset(0)    = (x-149.164, y-139.164, z)
#       w=-180 : 法兰 = 原值 + offset(-90) - offset(-180) = (x+139.164, y-149.164, z)
#       （offset(w) = R(u,v,w)·clamp_T1，y_neg 组 clamp_T1=[139.199,-5.0,144.164]）
# 格式：(x, y, z, u, v, w)
PLACE_FIXED = [
    (-240.00, -820.00, 145, 0.0, 90.0,  -90.0),   # 1  原1   w=-90
    ( -15.00, -820.00, 130.0, 0.0, 90.0,  -90.0),   # 2  原2   w=-90
    ( 210.00, -820.00, 130.0, 0.0, 90.0,  -90.0),   # 3  原3   w=-90
    (-240.00, -620.00, 145, 0.0, 90.0,  -90.0),   # 4  原4   w=-90
    ( -15.00, -620.00, 130.0, 0.0, 90.0,  -90.0),   # 5  原5   w=-90
    ( 210.00, -620.00, 130.0, 0.0, 90.0,  -90.0),   # 6  原6   w=-90
    (-394.16, -579.16, 145, 0.0, 90.0,    0.0),   # 7  原7   w=0
    (-164.16, -579.16, 130.0, 0.0, 90.0,    0.0),   # 8  原8   w=0
    ( 354.16, -579.16, 130.0, 0.0, 90.0, -180.0),   # 9  原9   w=-180
    (-394.16, -369.16, 145, 0.0, 90.0,    0.0),   # 10 原10  w=0
    ( 139.16, -379.16, 130.0, 0.0, 90.0, -180.0),   # 11 原11  w=-180
    ( 369.16, -369.16, 130.0, 0.0, 90.0, -180.0),   # 12 原12  w=-180
]
# PLACE_FIXED = [
#     (-364.16, -549.16, 139.55, 0.0, 90.0,    0.0),   # 1  原7   w=0
#     (-164.16, -549.16, 118.92, 0.0, 90.0,    0.0),   # 2  原8   w=0
#     ( 324.16, -559.16, 118.84, 0.0, 90.0, -180.0),   # 3  原9   w=-180
#     (-364.16, -349.16, 139.55, 0.0, 90.0,    0.0),   # 4  原10  w=0
#     ( 124.16, -359.16, 118.84, 0.0, 90.0, -180.0),   # 5  原11  w=-180
#     ( 324.16, -359.16, 118.92, 0.0, 90.0, -180.0),   # 6  原12  w=-180
#     (-215.00, -810.00, 139.55, 0.0, 90.0,  -90.0),   # 7  原1   w=-90
#     ( -15.00, -810.00, 118.92, 0.0, 90.0,  -90.0),   # 8  原2   w=-90
#     ( 185.00, -810.00, 118.84, 0.0, 90.0,  -90.0),   # 9  原3   w=-90
#     (-215.00, -610.00, 139.55, 0.0, 90.0,  -90.0),   # 10 原4   w=-90
#     ( -15.00, -610.00, 118.84, 0.0, 90.0,  -90.0),   # 11 原5   w=-90
#     ( 185.00, -610.00, 118.92, 0.0, 90.0,  -90.0),   # 12 原6   w=-90
# ]
# 上挂钩首次识别位 Y 修正：配置在各自 xxx大圆机信息.txt 的第18列（单位 mm，正数=+Y）
# 例：K45 的 64 号上挂钩那一行末尾加 ",30"
from serialdemo import serialdemo

# ===== 挂钩插入深度/进给速度标定（现场调挂纱插入深度只改这里）=====
# 取点：hook_long 是离挂钩起点较远的点，hook_short 是最终挂点，d = hook_short - hook_long 指向插入方向(向里为正)。
#   下挂钩(slanting)：GetAllBelowVector 取 300/90 -> 两点沿轴线相距 210mm；clamp_T2 342.377→312.377(x 小 30)
#                      -> 法兰/夹爪指沿 d 的直线行程名义 240mm(夹爪指从 long 外侧 30mm 处走到 short)。
#   上挂钩(level)   ：GetAllAboveVector 取 255/90 -> 两点沿轴线相距 165mm；clamp_T2 差 30mm -> 直线行程名义 195mm。
# HOOK_INSERT_BIAS：沿 d 对最终挂点 gua_short 的修正(mm)
#                  负值=少插(最终点回退到更外侧)，正值=多插。只改最终挂点 gua_short，不改过渡点 gua_long。
HOOK_INSERT_BIAS = {
    'slanting': -40.0,   # 下挂钩(斜挂钩)进给修正 mm：原 0 → -20 → -30(12-25 11:48) → -40(12-25 14:10 现场再退1cm，累计4cm)
    'level':     0.0,    # 上挂钩(水平挂钩)公共进给修正 mm：保持 0
}
# 按实际钩号的额外插入深度(mm，正值=多插)：只作用于指定钩号，其它钩保持公共 HOOK_INSERT_BIAS 不变。
# 2026-12-26 现场反馈 22 号上钩挂太浅纱锭掉出 → 22 号单独多插 10mm（实际直线进给 195 → 205mm）。
HOOK_INSERT_BIAS_BY_HOOK = {
    22: 10.0,
}

# 下挂钩 slanting 视觉 start.z 历史基线（logs.zip 12/03~12/26 共1318条识别统计中位数），
# 用于识别坐标异常时“换位置重新识别”：偏差超过 HOOK_START_Z_TOL 时换二维码识别位重拍，不带偏差硬插。
HOOK_START_Z_BASE = {
    1: 641.3,
    3: 655.2,
    5: 663.7,
    7: 658.6,
    9: 672.0,
    11: 674.6,
    13: 673.9,
    15: 672.4,
    17: 679.3,
    19: 697.1,
    21: 686.5,
    23: 701.0,
    25: 692.3,
    27: 684.6,
    29: 673.0,
    31: 679.9,
    33: 678.9,
    35: 683.0,
    37: 667.5,
    39: 687.6,
    41: 641.6,
    43: 613.4,
    45: 620.1,
    47: 631.9,
    49: 630.7,
    51: 656.1,
    53: 639.6,
    55: 621.8,
    57: 626.3,
    59: 641.7,
    61: 655.0,
    63: 642.4,
    65: 641.9,
    67: 669.4,
    69: 653.3,
    71: 640.4,
}
HOOK_START_Z_TOL = 28.0
HOOK_APPROACH_SHIFT_X = -55.0   # 过渡点 gua_long 的 X 平移 mm（原代码 gua_long[0] -= 55，保持原值）
# 托盘取纱顺序（按图像排方向）：最下面一排优先 → 中间排 → 最上面一排；同排内从左到右。
# 托盘识别姿态 u=-90,v=90,w=0 下，图像向下(y_px+) 对应世界 Y−、图像向右(x_px+) 对应世界 X+。
TRAY_ROW_Y_TOL = 60.0
# 第2次全局识别（相机位 [0,581,730]）结束后、去识别单个纱锭（single_yarn）之前，先把高度降到该过渡高度。
# 原路径 single_yarn 内部 vector[2]-20 → 710，route_planning3 取 max(710,500)=710 作过渡高度，
# 在 z≈710 高位原地转关节会与正上方挂钩干涉；改为先竖直降到 550（托盘限低 limitH2=parameter3+300=550）再转。
# single_yarn 内部还会对传入的 vector[2] 再减 20，故调用前传 TRAY_2ND_VIEW_DESCEND_Z + 20。
TRAY_2ND_VIEW_DESCEND_Z = 550.0
# 上钩上行段末端过渡点（grab1_ts/recognition2_ts 的 vector6）按实际钩号追加的世界X偏移(mm)：
# 现场2026-12-23 19:02：仅26/28/30上钩该点世界X−20；其它钩号默认0（不改变路径）。
PREHOOK_X_BY_HOOK = {
    26: -20.0,
    28: -20.0,
    30: -20.0,
}
HOOK_INSERT_SPEED = 600         # 最终插入段直线速度 mm/s（原 1000；12.23 现场由 200 调到 600；范围 0<值<=2000）
# ===== 下挂钩(slanting)挂纱横向补偿：世界坐标系 Y 方向偏移(mm) =====
# 现场反馈下钩插入时纱锭不居中，需在挂下挂钩时往 Y- 偏 1cm -> slanting=-10.0；上挂钩(level)固定 0 不偏移。
# 只作用于下挂钩的过渡点 gua_long 与最终挂点 gua_short(整体平移：方向/姿态/插入深度/两点间距都不变)，其它位置/任务不受影响。
HOOK_HANG_OFFSET_Y = {
    'slanting': -10.0,   # 下挂钩：世界 Y 方向偏移 mm（负 = 往 Y- 方向；1cm = -10.0）
    'level':     0.0,    # 上挂钩：不偏移
}
# ===== 下挂钩退钩下探量（夹爪松开后退出挂钩时向下的幅度）=====
# 2026-12-23 17:06 现场指示：撤回 14:55 的“减小下探量”优化，恢复 14:55 之前的原版数值；
# 17:12 现场指示：drop[2] 由 60 改小到 45（其余两项保持原版 drop[0]/drop[1] 不变）。
# 仅作用于 grab1_ts1 / grab1_ts2（下挂钩）；上挂钩 grab1 / grab1_ts 保持原值不变。
# vector6 = gua_short 下移 drop[0]；vector9 = (vector6+gua_long)/2 再下移 drop[1]；
# vector8 = (vector6+vector9)/2 再下移 drop[2]；然后经 vector8→vector9→gua_long 关节回位。
RETRACT_DROP = {
    'ts1': (45.0, 40.0, 45.0),   # grab1_ts1(下钩非白名单)：原版 (45,40,60)，drop[2] 60→45（少下探15mm）；drop[0]/[1] 原版不变
    'ts2': (55.0, 40.0, 45.0),   # grab1_ts2(下钩白名单，现场在用)：原版 (55,40,60)，drop[2] 60→45（少下探15mm）；drop[0]/[1] 原版不变
}
# 上钩退钩：True=从 vector9 直线退离到 gua_long(避免关节回位 vector15 途中抬高撞纸筒上边缘)；False=恢复原关节回位
UPPER_RETRACT_LINEAR_ESCAPE = True
UPPER_RETRACT_ESCAPE_SPEED = 600
UPPER_RETRACT_ESCAPE_RADIUS = 0   # 低位后退段过渡半径0：不在拐角处提前圆滑/抬升
#from msilib.schema import SelfReg


# ===== 逆解可达性预估（A/B 保护用；由现场日志 19 个 GetInverseKin 成功样本反推的控制器 FK，最大残差 0.008mm）=====
# 腕心 W = P − R(euler)·(0,0,ARM_WRIST_D)；J1=atan2(Wy,Wx)；肩部在 (0,0,ARM_SHOULDER_Z)
# 平面两连杆：r=480cos(θ1)+520cos(θ1+θ2)，z−260=480sin(θ1)+520sin(θ1+θ2)，θ1=J2+90°，θ2=−J3
# 腕心距肩 > ARM_L1+ARM_L2-ARM_REACH_MARGIN 时控制器会 GetInverseKin Fail 20031（如 60 号上挂钩原过渡点 1011mm>1000mm）
# 处理方式(B, 倾转版)：夹持点(纱锭)世界坐标不动，只把过渡姿态绕夹持点倾转小角度使腕心距肩降到可达上限内；见 tilt_approach_pose
ARM_WRIST_D = 168.0          # 法兰到腕心距离 mm
ARM_SHOULDER_Z = 260.0       # 肩部高度 mm
ARM_L1 = 480.0               # 大臂 mm
ARM_L2 = 520.0               # 小臂 mm
ARM_REACH_MARGIN = 40.0      # 可达余量 mm：腕心距肩 <= L1+L2-余量 才认为可达（历史成功最大 901mm）
ERROR_CODE_IK = 20031        # 逆解失败时返回给 RCS 的错误码（沿用控制器 20031）
ERROR_CODE_CANCEL = 2203     # RCS 取消任务时返回的错误码（对应 2203 取消指令）

# ===== 故障后重启安全回零（全自动，无需人工删文件）=====
# 控制器报警未复位时禁止自动回零；报警复位后重启程序自动清标记并回零。
# 回零前先把夹爪闭合到 0mm，避免张开状态在关节插补途中刮碰纱钩。
FAULT_LATCH_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '.fault_latched')

class MotionFault(Exception):
    """运动故障（如 GetInverseKin 逆解失败）：执行线程置位 motion_fault，业务线程在状态机循环中抛出并终止当前任务"""
    def __init__(self, fault):
        Exception.__init__(self, str(fault))
        self.fault = fault


class TaskCancelled(Exception):
    """RCS 取消任务：业务线程在状态机循环中抛出，立即终止当前任务。
    与 MotionFault 区分：取消不是故障，不上报故障、不锁定 Error 状态。"""
    pass


class SingleAction(threading.Thread):
    def __init__(self,scara,ucv):
        threading.Thread.__init__(self, name="SingleAction")
        self.lock = threading.Lock()
        self.stepEnble = True
        self.actionState = True
        self.scara = scara
        self.ucv = ucv
        self.idantResult = []
        self.links = []
        self.vector1000 = [] #纱锭放置位
        self.vector1001 = [] #挂纱过渡点
        self.euler1000 = []#挂纱姿态
        self.vector1002 = [] #挂纱点
        self.grabs30 = 0 #载台内纱锭个数
        self.setLinks=SetLinks()
        self.sopso = []
        self.grabs50 = []#上一次全局识别后剩余的纱锭位置
        self.grabs51 = []#载台内纱锭所在位置
        self.grabs52 = []
        self.ssqq01 = 0
        self.number_30 = 0#上一次全局识别后剩余的纱锭数量
        self.motion_fault = None   # A: 逆解失败/控制器报警等运动故障信息；非 None 时所有状态机循环终止
        self.fault_latched = False # A: 任务因运动故障中止后置位；下一次 robotInit 只回报当前位姿、不再自动回零
        self.last_motion_fault = None # 最近一次运动故障（供 robot.py 所有任务入口统一判定，绝不被当成成功）
        self.cancel_evt = threading.Event()  # RCS 取消：置位后各状态机循环立即抛出 TaskCancelled 终止任务
        self.last_cancelled = False          # 本任务是否因 RCS 取消而终止（robot.py 据此跳过完成/故障上报）

        # ===== 标定参数(2026-12-17 现场标定, y 两侧各三档) =====
        # 视觉标定姿态为 u=90,v=90,w_cal; 现场抓取/放纱姿态为 u=0,v=90,w(下表 w 均指现场值)
        # 现场 w 与标定档的对应(现场实测映射):
        #   y>0 且 w= 90 或 -90 -> 标定(90,90,-180)   y_pos_w90
        #   y>0 且 w=-180       -> 标定(90,90,-90)    y_pos_w-180
        #   y>0 且 w=0          -> 标定(90,90,90)     y_pos_w0
        #   y<0 且 w=0          -> 标定(90,90,90)     y_neg_w0
        #   y<0 且 w=-180       -> 标定(90,90,-90)    y_neg_w-180
        #   y<0 且 w=-90        -> 标定(90,90,0)      y_neg_w-90
        self.CALIB_SETS = {
            # ---------------- y > 0 ----------------
            'y_pos_w90': {          # 对标定 (90,90,-180)
                'camera_T': np.array([38.4637, 35.6691, 198.082]),
                'rotation': np.array([[ 0.0009, -0.0087,  0.9937],
                                      [-1.0110,  0.0291, -0.0095],
                                      [-0.0316, -1.0290,  0.0460]]),
                'clamp_T1': np.array([140.310, 5, 146.135]),
            },
            'y_pos_w-180': {        # 对标定 (90,90,-90)
                'camera_T': np.array([37.6717, 32.3619, 214.0594]),
                'rotation': np.array([[ 0.00325,  0.00920,  0.98522],
                                      [-1.00540,  0.02383, -0.00281],
                                      [-0.03449, -1.02828,  0.00914]]),
                'clamp_T1': np.array([140.310, 5, 142.135]),
            },
            'y_pos_w0': {           # 对标定 (90,90,90)
                'camera_T': np.array([39.138, 37.207, 215.349]),
                'rotation': np.array([[-0.003,  0.013,  0.985],
                                      [-1.005,  0.003, -0.012],
                                      [-0.011, -1.019,  0.007]]),
                'clamp_T1': np.array([140.310, 8, 146.135]),
            },
            # ---------------- y < 0 ----------------
            'y_neg_w0': {           # 对标定 (90,90,90)
                'camera_T': np.array([29.451, 37.977, 217.110]),
                'rotation': np.array([[ 0.0066,  0.0225,  1.0179],
                                      [-1.0117,  0.0097, -0.0097],
                                      [ 0.0049, -1.0157, -0.0014]]),
                'clamp_T1': np.array([140.310, 5, 146.135]),
            },
            'y_neg_w-180': {        # 对标定 (90,90,-90)
                'camera_T': np.array([33.482, 31.317, 219.510]),
                'rotation': np.array([[-0.0010,  0.0185,  1.0065],
                                      [-1.0086,  0.0269, -0.0181],
                                      [-0.0347, -1.0198,  0.0049]]),
                'clamp_T1': np.array([140.310, 5, 146.135]),
            },
            'y_neg_w-90': {         # 对标定 (90,90,0)
                'camera_T': np.array([35.431, 33.780, 223.218]),
                'rotation': np.array([[ 0.0006,  0.0106,  1.0084],
                                      [-1.0327,  0.0048, -0.0037],
                                      [-0.0146, -1.0165, -0.0144]]),
                'clamp_T1': np.array([140.310, 5, 146.135]),
            },
        }
        self.DEFAULT_CALIB = 'y_neg_w0'   # y 未知时先用它估, 再按实际 y 重选
        self.camera_T = copy.deepcopy(self.CALIB_SETS[self.DEFAULT_CALIB]['camera_T'])
        self.clamp_T1 = copy.deepcopy(self.CALIB_SETS[self.DEFAULT_CALIB]['clamp_T1'])
        #self.clamp_T2 = np.array([372.37762647, 10.5084193 , 126.37275631]) #夹爪偏移
        # self.clamp_T2 = np.array([322.37762647, 30.5084193 , 116.37275631]) #挂钩偏移(本次未标定, 保持原值)
        self.RotationMatrix = copy.deepcopy(self.CALIB_SETS[self.DEFAULT_CALIB]['rotation'])
        self.cal = calculation(self.RotationMatrix)
        self._last_calib_pick = {'euler': {'u':0,'v':90,'w':0}, 'y':0.0,
                                 'w0':0.0, 'exact':True, 'anchor':None,
                                 'name':self.DEFAULT_CALIB}

        self.allSpindle = []
        self.singleSpindle = []

        self.upHooks = []
        self.bottomHooks = []
        self.serialdemo = serialdemo()

    @staticmethod
    def _normalize_w(w):
        """w 归一化到 [-180,180), 使 -270 与 +90 等价"""
        w = ((float(w) + 180.0) % 360.0) - 180.0
        return 180.0 if abs(w + 180.0) < 1e-9 else w

    @staticmethod
    def _ang_dist(a, b):
        """两个角度的最小夹角(度), 范围 [0,180]"""
        return abs(((float(a) - float(b) + 180.0) % 360.0) - 180.0)

    def std_w(self, euler):
        """把任意姿态换算成等价的标准姿态 (0,90,w0), 返回 (w0, exact)
        推导: R(u,90,w) = Rz(w)·Ry(90)·Rx(u) = Rz(w-u)·Ry(90) = R(0,90,w-u)
        因此 v=90 时 w0 = w-u 是严格等价; v≠90 时只做同样的平移近似, exact=False
        """
        u = float(euler['u'])
        v = float(euler['v'])
        w = float(euler['w'])
        w0 = self._normalize_w(w - u)
        exact = self._ang_dist(v, 90.0) < 1e-6
        return w0, exact

    def pick_calib_name(self, world_y, euler):
        """按 物体世界y + 归一化姿态w0 就近选标定组(两侧各三档)
        y>0: w0=0 -> y_pos_w0(标定90,90,90)
             w0=-180 -> y_pos_w-180(标定90,90,-90)
             w0=±90 -> y_pos_w90(标定90,90,-180)
        y<0: w0=0 -> y_neg_w0(标定90,90,90)
             w0=-180 -> y_neg_w-180(标定90,90,-90)
             w0=-90 -> y_neg_w-90(标定90,90,0)
        """
        w0, exact = self.std_w(euler)
        if world_y > 0:
            cand = {0.0: 'y_pos_w0', -180.0: 'y_pos_w-180',
                    90.0: 'y_pos_w90', -90.0: 'y_pos_w90'}
            default = 'y_pos_w0'
        else:
            cand = {0.0: 'y_neg_w0', -180.0: 'y_neg_w-180', -90.0: 'y_neg_w-90'}
            default = self.DEFAULT_CALIB
        anchor = min(cand.keys(), key=lambda a: self._ang_dist(w0, a))
        name = cand[anchor] if self._ang_dist(w0, anchor) <= 45.0 else default
        self._last_calib_pick = {
            'euler': dict(euler), 'y': float(world_y), 'w0': w0,
            'exact': exact, 'anchor': anchor, 'name': name,
        }
        return name

    def apply_calib(self, world_y, euler):
        """按 y/w 选中一组标定并生效(同步 camera_T / clamp_T1 / 旋转矩阵)"""
        name = self.pick_calib_name(world_y, euler)
        c = self.CALIB_SETS[name]
        self.camera_T = copy.deepcopy(c['camera_T'])
        self.clamp_T1 = copy.deepcopy(c['clamp_T1'])
        self.RotationMatrix = copy.deepcopy(c['rotation'])
        self.cal.RotationMatrix = self.RotationMatrix
        info = self._last_calib_pick
        config.log.logger.info(
            "标定选组: 姿态(u=%.3f,v=%.3f,w=%.3f) -> 标准(0,90,%.3f) 严格等价=%s | "
            "物体y=%.2f -> %s | camera_T=%s clamp_T1=%s | 旋转矩阵=%s"
            % (info['euler']['u'], info['euler']['v'], info['euler']['w'], info['w0'],
               info['exact'], info['y'], name,
               np.round(self.camera_T, 3).tolist(),
               np.round(self.clamp_T1, 3).tolist(),
               np.round(self.RotationMatrix, 4).tolist()))
        return name

    def _sort_tray_grabs_bottom_first(self, points):
        """托盘取纱顺序：按图像排方向——最下面一排（世界Y最小）优先 → 中间排 → 最上面一排（世界Y最大）；
        同一排内按图像从左到右（世界X从小到大）。排分组以该排第一个点Y为基准，容差 TRAY_ROW_Y_TOL。"""
        if not points:
            return []
        pts = sorted([np.array(p, dtype=float) for p in points], key=lambda p: (p[1], p[0]))
        rows = []
        cur = []
        cur_y0 = None
        for p in pts:
            if cur and abs(p[1] - cur_y0) > TRAY_ROW_Y_TOL:
                rows.append(cur)
                cur = []
                cur_y0 = None
            if not cur:
                cur_y0 = p[1]
            cur.append(p)
        if cur:
            rows.append(cur)
        ordered = []
        desc = []
        for r in rows:
            r.sort(key=lambda p: p[0])
            ordered.extend(r)
            desc.append('Y≈%.0f×%d个' % (np.mean([q[1] for q in r]), len(r)))
        config.log.logger.info('托盘取纱顺序(图像下排优先): 共%d个分为%d排 [%s]' % (len(ordered), len(rows), ', '.join(desc)))
        return ordered

    def get_real_point(self, ident_point, visual_coordinate, euler):
        """按物体y自动选组: 先用默认组估y, 再按 y/w 重算一次(两组差几mm, 一次即收敛)"""
        base = self.CALIB_SETS[self.DEFAULT_CALIB]
        p = self.cal.GetRealPoint(ident_point, visual_coordinate, euler,
                                  base['camera_T'], base['rotation'])
        name = self.pick_calib_name(p[1], euler)
        if name != self.DEFAULT_CALIB:
            c = self.CALIB_SETS[name]
            p = self.cal.GetRealPoint(ident_point, visual_coordinate, euler,
                                      c['camera_T'], c['rotation'])
        self.apply_calib(p[1], euler)
        return p

    def get_pinch_point(self, real_point, clamp_euler, use_hook=False):
        """按 real_point.y / clamp_euler.w 选组后算夹取点; use_hook=True 用挂钩偏移(未标定)"""
        self.apply_calib(real_point[1], clamp_euler)
        clamp_T = self.clamp_T2 if use_hook else self.clamp_T1
        return self.cal.GetThePinchPoint(real_point, clamp_euler, clamp_T)

    def get_twice_point(self, real_point, euler, hight):
        """按 real_point.y / euler.w 选组后算二次识别点"""
        self.apply_calib(real_point[1], euler)
        return self.cal.GetTwiceIdentPoint(real_point, self.camera_T, euler, hight,
                                           self.RotationMatrix)



    def hook_insert_target(self, hook_long, hook_short, gua_short, hook_kind, hook_id=None):
        """按 HOOK_INSERT_BIAS + HOOK_INSERT_BIAS_BY_HOOK[hook_id] 修正最终挂点 gua_short
        （沿 hook_long->hook_short 方向平移，正值=多插）。只改最终进给终点，不动过渡点 gua_long 和姿态。
        返回 (np.ndarray, info dict)。"""
        hook_long = np.asarray(hook_long, dtype=float)
        hook_short = np.asarray(hook_short, dtype=float)
        gua_short = np.array(gua_short, dtype=float)
        bias = float(HOOK_INSERT_BIAS.get(hook_kind, 0.0))
        if hook_id is not None:
            bias += float(HOOK_INSERT_BIAS_BY_HOOK.get(int(hook_id), 0.0))
        d = hook_short - hook_long
        axis_len = float(np.linalg.norm(d))
        if abs(bias) > 1e-9 and axis_len > 1e-6:
            gua_short = gua_short + bias * (d / axis_len)
        info = {'kind': hook_kind, 'bias': bias, 'axis_len': axis_len,
                'depth_from_long': axis_len + bias}   # 最终挂点距 hook_long 的沿轴距离(原=axis_len)
        return gua_short, info

    def apply_hook_hang_offset(self, gua_long, gua_short, hook_kind):
        """下挂钩(slanting)挂纱横向补偿：把过渡点 gua_long 与最终挂点 gua_short 整体沿世界 Y 平移
        HOOK_HANG_OFFSET_Y[hook_kind] mm。上挂钩(level=0.0)原样返回不偏移；平移不改变插入方向、姿态、深度与两点间距。
        返回 (gua_long, gua_short, offset_y)。"""
        offset_y = float(HOOK_HANG_OFFSET_Y.get(hook_kind, 0.0))
        gua_long = np.array(gua_long, dtype=float)
        gua_short = np.array(gua_short, dtype=float)
        if abs(offset_y) > 1e-9:
            delta = np.array([0.0, offset_y, 0.0])
            gua_long = gua_long + delta
            gua_short = gua_short + delta
        return gua_long, gua_short, offset_y


    def _arm_wrist_distance(self, flange_point, euler):
        """按反推的控制器 FK 估算腕心到肩部距离(mm)与平面逆解余弦 c2；用于发逆解前判断可达性"""
        tz = np.asarray(self.cal.revolve(euler, np.array([0.0, 0.0, ARM_WRIST_D])), dtype=float).reshape(-1)
        W = np.asarray(flange_point, dtype=float).reshape(-1) - tz
        r = math.hypot(W[0], W[1])
        dz = W[2] - ARM_SHOULDER_Z
        dist = math.hypot(r, dz)
        c2 = (r * r + dz * dz - ARM_L1 * ARM_L1 - ARM_L2 * ARM_L2) / (2.0 * ARM_L1 * ARM_L2)
        return dist, c2, W

    @staticmethod
    def _euler_from_matrix(R):
        """rotation_matrix(euler) 的逆：R = Rz(w)Ry(v)Rx(u) -> {u,v,w}(度)"""
        v = math.atan2(-R[2, 0], math.hypot(R[0, 0], R[1, 0]))
        u = math.atan2(R[2, 1], R[2, 2])
        w = math.atan2(R[1, 0], R[0, 0])
        return {'u': math.degrees(u), 'v': math.degrees(v), 'w': math.degrees(w)}

    @staticmethod
    def _rot_axis_angle(axis, theta):
        n = np.asarray(axis, dtype=float)
        n = n / np.linalg.norm(n)
        K = np.array([[0.0, -n[2], n[1]], [n[2], 0.0, -n[0]], [-n[1], n[0], 0.0]])
        return np.eye(3) + math.sin(theta) * K + (1.0 - math.cos(theta)) * (K @ K)

    def tilt_approach_pose(self, gua_long, gua_short, grab_euler, t2_long):
        """B(倾转版): 过渡点法兰 gua_long 在原挂纱姿态 grab_euler 下腕心超出可达范围时(控制器会 GetInverseKin Fail 20031),
        不再沿直线往里滑(那样纱锭会被带到离挂钩太近)，而是保持夹持点(纱锭)在世界坐标不动，
        只把工具姿态绕一根过夹持点、垂直于“腕心-夹持点”平面的轴倾转一个小角度 theta，使腕心靠近肩部直到刚好可达。
        终点 gua_short 与挂纱姿态 grab_euler 完全不变；直线插入段由控制器从倾转姿态平滑回到 grab_euler。
        返回 (new_gua_long, approach_euler, info)。info['ok']=False 表示倾转也无法可达。"""
        gua_long = np.array(gua_long, dtype=float)
        gua_short = np.array(gua_short, dtype=float)
        R0 = self.cal.rotation_matrix(grab_euler)
        reach = ARM_L1 + ARM_L2 - ARM_REACH_MARGIN
        d0, c0, _ = self._arm_wrist_distance(gua_long, grab_euler)
        info = {'orig_dist': d0, 'orig_c2': c0, 'dist': d0, 'c2': c0, 'theta': 0.0, 'tilted': False,
                'ok': True, 'orig_euler': dict(grab_euler)}
        if d0 <= reach and abs(c0) <= 1.0:
            return gua_long, dict(grab_euler), info
        ds, cs, _ = self._arm_wrist_distance(gua_short, grab_euler)
        info['short_dist'] = ds
        info['short_c2'] = cs
        if ds > reach or abs(cs) > 1.0:
            info['ok'] = False
            return gua_long, dict(grab_euler), info
        # 夹持点(虚拟挂钩点) P = gua_long + R0*t2_long，腕心 W = P - R0*q，q = t2_long + (0,0,ARM_WRIST_D)
        P = gua_long + R0 @ np.asarray(t2_long, dtype=float)
        S = np.array([0.0, 0.0, ARM_SHOULDER_Z])
        q = np.asarray(t2_long, dtype=float) + np.array([0.0, 0.0, ARM_WRIST_D])
        v = P - S
        a = R0 @ q
        nv = float(np.linalg.norm(v))
        na = float(np.linalg.norm(a))
        d_now = float(np.linalg.norm(v - a))
        info['orig_dist'] = d_now
        info['dist'] = d_now
        if d_now <= reach:
            return gua_long, dict(grab_euler), info
        # 倾转不改变 |v|、|a|，只改变两者夹角；最小可达距离 = |nv - na|
        if abs(nv - na) > reach or nv < 1e-6 or na < 1e-6:
            info['ok'] = False
            return gua_long, dict(grab_euler), info
        cos_target = (nv * nv + na * na - reach * reach) / (2.0 * nv * na)
        if cos_target > 1.0 or cos_target < -1.0:
            info['ok'] = False
            return gua_long, dict(grab_euler), info
        ang0 = math.acos(max(-1.0, min(1.0, float(np.dot(a, v)) / (na * nv))))
        angT = math.acos(max(-1.0, min(1.0, cos_target)))
        theta = ang0 - angT
        n = np.cross(a, v)
        if np.linalg.norm(n) < 1e-9:
            info['ok'] = False
            return gua_long, dict(grab_euler), info
        R1 = self._rot_axis_angle(n, theta) @ R0
        e1 = self._euler_from_matrix(R1)
        new_long = P - R1 @ np.asarray(t2_long, dtype=float)
        d1, c1, _ = self._arm_wrist_distance(new_long, e1)
        info.update({'dist': d1, 'c2': c1, 'theta': math.degrees(theta), 'tilted': True,
                     'ok': True, 'approach_euler': dict(e1)})
        return new_long, e1, info


    def _set_motion_fault(self, link, info, stage=None):
        """A: 逆解失败/控制器报警/指令被拒等确定性运动故障：置故障标志并清空待执行指令，由业务线程抛出 MotionFault 终止任务"""
        if self.motion_fault is not None:
            return
        self.fault_latched = True
        self._write_fault_latch(info.get('code', -1), info.get('stage') or stage or 'GetInverseKin')
        stg = info.get('stage') or stage or 'GetInverseKin'
        self.motion_fault = {'code': info.get('code', -1), 'explain': info.get('explain', ''),
                             'target': info.get('target', str(link.get('pos', ''))), 'stage': stg}
        self.last_motion_fault = dict(self.motion_fault)
        config.log.logger.info("!!! 运动故障: {} code={} explain={} target={} -> 终止当前任务并清空指令队列".format(
            stg, self.motion_fault['code'], self.motion_fault['explain'], self.motion_fault['target']))
        for l in self.links:
            l['State'] = False

    def _check_scara_motion_fault(self, link):
        """检查 SCARAConnect 是否记录了控制器报警或 WayPoint 被拒，有则立即置运动故障"""
        info = getattr(self.scara, 'last_robot_fault', None) or getattr(self.scara, 'last_cmd_fail', None)
        if info is not None:
            self._set_motion_fault(link, info)

    def _pose_dict_from_current(self):
        """故障后给 robot.py 的当前位姿字典（来自最近一次 ReadActPos）"""
        pos = getattr(config, 'currentPos', None)
        try:
            if pos is not None and len(pos) >= 6:
                return {"vector300": np.array(pos[0:3], dtype=float),
                        "euler300": {'u': pos[3], 'v': pos[4], 'w': pos[5]}}
        except Exception:
            pass
        return {"vector300": np.array([-92.0, -920.0, 396.0]), "euler300": {'u': 0, 'v': 90, 'w': -90}}


    def run(self):
        while not rospy.is_shutdown():
            if self.stepEnble and self.motion_fault is None:
                link = self.getStep()
                if link != False:
                    self.executionStep(link)        
            time.sleep(0.01)

    def getStep(self):
        try:
            if len(self.links) == 0:
                return False
            for link in self.links:
                if link['State'] == True:
                   return link
            return False
        except Exception as e:
            config.log.logger.info('SCARA Error:' + str(e.args))

    """
        函数名：SendSCARA()  
        发送指定数据和对应动作处理
    """
    def executionStep(self,link):
        if link == None:
            return
        if self.motion_fault is not None:   # A: 已发生逆解失败等运动故障, 不再执行任何指令
            return
        #if link == None:
        #    return
        #0计数器确认位置；
    # 确认位置
        if link['typeID'] == 0:
            if self.scara.GetPostion():
                link['State'] = False
    #夹爪使能1
        if link['typeID'] == 1:
            if self.serialdemo.WriteHoldingRegistersk1():
                link['State'] = False
    #夹爪使能2
        if link['typeID'] == 2:
            if self.serialdemo.WriteHoldingRegistersk2():
                link['State'] = False            
    #打开夹爪（默认开到 75mm 开口；要指定行程：WriteHoldingRegistersk(gap_mm=70)）
    #link['holdSec'] 有值时只持续撑开这么多秒后自动停止；无值则一直撑到闭合指令
        if link['typeID'] == 3:
            if self.serialdemo.WriteHoldingRegistersk():
                holdSec = link.get('holdSec')
                if holdSec is not None:
                    self.serialdemo.setHoldTimeout(holdSec)
                link['State'] = False            
    #关闭夹爪（默认夹到 10mm 开口；要指定行程：WriteHoldingRegistersg(gap_mm=60)）
        if link['typeID'] == 4:
            if self.serialdemo.WriteHoldingRegistersg():
                link['State'] = False
    #夹爪闭合到 0mm（看纱锭时避免夹爪遮挡视野）
        if link['typeID'] == 21:
            if self.serialdemo.WriteHoldingRegistersg(0):
                link['State'] = False
    #放纱前先闭合 10mm：读取当前位置, 再闭合 10mm(行程75mm -> 约+34 位置量), 1s 后由 typeID 4 闭合到位
        if link['typeID'] == 22:
            s = self.serialdemo.readStatus()
            if s is None:
                config.log.logger.info("放纱前闭合10mm: 读取夹爪状态失败, 跳过")
                link['State'] = False
            else:
                delta = int(round(10.0 / 75.0 * 255))   # 10mm 对应的位置量(约34)
                target = max(0, min(255, int(s['pos']) + delta))
                config.log.logger.info("放纱前闭合10mm: 当前pos={}({:.1f}mm) -> 目标pos={}({:.1f}mm)".format(
                    s['pos'], s['gap_mm'], target,
                    round(75.0 * (1.0 - target / 255.0), 1)))
                if self.serialdemo.writePos(target):
                    link['State'] = False
    #开始
        if link['typeID'] == 5:
            if self.scara.GrpEnable():
                link['State'] = False
    #结束
        if link['typeID'] == 6:
            if self.scara.GrpDisable():
                link['State'] = False            
    #世界转关节
        if link['typeID'] == 7:
            link['pos1'] = config.currentaxle
            if self.scara.WayPointEx30(link):
                link['State'] = False
    # 初始化轨迹
        if link['typeID'] == 8:
            if self.scara.WayPointEx31(link):
                link['State'] = False
    #下发坐标
        if link['typeID'] == 9:
            if link.get('pos') is None:
                link['pos'] = config.poss_zb
            if self.scara.WayPointEx32(link):
                link['State'] = False
    # 开始计算轨迹
        if link['typeID'] == 10:
            if self.scara.WayPointEx33(link):
                link['State'] = False
    # 是否完成计算
        if link['typeID'] == 11:
            if self.scara.WayPointEx34(link):
                link['State'] = False           
    # 启动轨迹
        if link['typeID'] == 12:
            if self.scara.WayPointEx35(link):
                link['State'] = False
    # 轨迹运行状态
        if link['typeID'] == 13:
            if self.scara.ReadRobotState1():
                link['State'] = False
            else:
                self._check_scara_motion_fault(link)
    # 延时
        if link['typeID'] == 14:
            if self.scara.yshi1(link):
                link['State'] = False
            
    # 世界坐标移动
        if link['typeID'] == 15:
            if self.scara.WayPointEx1(link):
                link['State'] = False
            else:
                self._check_scara_motion_fault(link)
    # 关节坐标移动
        if link['typeID'] == 16:
            if self.scara.WayPointEx2(link):
                link['State'] = False
            else:
                self._check_scara_motion_fault(link)
                
    # 设置最高速度
        if link['typeID'] == 17:
            if self.scara.velocity():
                link['State'] = False
                
   # 设置速度比
        if link['typeID'] == 18:
            if self.scara.velocity1():
                link['State'] = False
                
   # 连贯动作的世界转关节
        if link['typeID'] == 19:
            link['pos1'] = config.currentaxle
            if self.scara.WayPointEx3(link):
                link['State'] = False
            else:
                info = getattr(self.scara, 'last_ik_fail', None)
                if info is not None:
                    self._set_motion_fault(link, info)
                else:
                    self._check_scara_motion_fault(link)
                
   # 连贯动作的世界转关节 (关节坐标移动)
        if link['typeID'] == 20:
            link['pos'] = config.poss_gj
            if self.scara.WayPointEx4(link):
                link['State'] = False
            else:
                self._check_scara_motion_fault(link)
                    
                
    #视觉识别
        if link['typeID'] == "links_visulIdent":
            resule,self.idantResult = self.ucv.vis_commuications(link)
            config.log.logger.info("执行中")
            self.ssqq01 += 1
            #resule,self.idantResult = self.monivisual(link)
            if  resule and self.idantResult.Exception == 0 :
                link['State'] = False
            if self.ssqq01 >= 5:
                link['State'] = None


    @staticmethod
    def _write_fault_latch(code, stage):
        try:
            with open(FAULT_LATCH_FILE, 'w', encoding='utf-8') as f:
                f.write('code={} stage={} time={}\n'.format(code, stage, datetime.datetime.now().isoformat()))
            config.log.logger.info('!!! 已写入故障锁存标记 {}，重启程序将不自动回零'.format(FAULT_LATCH_FILE))
        except Exception as e:
            config.log.logger.info('写入故障锁存标记失败: {}'.format(str(e)))

    @staticmethod
    def _read_fault_latch():
        try:
            if os.path.exists(FAULT_LATCH_FILE):
                with open(FAULT_LATCH_FILE, 'r', encoding='utf-8') as f:
                    return f.read().strip() or 'fault_latched'
        except Exception:
            pass
        return None

    @staticmethod
    def _clear_fault_latch():
        try:
            if os.path.exists(FAULT_LATCH_FILE):
                os.remove(FAULT_LATCH_FILE)
        except Exception as e:
            config.log.logger.info('清除故障锁存标记失败: {}'.format(str(e)))

    def robotInit(self):
        """上电初始化/回零入口：捕获逆解失败等运动故障，避免业务线程被异常终止。
        若上一任务因运动故障中止(fault_latched)，则不自动回零，只回报当前位姿，等人工处理。"""
        # 内存 fault_latched（同一进程内上次任务故障）→ 跳过回零等人工处理
        if self.fault_latched:
            self.fault_latched = False
            if self.last_motion_fault is None:
                self.last_motion_fault = {'code': -1, 'explain': 'fault_latched: 上一任务运动故障中止', 'stage': 'robotInit'}
            self.motion_fault = None
            self.links = []
            config.log.logger.info("上一任务因运动故障中止: 跳过自动回零, 保持当前位姿等待人工处理; 当前位姿=" + str(self._pose_dict_from_current()))
            return self._pose_dict_from_current()
        # 重启后：先读控制器状态；仍报警/掉使能则禁止自动运动并锁存
        try:
            st = self.scara.readRobotStateEx()
        except Exception:
            st = None
        if st is not None and (st.get('error', 0) != 0 or st.get('enable', 0) == 0):
            self.fault_latched = True
            self._write_fault_latch(st.get('errcode', -1), 'startup_controller_fault')
            self.last_motion_fault = {'code': st.get('errcode', -1),
                                      'explain': '启动前控制器报警/掉使能，禁止自动回零，请在控制器复位报警后重启程序',
                                      'stage': 'robotInit'}
            self.motion_fault = None
            self.links = []
            config.log.logger.info("!!! 启动前控制器报警 error={} errcode={} enable={}: 跳过回零".format(
                st.get('error'), st.get('errcode'), st.get('enable')))
            return self._pose_dict_from_current()
        # 报警已解除 → 自动清除故障标记，直接正常回零（无需人工删文件）
        if self._read_fault_latch():
            self._clear_fault_latch()
            config.log.logger.info('控制器报警已解除，自动清除故障锁存标记，执行安全回零')
        try:
            return self._robotInit_impl()
        except MotionFault as mf:
            config.log.logger.info("robotInit 因运动故障终止: " + str(mf.fault))
            # 关键：必须记录 last_motion_fault，否则 robot.py 的故障闸门查不到，任务会被当成成功上报
            self.last_motion_fault = dict(mf.fault) if isinstance(mf.fault, dict) else {'code': -1, 'explain': str(mf.fault)}
            self.motion_fault = None
            self.fault_latched = False
            self.links = []
            return self._pose_dict_from_current()
        except TaskCancelled:
            config.log.logger.info("robotInit 因 RCS 取消而终止")
            self.last_cancelled = True
            self.motion_fault = None
            self.fault_latched = False
            self.links = []
            return self._pose_dict_from_current()

    def _robotInit_impl(self):
        action = 0
        while config.moveState != True:
            if self.motion_fault is not None:
                raise MotionFault(self.motion_fault)
            if self.cancel_evt.is_set():
                raise TaskCancelled()
            if self.actionState == True:
                if action == 0:  #初始化与上电回零
                    if self.getStep() == False: 
                        self.links = self.setLinks.linkstar()
                        self.links += self.setLinks.links_action21()   # 回零前先闭合到0mm，避免张开夹爪途中刮碰纱钩
                        action = 1
                        
                        print("+---------------")
                        self.ucv.pubTest()
                        print("----------------")
                        
                
                if action == 1:#回零
                    if self.getStep() == False: 
                        vector = [-92,-920,396]
                        euler =  { 'u':0, 'v':90, 'w':-90}
                        poss = {'x':-97.034,'y':-38.785,'z':86.744,'u':-191.987,'v':36.127,'w':-170.269}
                        #{'x':-98.727,'y':-8.816,'z':121.077,'u':-192.226,'v':39.226,'w':-170}
                        #config.currentaxle = [81.273,8.816,121.077,-13.914,39.226,-170]
                        vector1 = [config.currentPos[0],config.currentPos[1],config.currentPos[2]]
                        euler1 = { 'u':config.currentPos[3], 'v':config.currentPos[4], 'w':config.currentPos[5]}
                        action = 2

                if action == 2:  #回初始位置
                    if self.getStep() == False: 

                        current_vector = self.Power_on_return_to_zero1(poss,vector,euler)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        action = 3
                if action == 3:
                    if self.getStep() == False: 
                        a = {"vector300":vector300,"euler300":euler300}
                        return a
    
    def request_cancel(self):
        """RCS 取消任务：置位取消事件，各状态机循环会在下一个检查点抛出 TaskCancelled 立即结束任务"""
        if self.cancel_evt is None:
            self.cancel_evt = threading.Event()
        self.cancel_evt.set()

    def clear_cancel(self):
        """开始新任务前清除取消状态"""
        if getattr(self, 'cancel_evt', None) is None:
            self.cancel_evt = threading.Event()
        self.cancel_evt.clear()
        self.last_cancelled = False

    def stopAction(self,mode):
        if mode == 0:
            self.actionState = False
        if mode == 1:
            self.stepEnble = False
            self.actionState = False

    def continueAction(self,mode):
        if mode == 0:
            self.actionState = True
        if mode == 1:
            self.stepEnble = True
            self.actionState = True




    def visual(self,number = "VISUAL"):
        #MODE功能码 ID流水号 InnerD内径 OutsideD外径 SpindlesId纱锭类型ID SpindlesHeight识别高度 BarcodeLeft左二维编号 BarcodeRight右二维码编号
        #self.links += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 0,ID = number,InnerD = 120,OutsideD = 130,SpindlesId = 0,SpindlesHeight = 300,CameraHeight = 924)#识别全局纱锭
        #self.links += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 1,ID = number,InnerD = 120,OutsideD = 130,SpindlesId = 1,SpindlesHeight = 300,CameraHeight = 924)#识别单个纱锭
        self.links += self.setLinks.links_visulIdent(Mode = 0x82,ID = number,BarcodeLeft =25,BarcodeRight = 26)#识别二维码
        self.links += self.setLinks.links_visulIdent(Mode = 0x83,visualType = 0,ID = number)#识别识别上挂钩
        self.links += self.setLinks.links_visulIdent(Mode = 0x83,visualType = 1,ID = number)#识别下挂钩
        self.links += self.setLinks.links_visulIdent(Mode = 0x86,ID = number)#识别放置位置
        self.links += self.setLinks.links_visulIdent(Mode = 0x85,ID = number,InnerD = 70,OutsideD = 250,SpindlesId = 1)#识别纱筒

    def PalletToPlatform(self):#托盘到载台
        time.sleep(0.01)
    def PlatformToHook(self):#载台到挂钩
        time.sleep(0.01)
    def HookToPlatform(self):#挂钩到载台
        time.sleep(0.01)
    def PlatformToPallet(self):#载台到托盘
        time.sleep(0.01)

    #从托盘抓纱到载台动作组
    def tray_platform(self,vector300,euler300,yarn1,parameter3,materialID):
        """托盘->载台入口：捕获运动故障，返回 (位姿, 0, 0) 保持与 robot.py 的解包约定"""
        try:
            return self._tray_platform_impl(vector300,euler300,yarn1,parameter3,materialID)
        except TaskCancelled:
            config.log.logger.info("tray_platform 因 RCS 取消而终止")
            self.last_cancelled = True
            self.links = []
            return {"vector300": np.array(vector300, dtype=float), "euler300": dict(euler300) if isinstance(euler300, dict) else euler300}, 0, 0
        except MotionFault as mf:
            config.log.logger.info("tray_platform 因运动故障终止: " + str(mf.fault))
            self.last_motion_fault = dict(mf.fault) if isinstance(mf.fault, dict) else {'code': -1, 'explain': str(mf.fault)}
            self.motion_fault = None
            self.links = []
            return {"vector300": np.array(vector300, dtype=float), "euler300": dict(euler300) if isinstance(euler300, dict) else euler300}, 0, 0

    def _tray_platform_impl(self,vector300,euler300,yarn1,parameter3,materialID):
        action1 = 0
        while config.moveState != True:
            if self.motion_fault is not None:
                raise MotionFault(self.motion_fault)
            if self.cancel_evt.is_set():
                raise TaskCancelled()
            if action1 == 0:#初始化
                if self.getStep() == False: 
                    number_1 = 0
                    locations = []
                    grab_vissss_21s = []
                    grab_vissss_20 = []
                    number_2 = 0
                    grabs = []
                    twice_euler = []
                    twice_euler10 = []
                    self.grabs50 = []
                    self.number_30 = 0
                    if self.grabs30 == 0:
                        self.grabs51 = []
                        self.grabs52 = []
                    number_3 = 0  #放纱个数
                    action1 = 4
                    limitH1 = 9999999
                    limitH2 = parameter3+300
                    ss12124 = 0
                    #links1 = []
                    #links1 += self.setLinks.links_action2()
                    #self.links = links1
                    # 放置位改为固定表 PLACE_FIXED（不受视觉识别/相机标定影响）
                    # 已放 grabs30 个则从第 grabs30 个开始用
                    self.sopso,_ = Sdatabase.Sdatabase(materialID)
                    self.place_start = self.grabs30
                    locations = [[p[0], p[1], p[2]] for p in PLACE_FIXED]
                    del locations[:min(self.place_start, len(locations))]
                    config.log.logger.info(
                        "固定放置位初始化: grabs30={} place_start={} 剩余放置位={}/{} 起始项={}".format(
                            self.grabs30, self.place_start, len(locations), len(PLACE_FIXED),
                            PLACE_FIXED[self.place_start] if self.place_start < len(PLACE_FIXED) else '无'))
                    
                    
            if action1 == 1:#识别载台中的空/满（2个看点）
                if self.getStep() == False: 
                    
                    if number_1 == 0:
                        vector1 = [-65,-590,570]
                        euler1 =  { 'u':0, 'v':90, 'w':-90}
                        current_vector = self.object_empty(vector300,euler300,vector1,euler1,limitH1,limitH2,parameter3)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    else :
                        vector1 = [-55,-241,580]
                        euler1 =  { 'u':0, 'v':90, 'w':-90}
                        current_vector = self.object_empty(vector300,euler300,vector1,euler1,limitH1,limitH2,parameter3)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    number_2 = 0
                    action1 = 2
                
            if action1 == 2:#计算空位置所在坐标
                if self.getStep() == False:  
                    for i in self.idantResult.Location:
                        location_vis = np.array([i.x,i.y,i.z])
                        location_real = self.get_real_point(vector1, location_vis, euler1)
                        locations.append(location_real)
                        config.log.logger.info("放置位置法兰盘"+":"+str(location_real)) 
                        config.log.logger.info("放置识别点与偏移"+":"+str(vector1)+str(location_vis)) 
                    if number_1 == 0:
                        action1 = 1
                        number_1 += 1
                    else :
                        locations = self.cal.GetOneList(locations,100)

                        config.log.logger.info("放置点"+":"+str(vector1)+str(locations)) 
                        action1 = 4
                        
            if action1 == 4:#托盘空满（2个看点）
                if self.getStep() == False: 
                    #time.sleep(10000000.01)
                    
                    if number_1 == 0:
                        vector4 = [0,341,730]
                        euler4 =  { 'u':-90, 'v':90, 'w':0}
                        config.log.logger.info("托盘识别位(第1次): {} 姿态{} 相机高度730".format(vector4, euler4))
                        current_vector = self.object_empty2(vector300,euler300,vector4,euler4,limitH1,limitH2)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    else :
                        vector4 = [0,581,730]   # 第2次看托盘再往托盘中间(Y+)多移5cm：原 531 → 581
                        euler4 =  { 'u':-90, 'v':90, 'w':0}
                        config.log.logger.info("托盘识别位(第2次往中间+50mm, Y=581): {} 姿态{} 相机高度960".format(vector4, euler4))
                        current_vector = self.object_full(vector300,euler300,vector4,euler4,limitH1,limitH2,parameter3,960)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    number_2 = 0
                    action1 = 5
                    
            if action1 == 5:#计算纱锭粗略坐标
                if self.getStep() == False: 
                    for i in self.idantResult.Grab:
                        grab_vis_20 = np.array([i.x,i.y,i.z])
                        grab_real_20 = self.get_real_point(vector4, grab_vis_20, euler4)
                        grab_vissss_20.append(grab_real_20)
                    if number_1 == 0:
                        action1 = 4
                        number_1 += 1
                    else :
                        grab_vissss_21s = self.cal.GetOneList(grab_vissss_20,50)
                        grab_vissss_21s = self._sort_tray_grabs_bottom_first(grab_vissss_21s)   # 图像下排→中排→上排优先
                        config.log.logger.info("放纱坐标2020"+":"+str(len(grab_vissss_20))+":"+str(grab_vissss_20))
                        config.log.logger.info("放纱坐标2021"+":"+str(len(grab_vissss_21s))+":"+str(grab_vissss_21s))
                        for i in range(len(grab_vissss_21s)):
                            grab_real = grab_vissss_21s[i]
                            vector30 = [0,660]
                            if grab_real[1] < vector30[1]:
                                if grab_real[0] < vector30[0]:
                                    twice_euler_1 = { 'u':2, 'v':90, 'w':-180}
                                    # 相机偏移由 apply_calib/get_real_point 按 y/w 选组, 不再按象限改写
                                    if self.sopso["type"] == 1:
                                        twice_euler10_1 = { 'u':90, 'v':0, 'w':-90}
                                    else:
                                        twice_euler10_1 = { 'u':0, 'v':90, 'w':-180}
                                else:
                                    twice_euler_1 = { 'u':2, 'v':90, 'w':0}
                                    # 相机偏移由 apply_calib/get_real_point 按 y/w 选组, 不再按象限改写
                                    if self.sopso["type"] == 1:
                                        twice_euler10_1 = { 'u':90, 'v':0, 'w':90}
                                    else:
                                        twice_euler10_1 = { 'u':0, 'v':90, 'w':0}
                            else:
                                twice_euler_1 = { 'u':2, 'v':90, 'w':90}
                                # 相机偏移由 apply_calib/get_real_point 按 y/w 选组, 不再按象限改写
                                if self.sopso["type"] == 1:
                                    twice_euler10_1 = { 'u':90, 'v':0, 'w':180}
                                else:
                                    twice_euler10_1 = { 'u':0, 'v':90, 'w':90}
                                    
                            grabs.append(grab_real)
                            twice_euler.append(twice_euler_1)
                            twice_euler10.append(twice_euler10_1)
                            
                        #grabs = self.cal.GetOneList( grabs,100)
                        config.log.logger.info("放纱坐标"+":"+str(len(grabs))+":"+str(grabs))
                        action1 = 6

            if action1 == 6:#识别纱锭精确位置
                if self.getStep() == False: 
                    if len(grabs) > 0 and len(locations) > 0 and number_3 < yarn1:
                        if number_3 == 0:
                            # 光轴对准纱锭中心(hight), 不用 vispoint 偏置, 否则纱锭不在画面中心
                            twice_point = self.cal.GetTwiceIdentPoint(grabs[0],self.camera_T,twice_euler[0],350)
                            twice_point[2] = 500
                            config.log.logger.info("识别纱锭详细位置同侧"+":"+str(twice_point)+":"+str(twice_euler[0]))
                            # 第2次全局识别在 z=730 高位结束；直接去单纱锭识别会在高位原地转关节，与正上方挂钩干涉。
                            # 先降到过渡高度（single_yarn 内部还会 -20），再平移/转姿态。
                            _z_before = float(vector300[2])
                            vector300[2] = TRAY_2ND_VIEW_DESCEND_Z + 20.0
                            config.log.logger.info("第2次全局识别后下降高度: z {:.0f} -> {:.0f}（单纱锭识别过渡高度 {:.0f}）".format(
                                _z_before, float(vector300[2]) - 20.0, TRAY_2ND_VIEW_DESCEND_Z))
                            current_vector = self.single_yarn(vector300,euler300,twice_point,twice_euler[0],limitH1,limitH2)
                            vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                            euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        else :
                            # 光轴对准纱锭中心(hight), 不用 vispoint 偏置
                            twice_point = self.cal.GetTwiceIdentPoint(grabs[0],self.camera_T,twice_euler[0],350)
                            twice_point[2] = 500
                            config.log.logger.info("识别纱锭详细位置不同侧"+":"+str(twice_point)+":"+str(twice_euler[0]))
                            current_vector = self.single_yarn3(vector300,euler300,twice_point,twice_euler[0],limitH1,limitH2)
                            vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                            euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    
                        action1 = 71
                    else :
                        if len(grabs) <= 0 :
                            ccc = 0
                        else:
                            ccc = 1
                        if ss12124 == 0:
                            action1 = 999
                        else:
                            number_1 = 0
                            action1 = 41
                            
            if action1 == 41:#识别载台中的空/满（2个看点）
                if self.getStep() == False: 
                    ss12124 = 0
                    if number_1 == 0:
                        vector4 = [-60,391,730]
                        euler4 =  { 'u':-90, 'v':90, 'w':0}
                        config.log.logger.info("托盘补充识别位(Y=391): {} 姿态{}".format(vector4, euler4))
                        if vector300[1] > 0:
                            current_vector = self.object_full(vector300,euler300,vector4,euler4,limitH1,limitH2,parameter3,960)
                        else:
                            current_vector = self.object_empty2(vector300,euler300,vector4,euler4,limitH1,limitH2)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    else :
                        vector4 = [-60,531,730]
                        euler4 =  { 'u':-90, 'v':90, 'w':0}
                        config.log.logger.info("托盘识别位(Y=531): {} 姿态{} 相机高度960".format(vector4, euler4))
                        current_vector = self.object_full(vector300,euler300,vector4,euler4,limitH1,limitH2,parameter3,960)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    number_2 = 0
                    action1 = 5
                    
            if action1 == 71:#识别纱锭精确位置
                if self.getStep() == False: 
                    if len(self.idantResult.Grab) > 0:
                        action1 = 7
                    else:
                        ss12124 = 1
                        grabs.remove(grabs[0])
                        twice_euler.remove(twice_euler[0])
                        twice_euler10.remove(twice_euler10[0])
                        action1 = 61
                        
            if action1 == 61:#识别纱锭精确位置
                if self.getStep() == False: 
                    if len(grabs) > 0 and len(locations) > 0 and number_3 < yarn1:
                        # 光轴对准纱锭中心(hight), 不用 vispoint 偏置
                        twice_point = self.cal.GetTwiceIdentPoint(grabs[0],self.camera_T,twice_euler[0],350)
                        twice_point[2] = 500
                        config.log.logger.info("识别纱锭详细位置同侧"+":"+str(twice_point)+":"+str(twice_euler[0]))
                        current_vector = self.single_yarn_12(vector300,euler300,twice_point,twice_euler[0],limitH1,limitH2)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        action1 = 71
                    else :
                        if len(grabs) <= 0 :
                            ccc = 0
                        else:
                            ccc = 1
                        if ss12124 == 0:
                            action1 = 999
                        else:
                            number_1 = 0
                            action1 = 41
                
            if action1 == 7:#抓放纱
                if self.getStep() == False: 
                    i = self.idantResult.Grab[0]

                    get_vis = np.array([i.x,i.y,i.z])
                    # 视觉是在二次识别姿态(u=2)下拍的, 必须用该姿态换算, 否则 2° 差会带来约 8mm 偏移
                    get_real = self.get_real_point(twice_point, get_vis, twice_euler[0])
                    # 夹爪偏移按 y/w 选组, 不再按 w 临时改写
                    get_point = self.get_pinch_point(get_real, twice_euler10[0])
                    # 取纱高度: 夹爪偏移z改为154后, 若用计算值会比原标定低约34mm, 故仍固定为21
                    # get_point[2] = 30 #12.17
                    get_point[2] = 30
                    #get_point[2] = 145
                    
                    location_put5 = locations.pop(0)   # 取出并前移, 保证每次用不同放置位
                    # 固定放置位：坐标/姿态直接查表, 不再经视觉换算和夹爪偏移计算
                    idx = self.place_start + number_3
                    if idx >= len(PLACE_FIXED):
                        idx = len(PLACE_FIXED) - 1
                    fx, fy, fz, fu, fv, fw = PLACE_FIXED[idx]
                    location_put = [fx, fy, fz]
                    put_point = np.array([fx, fy, fz])
                    put_euler = { 'u':fu, 'v':fv, 'w':fw }
                    config.log.logger.info(
                        "固定放置位取值: idx={} (place_start={} + number_3={}) 表项={} -> 放纱点={} 放纱姿态={}".format(
                            idx, self.place_start, number_3, PLACE_FIXED[idx],
                            np.round(put_point, 2).tolist(), put_euler))
                        
                    grabs.pop(0)
                    self.grabs30 += 1

                    config.log.logger.info("抓纱坐标"+str(number_3+1)+":"+str(get_point))
                    config.log.logger.info("抓纱姿态"+str(number_3+1)+":"+str(twice_euler10[0]))
                    config.log.logger.info("抓纱偏移"+str(number_3+1)+":"+str(get_vis))
                    config.log.logger.info("放纱坐标"+str(number_3+1)+":"+str(put_point))
                    config.log.logger.info("放纱姿态"+str(number_3+1)+":"+str(put_euler))
                
                    current_vector = self.grab2(vector300,euler300,get_point,twice_euler10[0],put_point,put_euler,limitH1,limitH2)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                
                    action1 = 6
                    twice_euler.remove(twice_euler[0])
                    twice_euler10.remove(twice_euler10[0])
                    put_point[2] = put_point[2] - 20
                    SS102 = [put_point,put_euler]
                    self.grabs51.append(SS102)
                    location_put[2] = location_put[2]+187
                    self.grabs52.append(location_put)
                    number_3 += 1
                
            if action1 == 8:#看载台第N个纱锭放位
                if self.getStep() == False: 
                    if number_3  < len(get_point) and number_3  < len(put_point):
                        vector3 = [0,0,0]
                        euler3 =  { 'u':0, 'v':90, 'w':0}
                        current_vector = self.platform_place(vector300,euler300,vector3,euler3,config.limitH1,359)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        action1 = 5
                    else :
                        ccc = 0
                        action1 = 32

            if action1 == 32:
                if self.getStep() == False: 
                    if len(grabs) <= 0 :
                        ccc = 0
                    else:
                        ccc = 1
                    action1 = 999

            if action1 == 999:#看载台第N个纱锭放位
                if self.getStep() == False: 
                    if len(grabs) <= 0 :
                        ccc = 0
                    else:
                        ccc = 1
                    vector1_1 =Tmodule.Assembly(vector300,euler300)
                    a = {"vector300":vector300,"euler300":euler300}
                    # 相机偏移由 apply_calib/get_real_point 按 y/w 选组, 不再按象限改写
                    return a,ccc,number_3

    #从载台抓纱到纱勾动作组
    def platform_Yarn(self,vector,euler,yarn1,parameter3,project,materialID):
        """挂纱(SS)入口：逆解失败等运动故障时返回失败三元组 (False, 位姿, 错误码)"""
        try:
            return self._platform_Yarn_impl(vector,euler,yarn1,parameter3,project,materialID)
        except TaskCancelled:
            config.log.logger.info("platform_Yarn 因 RCS 取消而终止")
            self.last_cancelled = True
            self.links = []
            return False, {"vector300": np.array(vector, dtype=float), "euler300": dict(euler) if isinstance(euler, dict) else euler}, ERROR_CODE_CANCEL
        except MotionFault as mf:
            config.log.logger.info("platform_Yarn 因运动故障终止: " + str(mf.fault))
            self.last_motion_fault = dict(mf.fault) if isinstance(mf.fault, dict) else {'code': -1, 'explain': str(mf.fault)}
            self.motion_fault = None
            self.links = []
            a = {"vector300": np.array(vector, dtype=float), "euler300": dict(euler) if isinstance(euler, dict) else euler}
            code = ERROR_CODE_IK
            if isinstance(mf.fault, dict) and mf.fault.get('stage') not in (None, 'GetInverseKin'):
                try:
                    code = int(mf.fault.get('code', ERROR_CODE_IK))
                except (TypeError, ValueError):
                    code = ERROR_CODE_IK
            return False, a, code

    def _platform_Yarn_impl(self,vector,euler,yarn1,parameter3,project,materialID):
        action2 = 0
        while config.moveState != True:
            if self.motion_fault is not None:
                raise MotionFault(self.motion_fault)
            if self.cancel_evt.is_set():
                raise TaskCancelled()
        
            if action2 == 0:#初始化
                if self.getStep() == False: 
                    number_1 = 0
                    sc1 = []
                    number_3 = 0
                    number_5 = 0
                    number_5_1 = 0
                    number_5_2 = 0
                    number_5_3 = 0              # 上挂钩同位置重复识别次数
                    upperHook_samples = []      # 上挂钩多次识别结果缓存
                    action2 = 1
                    limitH1 = 9999999
                    limitH2 = parameter3+400
                    ssaoao = 0
                    self.sopso,locations = Sdatabase.Sdatabase(materialID)
                
            if action2 == 1:#识别二维码
                if self.getStep() == False: 
                    #vector2 = [-414,-374,888]
                    if number_5 == 0:
                        vector2 = [-500,-185,940]
                        config.log.logger.info("第1次识别二维码")   
                    elif number_5 == 1:
                        vector2 = [-450,-175,940]
                        config.log.logger.info("第2次识别二维码")   
                    else:
                        vector2 = [-550,-145,940]
                        config.log.logger.info("第3次识别二维码")   
                    euler2 =  { 'u':0, 'v':0, 'w':0}
                    if project['task']['endAddress'][0]['buffList'][0] not in [26, 27, 28, 29,30,31]:
                        current_vector = self.QR_code(vector,euler,vector2,euler2,limitH1,limitH2,parameter3)
                        print("QR_code")
                        print(project['task']['endAddress'][0]['buffList'])
                    else:
                        current_vector = self.QR_code_ts(vector,euler,vector2,euler2,limitH1,limitH2,parameter3)
                        print("QR_code_ts")
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    vector5 = []
                    euler5 = []
                    hooks2 = 0
                    hooks3 = 0
                    action2 = 100


            if action2 == 100:    #确认8个挂钩的位置
                if self.getStep() == False:
                    codes = []
                    errorCode = 0
                    for i in self.idantResult.Code:
                        code_vis = np.array([i.x,i.y,i.z])
                        code_real = self.cal.GetRealPoint(vector2,code_vis,euler2,self.camera_T)
                        codes.append(code_real)

                    bottomHook_twice_point = []
                    bottomHook_twice_euler = []
                    bottomHook_twice_1 = []
                    upperHook_twice_point = []
                    upperHook_twice_euler = []

                    fileName = '/home/jyagv/jyznrobot_ws/src/amr_robot/src/'+project['task']['endAddress'][0]['location']+'大圆机信息.txt'
                    #fileName = project['task']['endAddress'][0]['location']+'大圆机信息.txt'
                    code = DataMatrix()
                    result = code.readfile(fileName)
                    #print(result)

                    if result[0] == True:
                        print(result[1])
                    else: 
                        errorCode = result[1]
                        vector1_1 =Tmodule.Assembly(vector300,euler300)
                        a = {"vector300":vector300,"euler300":euler300}
                        return False,a,errorCode

                    DataMatrixInfo = result[1]
                    config.log.logger.info("数据参数"+":"+str(DataMatrixInfo))
                    DataMatrixLocation = self.idantResult.Code
                    targetHook = project['task']['endAddress'][0]['buffList']
                    result = code.getHookNumber(DataMatrixInfo,DataMatrixLocation,targetHook)
                    
                    print(DataMatrixInfo)
                    print(DataMatrixLocation)
                    print(targetHook)
                    config.log.logger.info("参数"+":"+str(result))

                    if result[0] == True:
                        print(result[0])
                        print(str(result[1]))
                        print(result[2])
                        print(result[3])                       
                        #useHook = result[3]
                    else:                    
                        errorCode = result[1]
                        vector1_1 =Tmodule.Assembly(vector300,euler300)
                        a = {"vector300":vector300,"euler300":euler300}
                        return False,a,errorCode

                    # 下挂钩视觉坐标合理性检查：偏差超阈值则换二维码识别位重拍（number_5 0→1→2），
                    # 最多3个位置；仍异常则终止，避免带着偏低/偏高的视觉坐标插入撞钩(10017)。
                    _z_bad = []
                    for _h in result[1]:
                        if _h.get('hootHype') == 'slanting':
                            _hid = int(_h.get('id', -1))
                            _bz = HOOK_START_Z_BASE.get(_hid)
                            if _bz is not None and 'start' in _h:
                                _dz = float(_h['start'][2]) - _bz
                                if abs(_dz) > HOOK_START_Z_TOL:
                                    _z_bad.append((_hid, round(float(_h['start'][2]), 1), _bz, round(_dz, 1)))
                    if _z_bad:
                        config.log.logger.info("下挂钩视觉坐标异常(基线容差{:.0f}mm): {} 当前二维码识别位序号={}/3".format(
                            HOOK_START_Z_TOL, _z_bad, number_5 + 1))
                        if number_5 < 2:
                            number_5 += 1
                            action2 = 1
                            config.log.logger.info("换位置重新识别二维码: 第{}次识别位".format(number_5 + 1))
                            continue
                        config.log.logger.info("!!! 换位置重拍3次后下挂钩视觉坐标仍异常: {} -> 终止挂纱，不带偏差硬插".format(_z_bad))
                        return False, {'vector300': vector300, 'euler300': euler300}, ERROR_CODE_IK

                    useHook = result[2]
                    #hookLoc = code.getFirstLocation(result[1],result[2])                    
                    #for i in result[3]:
                    #    useHook.append((i-1)%6)

                    self.upperHooks = []
                    self.bottomHooks = []
                    for i in result[3]:
                        hook_vis = np.array([i[0],i[1],i[2]])
                        hook_real = self.cal.GetRealPoint(vector2,hook_vis,euler2,self.camera_T)
                        self.bottomHooks.append(hook_real)

                    for i in result[4]:
                        hook_vis = np.array([i[0],i[1],i[2]])
                        hook_real = self.cal.GetRealPoint(vector2,hook_vis,euler2,self.camera_T)
                        self.upperHooks.append(hook_real)
                        print("参数253502020222")
                        print(self.upperHooks)
                    # 下挂钩按 hookList 里 slanting 挂钩的顺序一一对应，用于取文件第18列的Y修正
                    slantingHooks = [h for h in result[1] if h['hootHype'] == 'slanting']
                    for i in range (0,int(len(self.bottomHooks)/2)):
                        hook_long = self.bottomHooks[i*2+1]
                        hook_short = self.bottomHooks[i*2+0]
                        direction = hook_short - hook_long
                        v = math.atan2(direction[2],(direction[0]**2 + direction[1]**2)**0.5)/math.pi*180-90
                        w = math.atan2(direction[1],direction[0])/math.pi*180 +180
                        #w = math.atan2(direction[1],direction[0])/math.pi*180 
                        twice_euler = { 'u':0, 'v':v, 'w':w}
                        real_point = (self.bottomHooks[i*2] + self.bottomHooks[i*2+1])/2
                        #twice_point = self.cal.GetTwiceIdentPoint(real_point,self.camera_T,twice_euler,350)
                        twice_point = self.cal.GetTwiceIdentPoint2(real_point,self.camera_T,twice_euler,np.array([-70,0,370]))
                        yAdjust = slantingHooks[i].get('yAdjust', 0.0) if i < len(slantingHooks) else 0.0
                        if yAdjust:
                            twice_point[1] += yAdjust
                            config.log.logger.info(
                                "下挂钩{}首次识别位Y修正{:+.1f}(文件第18列) -> {}".format(
                                    slantingHooks[i]['id'], yAdjust, twice_point))
                        
                        bottomHook_twice_point.append(twice_point)
                        bottomHook_twice_euler.append(twice_euler)
                        bottomHook_twice_1.append(direction)
                        
                        vector13 = copy.deepcopy(twice_point)
                        euler13 = copy.deepcopy(twice_euler)
                        config.log.logger.info("挂钩二次识别坐标"+str(i)+":"+str(twice_point)+str(twice_euler))

                    # 上挂钩按 hookList 里 level 挂钩的顺序一一对应，用于取文件第18列的Y修正
                    levelHooks = [h for h in result[1] if h['hootHype'] == 'level']
                    for i in range (0,int(len(self.upperHooks)/2)):
                        hook_long = self.upperHooks[i*2+1]
                        hook_short = self.upperHooks[i*2+0]
                        direction = hook_short - hook_long
                        v = math.atan2(direction[2],(direction[0]**2 + direction[1]**2)**0.5)/math.pi*180-90
                        w = math.atan2(direction[1],direction[0])/math.pi*180 +180
                        twice_euler = { 'u':0, 'v':v, 'w':w}
                        real_point = (self.upperHooks[i*2] + self.upperHooks[i*2+1])/2
                        #twice_point = self.cal.GetTwiceIdentPoint(real_point,self.camera_T,twice_euler,350)
                        twice_point = self.cal.GetTwiceIdentPoint2(real_point,self.camera_T,twice_euler,np.array([-70,0,370]))
                        yAdjust = levelHooks[i].get('yAdjust', 0.0) if i < len(levelHooks) else 0.0
                        if yAdjust:
                            twice_point[1] += yAdjust
                            config.log.logger.info(
                                "上挂钩{}首次识别位Y修正{:+.1f}(文件第18列) -> {}".format(
                                    levelHooks[i]['id'], yAdjust, twice_point))
                        upperHook_twice_point.append(twice_point)
                        upperHook_twice_euler.append(twice_euler)
                        
                        vector13 = copy.deepcopy(twice_point)
                        euler13 = copy.deepcopy(twice_euler)
                        config.log.logger.info("挂钩二次识别坐标"+str(i)+":"+str(twice_point)+str(twice_euler))


                    bottomHook_vis = []
                    upperHook = []
                    action2 = 2
                    bottomHook = []

            if action2 == 2:#识别下方3个斜挂钩
                if self.getStep() == False: 
                    print("参数0000000000000")
                    print(bottomHook_twice_point)
                    print(bottomHook_twice_euler)
                    config.log.logger.info("挂钩二次识别坐标"+":"+str(bottomHook_twice_point)+str(bottomHook_twice_euler)) 
                    if bottomHook_twice_point == []:
                        action2 = 200
                    else :
                        if number_5_1 == 0:
                            vector3 = bottomHook_twice_point[hooks2]
                            euler3 =  bottomHook_twice_euler[hooks2]
                            vector3_2021 = copy.deepcopy(vector3)
                            euler3_2021 = copy.deepcopy(euler3)
                            #direction2 = bottomHook_twice_1[0]
                            #vector3,euler3,ss00s101 = self.cal.orbit_ident_point(direction2/2,self.camera_T,euler3, vector3,direction2,3)
                            config.log.logger.info("第1次识别斜挂钩")   
                        elif number_5_1 == 1:
                            direction2 = bottomHook_twice_1[0]
                            #vector3,euler3,ss00s101 = self.cal.orbit_ident_point(direction2/2,self.camera_T,euler3, vector3,direction2,3)
                            vector3[1] = vector3_2021[1] + 50
                            config.log.logger.info("第2次识别斜挂钩")   
                        else:
                            direction2 = bottomHook_twice_1[0]
                            vector3[1] = vector3_2021[1] + 20
                            #vector3,euler3,ss00s101 = self.cal.orbit_ident_point(direction2/2,self.camera_T,euler3, vector3,direction2,-3)
                            config.log.logger.info("第3次识别斜挂钩")  
                        
                        config.log.logger.info("挂钩二次识别坐标200"":"+str(vector3)+str(euler3))
                        vector3_2021 = copy.deepcopy(vector3)
                        euler3_2021 = copy.deepcopy(euler3)
                        if 'v' in euler3 and math.isnan(euler3['v']):  
                            if number_5 < 3: 
                                number_5 += 1
                                hookList = [] 
                                grabs = []
                                action2 = 1
                                print("参数11111111111111")
                            else:
                                hookList = [] 
                                grabs = []
                                bottomHook_twice_point = []
                                bottomHook_twice_euler = []
                                upperHook_twice_point = []
                                upperHook_twice_euler = []
                                bottomHook_twice_point.append(([-224.21552371, -152.21878957,  669.28195915]))
                                bottomHook_twice_euler.append({'u': 0, 'v': -118.70720388686294, 'w': 188.1301656574744})
                                upperHook_twice_point.append(([-40.23514044, 178.38787883, 800.28879715]))
                                upperHook_twice_euler.append({'u': 0, 'v': -94.5857796335916, 'w': 176.83357726723506})
                                action2 = 2
                                print("参数222222222222222222222")
                        else:
                            print("参数66666666666666666666666666666")
                            if  hooks2 == 0:                
                                if vector3[2] <=580:
                                    vector3[2] = 580 
                                current_vector = self.hooks_code1(vector300,euler300,vector3,euler3)
                                vector3_3 = copy.deepcopy(vector3)
                                print("参数333333333333333333")
                                #onfig.log.logger.info("上挂钩识别点位"+":"+str(vector3)+str(euler3))
                            else:
                                if vector3[2] <=580:
                                    vector3[2] = 580   
                                current_vector = self.hooks_code(vector300,euler300,vector3,euler3)
                                print("参数444444444444444444444444")

                            vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                            euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                            print("参数555555555555555555555555")
                            hooks2 += 1
                            hooks3 += 1
                            action2 = 3

            if action2 == 3:#记录3个挂钩数据
                if self.getStep() == False: 
                    for i in self.idantResult.BottomHook:
                        vis_hook = np.array([i.x,i.y,i.z])
                        hook_real = self.get_real_point(vector3, vis_hook, euler3)
                        bottomHook.append(hook_real)                   
                    if hooks2 < len(bottomHook_twice_point):
                        action2 = 2
                    elif len(bottomHook) == 0:
                        if number_5_1 < 3: 
                            number_5_1 += 1
                            action2 = 2
                        else:
                            config.log.logger.info("异常结束"+":"+str(project['task']['endAddress'][0]['buffList']))
                            ssaoao = 1
                            action2 = 203
                    else :
                        print(bottomHook)
                        action2 = 200
                        hooks2 = 0

            if action2 == 200:#识别2个水平上挂钩
                if self.getStep() == False: 
                    config.log.logger.info("挂钩二次识别坐标"+":"+str(upperHook_twice_point)+str(upperHook_twice_euler)) 
                    if upperHook_twice_point == []:
                        action2 = 202
                    else :
                        if number_5_2 == 0:
                            vector3 = upperHook_twice_point[hooks2]
                            euler3 =  upperHook_twice_euler[hooks2]
                            config.log.logger.info("第1次识别上挂钩")   
                        elif number_5_2 == 1:
                            vector3[1] = vector3[1] + 30
                            config.log.logger.info("第2次识别上挂钩")   
                        else:
                            vector3[1] = vector3[1] - 30
                            config.log.logger.info("第3次识别上挂钩") 

                        if  hooks3 == 0:     
                            if vector3[2] <=670:
                                vector3[2] = 670   
                            current_vector = self.hooks_code3(vector300,euler300,vector3,euler3)
                        else:
                            if vector3[2] <=670:
                                vector3[2] = 670   
                            current_vector = self.hooks_code2(vector300,euler300,vector3,euler3)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        hooks2 += 1
                        action2 = 201

            if action2 == 201:#记录相应上挂钩数据（同位置识别3次取平均）
                if self.getStep() == False: 
                    if len(self.idantResult.UpperHook) > 0:
                        sample = []
                        for i in self.idantResult.UpperHook:
                            vis_hook = np.array([i.x,i.y,i.z])
                            sample.append(self.get_real_point(vector3, vis_hook, euler3))
                        upperHook_samples.append(sample)
                        number_5_3 += 1

                    if 0 < number_5_3 < 3:
                        # 机器人不动，在同一位置再识别一次，累计3次
                        config.log.logger.info("上挂钩同位置重复识别第{}次".format(number_5_3 + 1))
                        self.ssqq01 = 0     # 防累计5次后视觉指令被置None而跳过
                        self.links = self.setLinks.links_visulIdent(Mode = 0x83,visualType = 0,ID = "VISUAL")
                        action2 = 201
                    else:
                        # 3次识别成功结果取平均
                        if len(upperHook_samples) > 0:
                            n = min(len(s) for s in upperHook_samples)
                            for k in range(n):
                                avg_point = np.mean([s[k] for s in upperHook_samples], axis=0)
                                upperHook.append(avg_point)
                            config.log.logger.info("上挂钩{}次识别平均坐标:{} -> {}".format(
                                len(upperHook_samples),
                                [s[0].tolist() for s in upperHook_samples],
                                np.array(upperHook[-n:]).tolist()))
                        number_5_3 = 0
                        upperHook_samples = []

                        if hooks2 < len(upperHook_twice_point):
                            action2 = 200
                            config.log.logger.info("上挂钩坐标"+":"+str(upperHook[-1]))
                        elif len(upperHook) == 0:
                            if number_5_2 < 3: 
                                number_5_2 += 1
                                action2 = 200
                            else:
                                config.log.logger.info("异常结束"+":"+str(project['task']['endAddress'][0]['buffList']))
                                ssaoao = 1
                                action2 = 203
                        else:
                            action2 = 202
                            config.log.logger.info("全部上挂钩坐标"+":"+str(upperHook))
                        
            if action2 == 202:
                code2 = [codes[0],codes[len(codes)-1]]
                self.bottomHooks2=self.cal.GetAllBelowVector(code2+bottomHook,280,300,90)
                siai1 = [1]
                if len(self.bottomHooks2) >= 2:
                    self.bottomHooks2 = self.bottomHooks2 + siai1
                self.bottomHooks = []
                hookList = []

                self.uppermHooks=self.cal.GetAllAboveVector(code2+upperHook,255,90)
                siai1 = [0]
                if len(self.uppermHooks) >= 2:
                    self.uppermHooks = self.uppermHooks + siai1
                self.bottomHooks = self.uppermHooks + self.bottomHooks2
                config.log.logger.info("全部挂纱坐标"+":"+str(self.bottomHooks))
                action2 = 203
                grabs = []    
                grabs1 = []
                    
            if action2 == 203:#有识别上纱锭时的额外过渡点
                if self.getStep() == False: 
                    poss = []
                    vector3_3 = {'x':-159.828,'y':-89.573,'z':-69.553,'u':-192.223,'v':108.702,'w':-184.475}
                    current_vector = self.Straight_to_the_point1(vector3_3)
                    vector300 = np.array([-446,-200,754])
                    euler300 = { 'u':19, 'v':-89, 'w':169}
                    if ssaoao == 0:
                        action2 = 4
                    else :
                        grabs = [] 
                        hookList = []
                        action2 = 996
                   
            if action2 == 4:#识别载台中的空/满（2个看点）
                if self.getStep() == False: 
                    if self.number_30  >= len(self.grabs50):
                        s20130 = 0
                        # 上纱一律走视觉识别(三次扫描), 不再使用 grabs52 预记录:
                        # 预记录存的是放置法兰坐标, 与纱锭实际落点/姿态不一致, 会导致二次识别拍空
                        if True:
                            if number_1 == 0:
                                vector6 = [-45,-650,540]
                                euler6 =  { 'u':0, 'v':90, 'w':-90}
                                config.log.logger.info("载台识别位(第1次): {} 姿态{}".format(vector6, euler6))
                                if project['task']['endAddress'][0]['buffList'][0] not in [26, 27, 28, 29,30,31]:
                                    current_vector = self.object_empty1(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3,730)
                                else:
                                    current_vector = self.object_empty1_ts(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3,730)
                                vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                                euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                            elif number_1 == 1:
                                vector6 = [-45,-500,540]
                                euler6 =  { 'u':0, 'v':90, 'w':-90}
                                config.log.logger.info("载台识别位(第2次): {} 姿态{}".format(vector6, euler6))
                                current_vector = self.object_full(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3,730)
                                vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                                euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                            else :
                                vector6 = [-45,-220,540]
                                euler6 =  { 'u':0, 'v':90, 'w':-90}
                                config.log.logger.info("载台识别位(第3次): {} 姿态{}".format(vector6, euler6))
                                current_vector = self.object_full(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3,730)
                                vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                                euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                            number_2 = 0
                            config.log.logger.info("全局纱锭所在位置sss1015"+":")
                            action2 = 5
                        else:
                            vector6 = [-45,-650,540]
                            euler6 =  { 'u':0, 'v':90, 'w':-90}
                            if project['task']['endAddress'][0]['buffList'][0] not in [26, 27, 28, 29,30,31]:
                                current_vector = self.object_empty100(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3)
                            else:
                                current_vector = self.object_empty100_ts(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3)
                            vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                            euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                            self.grabs50 = self.grabs52[::-1]
                            config.log.logger.info("全局纱锭所在位置sss1010"+":"+str(self.grabs50)+str(len(self.grabs50)))
                            config.log.logger.info("全局纱锭所在位置sss1012"+":"+str(self.grabs51)+str(len(self.grabs51)))
                            config.log.logger.info("全局纱锭所在位置sss1013"+":"+str(self.grabs52)+str(len(self.grabs52)))
                            action2 = 6
                    else :
                        vector6 = [-45,-650,540]
                        euler6 =  { 'u':0, 'v':90, 'w':-90}
                        if project['task']['endAddress'][0]['buffList'][0] not in [26, 27, 28, 29,30,31]:
                            current_vector = self.object_empty100(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3)
                        else:
                            current_vector = self.object_empty100_ts(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        s20130 = 1
                        action2 = 6
                
            if action2 == 5:#计算空位置所在坐标
                if self.getStep() == False: 
                    for i in self.idantResult.Grab:
                        grab_vis = np.array([i.x,i.y,i.z])
                        grab_real = self.get_real_point(vector6, grab_vis, euler6)
                        vector30 = [-29,-668]
                        config.log.logger.info("纱锭所在位置"+":"+str(grab_real))                                                                           
                        grabs.append(grab_real)

                    if number_1 < 2:
                        number_1 += 1
                        action2 = 4
                    else  :
                        self.grabs50 = self.cal.GetOneList(grabs,100)
                        self.number_30 = 0
                        vector3_3 = {'x':-97.034,'y':-38.785,'z':86.744,'u':-191.987,'v':36.127,'w':-170.269}
                        poss.append
                        current_vector = self.Straight_to_the_point1(vector3_3)
                        vector300 = np.array([-92,-920,396])
                        euler300 = { 'u':0, 'v':90, 'w':-90}
                        config.log.logger.info("全局纱锭所在位置"+":"+str(self.grabs50)+str(len(self.grabs50)))
                        action2 = 6
                    
            if action2 == 40:#识别载台中的空/满（2个看点）
                if self.getStep() == False: 
                    if number_1 == 0:
                        vector6 = [-45,-650,540]
                        euler6 =  { 'u':0, 'v':90, 'w':-90}
                        current_vector = self.object_full(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3,782)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    elif number_1 == 1:
                        vector6 = [-45,-450,540]
                        euler6 =  { 'u':0, 'v':90, 'w':-90}
                        current_vector = self.object_full(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3,782)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        
                    else :
                        vector6 = [-45,-259,540]
                        euler6 =  { 'u':0, 'v':90, 'w':-90}
                        current_vector = self.object_full(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3,782)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    number_2 = 0
                    action2 = 50
                
            if action2 == 50:#计算空位置所在坐标
                if self.getStep() == False: 
                    for i in self.idantResult.Grab:
                        grab_vis = np.array([i.x,i.y,i.z])
                        grab_real = self.get_real_point(vector6, grab_vis, euler6)
                        vector30 = [-29,-668]
                        config.log.logger.info("纱锭所在位置"+":"+str(grab_real))                                                                           
                        
                        grabs.append(grab_real)

                    if number_1 < 2:
                        number_1 += 1
                        action2 = 40
                    else  :
                        self.grabs50 = self.cal.GetOneList(grabs,100)
                        self.number_30 = 0
                        vector3_3 = {'x':-97.034,'y':-38.785,'z':86.744,'u':-191.987,'v':36.127,'w':-170.269}
                        poss.append
                        current_vector = self.Straight_to_the_point1(vector3_3)
                        vector300 = np.array([-92,-920,396])
                        euler300 = { 'u':0, 'v':90, 'w':-90}
                        config.log.logger.info("全局纱锭所在位置"+":"+str(self.grabs50)+str(len(self.grabs50)))
                        action2 = 60
                    
            if action2 == 6:#识别单个纱锭
                if self.getStep() == False: 
                    if number_3  < len(useHook):
                        if self.number_30  < len(self.grabs50):
                            vector30 = [-29,-668]
                            
                            if self.grabs50[self.number_30][1] > vector30[1]:
                                if self.grabs50[self.number_30][0] < vector30[0]:
                                    euler7 = { 'u':0, 'v':90, 'w':-180}
                                else:
                                    euler7 = { 'u':0, 'v':90, 'w':0}
                            else:
                                euler7 = { 'u':0, 'v':90, 'w':-90}
                                
                            vector8 = self.get_twice_point(self.grabs50[self.number_30], euler7, 400)
                            config.log.logger.info("纱锭识别位置"+":"+str(vector8))
                            config.log.logger.info("纱锭识别位置集群"+":"+str(self.grabs50))
                            if self.sopso["type"] == 1:
                                vector8[0] = vector8[0]
                                vector8[2] = vector8[2] +250
                                vector8[1] = vector8[1] - 30

                            current_vector = self.single_yarn(vector300,euler300,vector8,euler7,limitH1,limitH2)
                            vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                            euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                            action2 = 7
                        else:
                            number_1 = 0
                            action2 = 40
                    else :
                        action2 = 998

            if action2 == 60:#识别单个纱锭
                if self.getStep() == False: 
                    if number_3  < len(useHook):
                        if self.number_30  < len(self.grabs50):
                            vector30 = [-29,-668]
                            if self.grabs50[self.number_30][1] > vector30[1]:
                                if self.grabs50[self.number_30][0] < vector30[0]:
                                    euler7 = { 'u':0, 'v':90, 'w':-180}
                                else:
                                    euler7 = { 'u':0, 'v':90, 'w':0}
                            else:
                                euler7 = { 'u':0, 'v':90, 'w':-90}
                                
                            vector8 = self.get_twice_point(self.grabs50[self.number_30], euler7, 400)
                            config.log.logger.info("纱锭识别位置"+":"+str(vector8))
                            config.log.logger.info("纱锭识别位置集群"+":"+str(self.grabs50))
                            vector8[2] = vector8[2] +80

                            current_vector = self.single_yarn(vector300,euler300,vector8,euler7,limitH1,limitH2)
                            vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                            euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                            action2 = 7
                        else:
                            number_1 = 0
                            action2 = 998
                    else :
                        action2 = 998
                        
            if action2 == 7:#上纱动作
                if self.getStep() == False: 
                    if len(self.idantResult.Grab) == 0:
                        # 该点未识别到纱锭, 跳过这个位置继续下一个, 避免 Grab[0] 越界
                        config.log.logger.info("上纱: 该位置未识别到纱锭, 跳过 number_30={}".format(self.number_30))
                        self.number_30 += 1
                        action2 = 6
                    elif  number_3  < len(useHook): 
                        if len(self.bottomHooks) > number_3*3:

                            euler11 = euler7
                            i = self.idantResult.Grab[0]
                            grab_vis = np.array([i.x,i.y,i.z])
                            grab_real = self.get_real_point(vector8, grab_vis, euler7)
                            if self.sopso["type"] == 1:
                                euler11['v'] = euler11['v'] - 90
                            # 夹爪偏移按 y/w 选组, 不再按 w 临时改写
                            grab_point = self.get_pinch_point(grab_real, euler11)
                            if len(self.grabs51) > 0:
                                grab_point[2] = self.grabs51[len(self.grabs51) - 1][0][2]
                                del self.grabs51[-1]
                                del self.grabs52[-1]
                                self.grabs30 -= 1
                            #grab_point[2] = 220
                            # grab_point[2] = 110#12.21
                            grab_point[2] = 100#12.21
                            #grab_point[2] = 142

                            hook_long = self.bottomHooks[number_3*3]
                            hook_short = self.bottomHooks[number_3*3+1]
                            direction = hook_short - hook_long
                            v = math.atan2(-direction[2],(direction[0]**2 + direction[1]**2)**0.5)/math.pi*180
                            w = math.atan2(direction[1],direction[0])/math.pi*180
                            if self.sopso["type"] == 1:
                                grab_euler = { 'u':0, 'v':v, 'w':w+90}
                            else:
                                grab_euler = { 'u':0, 'v':v, 'w':w}

                            if project['task']['endAddress'][0]['buffList'][0] not in [26, 27, 28, 29,30,31]:
                                if project['task']['endAddress'][0]['buffList'][0] in [24, 42, 6, 60]:
                                    self.clamp_T2 = np.array([342.37762647, 0.5084193 , 115.37275631]) #夹爪偏移
                                    t2_long = self.clamp_T2.copy()   # 过渡点(长端)夹爪偏移, 供倾转保护保持夹持点不变
                                    gua_long = self.cal.GetThePinchPoint(hook_long,grab_euler,self.clamp_T2)
                                    self.clamp_T2 = np.array([282.37762647, 0.5084193 , 115.37275631]) #夹爪偏移
                                    gua_short = self.cal.GetThePinchPoint(hook_short,grab_euler,self.clamp_T2)
                                else:
                                    self.clamp_T2 = np.array([342.37762647, 0.5084193 , 115.37275631]) #夹爪偏移（x,y,z(上减下加)）
                                    # self.clamp_T2 = np.array([342.37762647, -0.5084193 , 115.37275631]) #夹爪偏移（x,y,z(上减下加)）gui
                                    t2_long = self.clamp_T2.copy()
                                    gua_long = self.cal.GetThePinchPoint(hook_long,grab_euler,self.clamp_T2)
                                    self.clamp_T2 = np.array([312.37762647, 0.5084193 , 115.37275631]) #夹爪偏移
                                    # self.clamp_T2 = np.array([302.37762647, -1.5084193 , 115.37275631]) #夹爪偏移 gui
                                    gua_short = self.cal.GetThePinchPoint(hook_short,grab_euler,self.clamp_T2)
                            else:
                                # 26~31 特殊组：
                                #   上挂钩(level)：长端 clamp_T2_long 改为与其它上挂钩相同的 342.37762647（原352.377）；短端保持342.377不变。
                                #   下挂钩(slanting)：长端仍352.377、短端322.377（与长端差30），最终直线进给=210+30-20=220mm，与其它下挂钩一致。
                                if self.bottomHooks[number_3*3+2] != 0:
                                    self.clamp_T2 = np.array([352.37762647, 0.5084193 , 115.37275631]) #下钩长端偏移
                                else:
                                    self.clamp_T2 = np.array([342.37762647, 0.5084193 , 115.37275631]) #上钩长端偏移(与其它上钩相同)
                                t2_long = self.clamp_T2.copy()
                                gua_long = self.cal.GetThePinchPoint(hook_long,grab_euler,self.clamp_T2)
                                if self.bottomHooks[number_3*3+2] != 0:
                                    self.clamp_T2 = np.array([322.37762647, 0.5084193 , 115.37275631]) #下钩短端偏移
                                else:
                                    self.clamp_T2 = np.array([342.37762647, 0.5084193 , 115.37275631]) #上钩短端偏移(未改)
                                gua_short = self.cal.GetThePinchPoint(hook_short,grab_euler,self.clamp_T2)
                                
                            # 挂钩插入深度修正：只改最终挂点 gua_short（沿 hook_long->hook_short 方向）
                            hook_kind = 'slanting' if self.bottomHooks[number_3*3+2] != 0 else 'level'
                            gua_short, insert_info = self.hook_insert_target(
                                hook_long, hook_short, gua_short, hook_kind,
                                hook_id=useHook[number_3] if number_3 < len(useHook) else None)
                            config.log.logger.info(
                                "挂钩插入深度[{}]: 类型={} 两点轴距={:.1f}mm 修正={:+.1f}mm 挂点距hook_long={:.1f}mm".format(
                                    number_3, insert_info['kind'], insert_info['axis_len'],
                                    insert_info['bias'], insert_info['depth_from_long']))

                            # 下挂钩(slanting)横向补偿：仅下挂钩把过渡点与最终挂点整体沿世界 Y 平移，上挂钩不偏移
                            gua_long, gua_short, hang_offset_y = self.apply_hook_hang_offset(gua_long, gua_short, hook_kind)
                            config.log.logger.info(
                                "下挂钩横向补偿[{}]: 类型={} 世界Y偏移={:+.1f}mm -> gua_long={} gua_short={}".format(
                                    number_3, hook_kind, hang_offset_y, np.round(gua_long, 2).tolist(), np.round(gua_short, 2).tolist()))

                            # 上挂前过渡点(长端)X左移（现场调整，默认55mm）
                            gua_long[0] += HOOK_APPROACH_SHIFT_X
                            # B(倾转版): 过渡点腕心超限时，保持夹持点(纱锭)在世界坐标不动，只把过渡姿态绕夹持点倾转小角度使腕心可达；
                            # 终点 gua_short、挂纱姿态 grab_euler、插入深度均不变，避免内移把纱锭带到离挂钩太近
                            approach_euler = dict(grab_euler)
                            gua_long, approach_euler, reach_info = self.tilt_approach_pose(gua_long, gua_short, grab_euler, t2_long)
                            config.log.logger.info(
                                "挂钩过渡点可达性[{}]: 类型={} 原腕心距肩={:.1f}mm -> 新腕心距肩={:.1f}mm (可达上限{:.1f}mm, 倾转{:.2f}°, c2={:.4f}) 夹持点保持原位; 过渡法兰={} 过渡姿态={}".format(
                                    number_3, hook_kind, reach_info['orig_dist'], reach_info['dist'],
                                    ARM_L1 + ARM_L2 - ARM_REACH_MARGIN, reach_info['theta'], reach_info['c2'],
                                    np.round(gua_long, 2).tolist(), {k: round(v, 3) for k, v in approach_euler.items()}))
                            if not reach_info['ok']:
                                config.log.logger.info(
                                    "挂钩过渡点/挂点不可达[{}]: 过渡点腕心距={:.1f}mm 挂点腕心距={:.1f}mm 上限={:.1f}mm -> 放弃本次挂纱并返回错误码{}".format(
                                        number_3, reach_info['orig_dist'], reach_info.get('short_dist', -1.0),
                                        ARM_L1 + ARM_L2 - ARM_REACH_MARGIN, ERROR_CODE_IK))
                                a = {"vector300": vector300, "euler300": euler300}
                                return False, a, ERROR_CODE_IK

                            config.log.logger.info("抓纱坐标"+str(number_3)+":"+str(grab_point))
                            config.log.logger.info("抓纱姿态"+str(number_3)+":"+str(euler11))
                            config.log.logger.info("过渡坐标"+str(number_3)+":"+str(gua_long))
                            config.log.logger.info("过渡姿态"+str(number_3)+":"+str(approach_euler))
                            config.log.logger.info("上挂坐标"+str(number_3)+":"+str(gua_short))
                            config.log.logger.info("上挂姿态"+str(number_3)+":"+str(grab_euler))
                            
                            if self.bottomHooks[number_3*3+2] == 0:
                                 if project['task']['endAddress'][0]['buffList'][0] in [26, 27, 28, 29,30,31]:
                                      # 上行段末端过渡点X偏移按当前实际钩号useHook[number_3]判断：仅26/28/30传−20，其它钩传0(原路径)
                                      prehook_x = float(PREHOOK_X_BY_HOOK.get(int(useHook[number_3]), 0.0)) if hook_kind == 'level' else 0.0
                                      if abs(prehook_x) > 1e-9:
                                          config.log.logger.info("上钩上行段末端过渡点X偏移[{}]: 钩号={} 世界X偏移={:+.1f}mm -> vector6.x={:.3f}".format(
                                              number_3, useHook[number_3], prehook_x, round(-317.397 + prehook_x, 3)))
                                      current_vector = self.grab1_ts(vector300,euler300,grab_point,euler11,gua_long,approach_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3,prehook_x)
                                 else:
                                      current_vector = self.grab1(vector300,euler300,grab_point,euler11,gua_long,approach_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3)
                            else:
                                 if project['task']['endAddress'][0]['buffList'][0] in [2,3,4,5,6,24,23,22,21,20,42,41,40,39,38,60,59,58,57,56]:
                                      current_vector = self.grab1_ts2(vector300,euler300,grab_point,euler11,gua_long,approach_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3)
                                 else:
                                      current_vector = self.grab1_ts1(vector300,euler300,grab_point,euler11,gua_long,approach_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3)
                            derVector =np.array(((np.mat(self.RotationMatrix)).I)@(hook_long - hook_short))[0]
                            #code.saveAangle(fileName,derVector,useHook[number_3])#记录挂钩数据                        
                            self.vector1000.append(grab_point)
                            self.vector1001.append(gua_long)
                            self.euler1000.append(approach_euler)
                            self.vector1002.append(gua_short)
                            

                            config.SingleSpindle = np.array([0,0,0])
                        
                            vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                            euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                            hookList.append(useHook[number_3])
                            self.number_30 += 1
                            number_3 += 1
                            
                            action2 = 6
                        else :
                            action2 = 999
                    else :
                        action2 = 999
                        
            if action2 == 71:#上纱动作
                if self.getStep() == False: 
                    if  number_3  < len(useHook) and len(self.grabs51)> 0: 
                        if len(self.bottomHooks) > number_3*2:

                            s0101 = self.grabs51[len(self.grabs51) - 1]
                            euler11 = s0101[1]
                            grab_point = s0101[0]
                            

                            hook_long = self.bottomHooks[number_3*2]
                            hook_short = self.bottomHooks[number_3*2+1]
                            direction = hook_short - hook_long
                            v = math.atan2(-direction[2],(direction[0]**2 + direction[1]**2)**0.5)/math.pi*180
                            w = math.atan2(direction[1],direction[0])/math.pi*180
                            if self.sopso["type"] == 1:
                                grab_euler = { 'u':0, 'v':v, 'w':w+90}
                            else:
                                grab_euler = { 'u':0, 'v':v, 'w':w}

                            if project['task']['endAddress'][0]['buffList'][0] not in [34,35]:
                                self.clamp_T2 = np.array([322.37762647, 10.5084193 , 116.37275631]) #夹爪偏移
                            else:
                                self.clamp_T2 = np.array([322.37762647, 45.5084193 , 116.37275631]) #夹爪偏移
                            t2_long = self.clamp_T2.copy()
                            gua_long = self.cal.GetThePinchPoint(hook_long,grab_euler,self.clamp_T2)
                            gua_short = self.cal.GetThePinchPoint(hook_short,grab_euler,self.clamp_T2)

                            # 下挂钩横向补偿（缓存路径，同样处理；此路径已不使用）
                            hook_kind_71 = 'slanting' if (len(self.bottomHooks) > number_3*2+2 and self.bottomHooks[number_3*2+2] != 0) else 'level'
                            gua_long, gua_short, hang_offset_y = self.apply_hook_hang_offset(gua_long, gua_short, hook_kind_71)
                            # 上挂前过渡点(长端)X左移（现场调整，默认55mm；此缓存路径已不使用）
                            gua_long[0] += HOOK_APPROACH_SHIFT_X
                            # B(倾转版): 过渡点可达性处理（缓存路径，同样处理）
                            gua_long, approach_euler, reach_info = self.tilt_approach_pose(gua_long, gua_short, grab_euler, t2_long)
                            config.log.logger.info(
                                "挂钩过渡点可达性(缓存路径)[{}]: 原腕心距肩={:.1f}mm -> 新腕心距肩={:.1f}mm 倾转{:.2f}°".format(
                                    number_3, reach_info['orig_dist'], reach_info['dist'], reach_info['theta']))
                            if not reach_info['ok']:
                                a = {"vector300": vector300, "euler300": euler300}
                                return False, a, ERROR_CODE_IK
                            config.log.logger.info("抓纱坐标"+str(number_3)+":"+str(grab_point))
                            config.log.logger.info("抓纱姿态"+str(number_3)+":"+str(euler11))
                            config.log.logger.info("过渡坐标"+str(number_3)+":"+str(gua_long))
                            config.log.logger.info("过渡姿态"+str(number_3)+":"+str(approach_euler))
                            config.log.logger.info("上挂坐标"+str(number_3)+":"+str(gua_short))
                            config.log.logger.info("上挂姿态"+str(number_3)+":"+str(grab_euler))

                            if project['task']['endAddress'][0]['buffList'][0] not in [26, 27, 28, 29,30,31]:
                                current_vector = self.grab1(vector300,euler300,grab_point,euler11,gua_long,approach_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3)
                            else:
                                current_vector = self.grab1_ts(vector300,euler300,grab_point,euler11,gua_long,approach_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3)
                            derVector =np.array(((np.mat(self.RotationMatrix)).I)@(hook_long - hook_short))[0]
                            #code.saveAangle(fileName,derVector,useHook[number_3])#记录挂钩数据                        
                            self.vector1000.append(grab_point)
                            self.vector1001.append(gua_long)
                            self.euler1000.append(grab_euler)
                            self.vector1002.append(gua_short)
                            self.grabs30 -= 1
                            
                            config.SingleSpindle = np.array([0,0,0])
                        
                            vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                            euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                            hookList.append(useHook[number_3])
                            self.number_30 += 1
                            number_3 += 1
                            
                            del self.grabs51[-1]
                            config.log.logger.info("上纱剩余纱锭"+":"+str(self.grabs51))
                            action2 = 72
                        else :
                            action2 = 999
                    else :
                        action2 = 999
                        
            if action2 == 72:#识别单个纱锭
                if self.getStep() == False: 
                    if number_3  < len(useHook):
                        s01012 = copy.deepcopy(self.grabs51[len(self.grabs51) - 1])
                        euler7 = s01012[1]
                        vector8 = s01012[0]
                        vector8[2] = 400
                        config.log.logger.info("纱锭识别位置"+":"+str(vector8))
                        config.log.logger.info("纱锭识别位置集群"+":"+str(self.grabs50))
                        current_vector = self.Straight_to_the_point(vector8,euler7)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        action2 = 71
                    else:
                        action2 = 999

            if action2 == 997:#识别载台中的空/满（2个看点）
                if self.getStep() == False: 
                    vector6 = [-45,-650,540]
                    euler6 =  { 'u':0, 'v':90, 'w':-90}
                    if project['task']['endAddress'][0]['buffList'][0] not in [26, 27, 28, 29,30,31]:
                        current_vector = self.object_empty100(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3)
                    else:
                        current_vector = self.object_empty100_ts(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    action2 = 998
                    
            if action2 == 996:#识别载台中的空/满（2个看点）
                if self.getStep() == False: 
                    vector6 = [-45,-650,540]
                    euler6 =  { 'u':0, 'v':90, 'w':-90}
                    if project['task']['endAddress'][0]['buffList'][0] not in [26, 27, 28, 29,30,31]:
                        current_vector = self.object_empty100(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3)
                    else:
                        current_vector = self.object_empty100_ts(vector300,euler300,vector6,euler6,limitH1,limitH2,parameter3)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    action2 = 999

            if action2 == 998:#异常结束
                if self.getStep() == False: 
                    vector1_1 = []
                    vector1_1 =Tmodule.Assembly(vector300,euler300)
                    a = {"vector300":vector300,"euler300":euler300}
                    hookList2 = sorted(hookList)
                    return True,a,hookList2,len(grabs)-len(hookList2)
                    config.log.logger.info("异常结束")
            
            if action2 == 999:#正常结束
                if self.getStep() == False: 
                    vector1_1 =Tmodule.Assembly(vector300,euler300)
                    a = {"vector300":vector300,"euler300":euler300}
                    hookList2 = sorted(hookList)
                    return True,a,hookList2,len(grabs)-len(hookList2)
                    config.log.logger.info("正常结束")


    #从纱架抓纱到载盘
    def Yarn_platform(self,vector300,euler300,yarn1,parameter3,project,materialID):
        """下纱(XX)入口：逆解失败等运动故障时返回失败五元组 (False, 位姿, 错误码, 0, 0)"""
        try:
            return self._Yarn_platform_impl(vector300,euler300,yarn1,parameter3,project,materialID)
        except TaskCancelled:
            config.log.logger.info("Yarn_platform 因 RCS 取消而终止")
            self.last_cancelled = True
            self.links = []
            return False, {"vector300": np.array(vector300, dtype=float), "euler300": dict(euler300) if isinstance(euler300, dict) else euler300}, ERROR_CODE_CANCEL, 0, 0
        except MotionFault as mf:
            config.log.logger.info("Yarn_platform 因运动故障终止: " + str(mf.fault))
            self.last_motion_fault = dict(mf.fault) if isinstance(mf.fault, dict) else {'code': -1, 'explain': str(mf.fault)}
            self.motion_fault = None
            self.links = []
            a = {"vector300": np.array(vector300, dtype=float), "euler300": dict(euler300) if isinstance(euler300, dict) else euler300}
            code = ERROR_CODE_IK
            if isinstance(mf.fault, dict) and mf.fault.get('stage') not in (None, 'GetInverseKin'):
                try:
                    code = int(mf.fault.get('code', ERROR_CODE_IK))
                except (TypeError, ValueError):
                    code = ERROR_CODE_IK
            return False, a, code, 0, 0

    def _Yarn_platform_impl(self,vector300,euler300,yarn1,parameter3,project,materialID):
        action3 = 0
        while config.moveState != True:
            if self.motion_fault is not None:
                raise MotionFault(self.motion_fault)
            if self.cancel_evt.is_set():
                raise TaskCancelled()

            if action3 == 0:#初始化
                if self.getStep() == False: 
                    number_1 = 0
                    grabs = []
                    number_3 = 0
                    number_4 = yarn1
                    locations = []
                    action3 = 1
                    limitH1 = 9999999
                    limitH2 = parameter3+250
                    self.sopso,locations = Sdatabase.Sdatabase(materialID)

            if action3 == 1:#识别载台中的空/满（2个看点）
                if self.getStep() == False: 
                    if number_1 == 0:
                        vector1 = [-45,-570,540]
                        euler1 =  { 'u':0, 'v':90, 'w':-90}
                        current_vector = self.object_empty(vector300,euler300,vector1,euler1,limitH1,limitH2,parameter3)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    else :
                        vector1 = [-45,-321,540]
                        euler1 =  { 'u':0, 'v':90, 'w':-90}
                        current_vector = self.object_empty(vector300,euler300,vector1,euler1,limitH1,limitH2,parameter3)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    number_2 = 0
                    action3 = 2
                
            if action3 == 2:#计算空位置所在坐标
                if self.getStep() == False: 
                    
                    for i in self.idantResult.Location:
                        location_vis = np.array([i.x,i.y,i.z])
                        location_real = self.get_real_point(vector1, location_vis, euler1)
                        locations.append(location_real)
                        config.log.logger.info("放置位置法兰盘"+":"+str(location_real)) 
                        config.log.logger.info("放置识别点与偏移"+":"+str(vector1)+str(location_vis)) 
                    if number_1 == 0:
                        action3 = 1
                        number_1 += 1
                    else :
                        locations = self.cal.GetOneList(locations,100)
                        config.log.logger.info("放置点"+":"+str(vector1)+str(locations)) 
                        action3 = 3
                
            if action3 == 3:#识别二维码
                if self.getStep() == False: 
                    vector3 = [-500,46,841]
                    euler3 =  { 'u':0, 'v':0, 'w':0}
                    current_vector = self.QR_code(vector300,euler300,vector3,euler3,limitH1,limitH2,parameter3)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    action3 = 100

            if action3 == 100:
                if self.getStep() == False: 
                    codes = []
                    for i in self.idantResult.Code:
                        code_vis = np.array([i.x,i.y,i.z])
                        code_real = self.get_real_point(vector3, code_vis, euler3)
                        codes.append(code_real)

                    #upHook = []
                    #for i in self.idantResult.UpperHook:
                    #    hook_vis = np.array([i.x,i.y,i.z])
                    #    hook_real = self.get_real_point(vector3, hook_vis, euler3)
                    #    upHook.append(hook_real)

                    #bottomHook = []
                    #for i in self.idantResult.BottomHook:
                    #    hook_vis = np.array([i.x,i.y,i.z])
                    #    hook_real = self.get_real_point(vector3, hook_vis, euler3)
                    #    bottomHook.append(hook_real)

                    #self.bottomHooks=self.cal.GetAllBelowVector(codes+upHook,250,85,400)
                    

                    #bottomHook_twice_point = []
                    #bottomHook_twice_euler = []

                    bottomHook_twice_point = []
                    bottomHook_twice_euler = []
                    fileName = '/home/jyagv/jyznrobot_ws/src/amr_robot/src/'+project['task']['startAddress'][0]['location']+'大圆机信息.txt'
                    #fileName = project['task']['startAddress'][0]['location']+'大圆机信息.txt'
                    code = DataMatrix()
                    result = code.readfile(fileName)
                    #print(result)

                    if result[0] == True:
                        print(result[1])
                    else: 
                        errorCode = result[1]
                        vector1_1 =Tmodule.Assembly(vector300,euler300)
                        a = {"vector300":vector300,"euler300":euler300}
                        return False,a,errorCode

                    DataMatrixInfo = result[1]
                    DataMatrixLocation = self.idantResult.Code
                    targetHook = project['task']['startAddress'][0]['buffList']
                    result = code.getHookNumber(DataMatrixInfo,DataMatrixLocation,targetHook)

                    if result[0] == True:
                        print(result[0])
                        print(str(result[1]))
                        print(result[2])
                        print(result[3])                       
                        #useHook = result[3]
                    else:                    
                        errorCode = result[1]
                        vector1_1 =Tmodule.Assembly(vector300,euler300)
                        a = {"vector300":vector300,"euler300":euler300}
                        return False,a,errorCode

                    #hookLoc = code.getFirstLocation(result[1],result[2])


                    useHook = result[2]
                    #for i in result[3]:
                    #    useHook.append((i-1)%6)

                    self.bottomHooks = []

                    for i in result[4]+result[3]:
                        hook_vis = np.array([i[0],i[1],i[2]])
                        hook_real = self.get_real_point(vector3, hook_vis, euler3)
                        self.bottomHooks.append(hook_real)

                    for i in range (0,int(len(self.bottomHooks)/2)):
                        hook_long = self.bottomHooks[i*2+1]
                        hook_short = self.bottomHooks[i*2+0]
                        direction = hook_short - hook_long
                        v = math.atan2(-direction[2],(direction[0]**2 + direction[1]**2)**0.5)/math.pi*180
                        w = math.atan2(direction[1],direction[0])/math.pi*180
                        twice_euler = { 'u':0, 'v':v, 'w':w}
                        real_point = self.bottomHooks[i*2+1]
                        twice_point = self.cal.GetTwiceIdentPoint2(hook_short,self.camera_T,twice_euler,np.array([0,-50,580]))
                        bottomHook_twice_point.append(twice_point)
                        bottomHook_twice_euler.append(twice_euler)
                        config.log.logger.info("抓纱精定位"+str(i)+":"+str(twice_point)+str(twice_euler))                    
                    hookList =[]
                    action3 = 4

            if action3 == 4:#识别空纱抓取点
                if self.getStep() == False: 

                    vector4 = bottomHook_twice_point[number_3] #抓纱精定位位置
                    euler4 =  bottomHook_twice_euler[number_3] #抓纱精定位姿态

                    current_vector = self.single_yarn2(vector4,euler4)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    action3 = 5
                
            if action3 == 5:#抓放动作
                if self.getStep() == False: 

                    i = self.idantResult.Grab[0]
                    grab_vis = np.array([i.x,i.y,i.z])
                    grab_real = self.get_real_point(vector4, grab_vis, euler4)
                    self.apply_calib(grab_real[1], euler4)
                    grab_point1 = self.cal.GetThePinchPoint(grab_real,euler4,self.clamp_T1)
                    grab_point2 = self.cal.GetThePinchPoint(grab_real,euler4,self.clamp_T1)

                    vector_put = locations[number_4]
                    vector30 = [-29,-648]
                    if vector_put[1] > vector30[1]:
                        if vector_put[0] < vector30[0]:
                            put_euler = { 'u':0, 'v':90, 'w':-180}
                        else:
                            put_euler = { 'u':0, 'v':90, 'w':0}
                    else:
                        put_euler = { 'u':0, 'v':90, 'w':-90}
                            
                    put_point = self.get_pinch_point(vector_put, put_euler)
                    put_point[2] = put_point[2] + 15
                    
                    vector10 = [-230.6,-636.0,93]
                    euler2 = { 'u':0, 'v':90, 'w':0}
                    

                    config.log.logger.info("放纱坐标"+str(number_3+1)+":"+str(put_point))
                    config.log.logger.info("放纱姿态"+str(number_3+1)+":"+str(put_euler))
                    config.log.logger.info("过渡坐标"+str(number_3+1)+":"+str(grab_point1))
                    config.log.logger.info("取纱坐标"+str(number_3+1)+":"+str(grab_point2))
                    config.log.logger.info("取纱姿态"+str(number_3+1)+":"+str(euler4))

                    current_vector = self.discharge1(grab_point1,euler4,grab_point2,euler4,put_point,put_euler,vector10,euler2,put_point,euler2,limitH1,limitH2,parameter3)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    hookList.append(useHook[number_3])
                    number_3 += 1
                    number_4 += 1
                    action3 = 7
                
            if action3 == 6:#识别下一个放置位
                if self.getStep() == False: 
                    if number_3  < len(self.vector1001) and number_3  <= len(useHook):
                        #vector6 = [0,0,0]
                        #euler6 =  { 'u':0, 'v':90, 'w':0}
                        #current_vector = self.recovery(vector300,euler300,vector6,euler6,limitH1,limitH2)
                        #vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        #euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        action3 = 7
                    else :
                        action3 = 999
                    
            if action3 == 7:#识别下一个抓纱点
                if self.getStep() == False: 
                  print(len(self.vector1001))
                  if number_3-1  < len(vector_put) and number_3  < len(useHook):
                      vector4 = bottomHook_twice_point[number_3] #抓纱精定位位置
                      euler4 =  bottomHook_twice_euler[number_3] #抓纱精定位姿态                      
                      
                      current_vector = self.single_yarn1(vector300,euler300,vector4,euler4,limitH1,limitH2,parameter3)
                      vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                      euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                      action3 = 5
                  else :
                      action3 = 999
                    
            if action3 == 999:#结束动作组
                if self.getStep() == False: 
                    #vector1_1 =Tmodule.Assembly(vector300,euler300)
                    #a = {"vector300":vector300,"euler300":euler300}
                    #print("结束动作组")
                    #return a
                    a = {"vector300":vector300,"euler300":euler300}
                    hookList2 = sorted(hookList)
                    #for i in targetHook:
                    #    for j in hookList:
                    #        if (i-1) % 6 == j:
                    #            hookList2.append(i)
                    return True,a,hookList2,len(hookList2),number_4
            
    #从载盘抓纱到托盘
    def platform_tray(self,vector300,euler300,yarn1,parameter3,materialID):
        """载台->托盘入口：逆解失败等运动故障时返回当前位姿字典"""
        try:
            return self._platform_tray_impl(vector300,euler300,yarn1,parameter3,materialID)
        except TaskCancelled:
            config.log.logger.info("platform_tray 因 RCS 取消而终止")
            self.last_cancelled = True
            self.links = []
            return {"vector300": np.array(vector300, dtype=float), "euler300": dict(euler300) if isinstance(euler300, dict) else euler300}
        except MotionFault as mf:
            config.log.logger.info("platform_tray 因运动故障终止: " + str(mf.fault))
            self.last_motion_fault = dict(mf.fault) if isinstance(mf.fault, dict) else {'code': -1, 'explain': str(mf.fault)}
            self.motion_fault = None
            self.links = []
            return {"vector300": np.array(vector300, dtype=float), "euler300": dict(euler300) if isinstance(euler300, dict) else euler300}

    def _platform_tray_impl(self,vector300,euler300,yarn1,parameter3,materialID):
        action4 = 0
        while config.moveState != True:
            if self.motion_fault is not None:
                raise MotionFault(self.motion_fault)
            if self.cancel_evt.is_set():
                raise TaskCancelled()

            if action4 == 0:#初始化
                if self.getStep() == False: 
                    number_1 = 0
                    grabs = [] 
                    number_3 = 0
                    number_2 = 0
                    locations = []
                    put_euler = []
                    twice_euler=[]
                    location_vis_1 = []
                    action4 = 1
                    limitH1 = 9999999
                    limitH2 = parameter3+300
                    self.sopso,locations = Sdatabase.Sdatabase(materialID)

            if action4 == 1:#识别载台中的满（2个看点）
                if self.getStep() == False: 
                    if number_1 == 0:
                        vector1 = [-45,-570,540]
                        euler1 =  { 'u':0, 'v':90, 'w':-90}
                        current_vector = self.object_full(vector300,euler300,vector1,euler1,limitH1,limitH2,parameter3,782)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    else :
                        vector1 = [-45,-321,540]
                        euler1 =  { 'u':0, 'v':90, 'w':-90}
                        current_vector = self.object_full(vector300,euler300,vector1,euler1,limitH1,limitH2,parameter3,782)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    action4 = 2
                
            if action4 == 2:#计算满位置所在坐标
                if self.getStep() == False: 
                    for i in self.idantResult.Grab:
                        grab_vis = np.array([i.x,i.y,i.z])
                        grab_real = self.get_real_point(vector1, grab_vis, euler1)
                        grabs.append(grab_real)
                        config.log.logger.info("夹取位置"+":"+str(grabs)+str(euler1)) 
                        config.log.logger.info("夹取识别点"+":"+str(vector1)+str(grab_vis)) 
                    if number_1 == 0:
                        action4 = 1
                        number_1 += 1
                    else :
                        grabs = self.cal.GetOneList(grabs,100)
                        config.log.logger.info("夹取点"+":"+str(vector1)+str(grabs)) 
                        action4 = 3
                    
            if action4 == 3:#识别载台中的空（2个看点）
                if self.getStep() == False: 
                    vector2 = [0,380,540]
                    euler2 =  { 'u':-90, 'v':90, 'w':0}
                    current_vector = self.object_empty3(vector300,euler300,vector2,euler2,limitH1,limitH2)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    location_vis_1.append(np.array([-250,-100,900]))
                    location_vis_1.append(np.array([-40,-100,900]))
                    location_vis_1.append(np.array([140,-100,900]))
                    location_vis_1.append(np.array([340,-100,900]))
                    location_vis_1.append(np.array([-250,100,900]))
                    location_vis_1.append(np.array([-40,100,900]))
                    location_vis_1.append(np.array([140,100,900]))
                    location_vis_1.append(np.array([340,100,900]))
                    action4 = 4
                
            if action4 == 4:#计算空位置所在坐标
                if self.getStep() == False: 
                    for i in range(len(location_vis_1)):
                        location_vis = location_vis_1[i]
                        location_real = self.get_real_point(vector2, location_vis, euler2)
                        vector30 = [0,724]
                        if location_real[1] < vector30[1]:
                            if location_real[0] < vector30[0]:
                                put_euler_1 = { 'u':0, 'v':90, 'w':-180}
                            else:
                                put_euler_1 = { 'u':0, 'v':90, 'w':0}
                        else:
                            put_euler_1 = { 'u':0, 'v':90, 'w':90}
                        location_put = self.get_pinch_point(location_real, put_euler_1)
                        locations.append(location_put)
                        put_euler.append(put_euler_1)
                    config.log.logger.info("抓纱坐标"+":"+str(len(grabs))+":"+str(grabs))
                    config.log.logger.info("放纱坐标"+":"+str(len(locations))+":"+str(locations))
                    action4 = 5
            if action4 == 5:#识别纱锭精确位置
                if self.getStep() == False: 
                    if len(grabs) > 0 and len(locations) > 0:
                        vector30 = [-29,-668]
                        if grabs[0][1] > vector30[1]:
                            if grabs[0][0] < vector30[0]:
                                twice_euler = { 'u':0, 'v':90, 'w':-180}
                            else:
                                twice_euler = { 'u':0, 'v':90, 'w':0}
                        else:
                            twice_euler = { 'u':0, 'v':90, 'w':-90}
                        twice_point = self.cal.GetTwiceIdentPoint2(grabs[0],self.camera_T,twice_euler,np.array([0,-50,350]))
                        
                        current_vector = self.single_yarn4(vector300,euler300,twice_point,twice_euler,limitH1,limitH2)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        action4 = 6
                    else :
                        action4 = 8
                        
            if action4 == 6:#抓放纱
                if self.getStep() == False: 
                    i = self.idantResult.Grab[0]

                    get_vis = np.array([i.x,i.y,i.z])
                    get_real = self.get_real_point(twice_point, get_vis, twice_euler)
                    get_point = self.get_pinch_point(get_real, twice_euler)
                    get_point[2] = get_point[2] + 36
                    
                    put_point = locations.pop(0)   # 取出并前移, 保证每次用不同放置位
                    put_point[2] = put_point[2]
                    grabs.pop(0)
                    


                    config.log.logger.info("抓纱坐标"+str(number_3+1)+":"+str(get_point))
                    config.log.logger.info("抓纱姿态"+str(number_3+1)+":"+str(twice_euler))
                    config.log.logger.info("抓纱偏移"+str(number_3+1)+":"+str(get_vis))
                    config.log.logger.info("放纱坐标"+str(number_3+1)+":"+str(put_point))
                    config.log.logger.info("放纱姿态"+str(number_3+1)+":"+str(put_euler[0]))
                
                    current_vector = self.grab3(vector300,euler300,get_point,twice_euler,put_point,put_euler[0],limitH1,limitH2)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                
                    action4 = 5
                    put_euler.remove(put_euler[0])
                    number_3 += 1
                
            if action4 == 7:#看载台第N个纱锭放位
                if self.getStep() == False: 
                    if number_3  < len(sc2):
                        vector3 = [0,0,0]
                        euler3 =  { 'u':0, 'v':90, 'w':0}
                        current_vector = self.platform_place(vector300,euler300,vector3,euler3,config.limitH1,359)
                        vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                        euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                        action4 = 5
                    else :
                        action4 = 9999

            if action4 == 8:#
                if self.getStep() == False: 
                    vector5 = [0,-795,400]
                    euler5 =  { 'u':0, 'v':90, 'w':-90}
                    current_vector = self.single_yarn4_1(vector300,euler300,vector5,euler5,limitH1,limitH2)
                    vector300 = np.array([current_vector['x'],current_vector['y'],current_vector['z']])
                    euler300 = { 'u':current_vector['u'], 'v':current_vector['v'], 'w':current_vector['w']}
                    action4 = 9999
                        
            if action4 == 9999:  #动作组结束
                if self.getStep() == False: 
                    vector1_1 =Tmodule.Assembly(vector300,euler300)
                    a = {"vector300":vector300,"euler300":euler300}
                    return a
                
    #门字型动作
    def recognition(self,vector,euler,vector1,euler1,limitH1,limitH2):

        hight =0
        hight = Tmodule.Hcontrast(vector[2],vector1[2],limitH1,limitH2)
        vector_1 =Tmodule.Assembly(vector,euler)
        vector1_1 =Tmodule.Assembly(vector1,euler1)

        poss = []
        #poss.append(vector_1)
        poss1 = Tmodule.route_planning3(vector_1,vector1_1,hight)
        poss += poss1[1]
        poss.append(vector1_1)
        a = {"poss":poss,"vector1_1":vector1_1}
        return a
       
    #门字型动作
    def recognition3(self,vector,euler,vector1,euler1,limitH1,limitH2):

        hight =0
        hight = Tmodule.Hcontrast(vector[2],vector1[2],limitH1,limitH2)
        vector_1 =Tmodule.Assembly(vector,euler)
        vector1_1 =Tmodule.Assembly(vector1,euler1)

        poss = []
        #poss.append(vector_1)
        poss1 = Tmodule.route_planning4(vector_1,vector1_1,hight)
        poss += poss1[1]
        poss.append(vector1_1)
        a = {"poss":poss,"vector1_1":vector1_1}
        return a
    
    def recognition3_121(self,vector,euler,vector1,euler1,limitH1,limitH2):

        hight =0
        hight = Tmodule.Hcontrast(vector[2],vector1[2],limitH1,limitH2)
        vector_1 =Tmodule.Assembly(vector,euler)
        vector1_1 =Tmodule.Assembly(vector1,euler1)

        poss = []
        #poss.append(vector_1)
        poss1 = Tmodule.route_planning4(vector_1,vector1_1,hight)
        poss += poss1[1]
        poss.append(vector1_1)
        a = {"poss":poss,"vector1_1":vector1_1}
        return a
    
    
    
    def recognition3_1(self,vector,euler,vector1,euler1,limitH1,limitH2):

        hight =0
        hight = Tmodule.Hcontrast(vector[2],vector1[2],limitH1,limitH2)
        vector_1 =Tmodule.Assembly(vector,euler)
        vector1_1 =Tmodule.Assembly(vector1,euler1)

        poss = []
        #poss.append(vector_1)
        poss1 = Tmodule.route_planning4(vector_1,vector1_1,vector[2])
        poss += poss1[1]
        poss.append(vector1_1)
        a = {"poss":poss,"vector1_1":vector1_1}
        return a
    
    #下纱型动作
    def recognition1(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):

        poss = []
        # vector_1 =Tmodule.Assembly(vector,euler)
        # poss.append(vector_1)
    
        hight =0
        vector1_1 =Tmodule.Assembly(vector1,euler1)
        vector2 = [-714,-615,211 + parameter3 + 100]
        euler2 = { 'u':45, 'v':88, 'w':-90}
        #vector2 = [-45,-650,540]
        #euler2 = { 'u':0, 'v':90, 'w':-90}
        hight = Tmodule.Hcontrast(vector2[2],vector1[2],limitH1,limitH2)
        vector2_1 =Tmodule.Assembly(vector2,euler2)

        poss1 = Tmodule.route_planning3(vector2_1,vector1_1,hight)
        poss += poss1[1]
        poss.append(vector1_1)
    
        a = {"poss":poss,"vector1_1":vector1_1}
        return a

    def recognition1_ts(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):

        poss = []
        # vector_1 =Tmodule.Assembly(vector,euler)
        # poss.append(vector_1)
    
        hight =0
        vector1_1 =Tmodule.Assembly(vector1,euler1)
        #vector2 = [-714,-615,211 + parameter3 + 100]
        #euler2 = { 'u':45, 'v':88, 'w':-90}
        vector2 = [-345,-675,540]
        euler2 = { 'u':0, 'v':90, 'w':-90}
        hight = Tmodule.Hcontrast(vector2[2],vector1[2],limitH1,limitH2)
        vector2_1 =Tmodule.Assembly(vector2,euler2)

        poss1 = Tmodule.route_planning3(vector2_1,vector1_1,hight)
        poss += poss1[1]
        poss.append(vector1_1)
    
        a = {"poss":poss,"vector1_1":vector1_1}
        return a
        
    def recognition1_ts1(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):

        poss = []
        # vector_1 =Tmodule.Assembly(vector,euler)
        # poss.append(vector_1)
    
        hight =0
        vector1_1 =Tmodule.Assembly(vector1,euler1)
        vector2 = [-714,-615,211 + parameter3 + 100]
        euler2 = { 'u':45, 'v':88, 'w':-90}
        #vector2 = [-45,-650,540]
        #euler2 = { 'u':0, 'v':90, 'w':-90}
        hight = Tmodule.Hcontrast(vector2[2],vector1[2],limitH1,limitH2)
        vector2_1 =Tmodule.Assembly(vector2,euler2)

        poss1 = Tmodule.route_planning3(vector2_1,vector1_1,hight)
        poss += poss1[1]
        poss.append(vector1_1)
    
        a = {"poss":poss,"vector1_1":vector1_1}
        return a

        
    #上纱型动作
    def recognition2(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):

        hight =0
        vector2 = copy.deepcopy(vector)
        vector2[0] = -160
        vector2[1] = -800
        vector2[2] = 211 + parameter3 + 150
        euler2 = euler
        hight = Tmodule.Hcontrast(vector[2],vector2[2],limitH1,limitH2)
        vector_1 =Tmodule.Assembly(vector,euler)
        vector2_1 =Tmodule.Assembly(vector2,euler2)

        poss = []
        poss1 = Tmodule.route_planning3(vector_1,vector2_1,hight)
        poss = poss1[1]
        # poss.append(vector2_1)
   
        vector3 = [-792,-523,vector2[2]]
        euler3 = { 'u':45, 'v':88, 'w':-94}
        
        #vector3 = [-443,-700,vector2[2]]
        #euler3 = { 'u':180, 'v':90, 'w':90}
        
        hight = Tmodule.Hcontrast(vector2[2],vector3[2],limitH1,limitH2)
        vector3_1 =Tmodule.Assembly(vector3,euler3)
        #vector5_1 =Tmodule.Assembly(vector3,euler5)

        poss.append(vector3_1)
        #poss.append(vector5_1)
        
        vector4 = [-443,-148,944]
        euler4 = { 'u':0, 'v':0, 'w':0}
        vector4_1 =Tmodule.Assembly(vector4,euler4)
        poss.append(vector4_1)

        vector1_1 =Tmodule.Assembly(vector1,euler1)
        poss.append(vector1_1)
    
        a = {"poss":poss,"vector1_1":vector1_1}
        return a


    #上纱型动作
    def recognition2_ts(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3,prehook_x=0.0):

        hight =0
        vector2 = copy.deepcopy(vector)
        vector2[0] = -160
        vector2[1] = -800
        vector2[2] = 211 + parameter3 + 150
        euler2 = euler
        hight = Tmodule.Hcontrast(vector[2],vector2[2],limitH1,limitH2)
        vector_1 =Tmodule.Assembly(vector,euler)
        vector2_1 =Tmodule.Assembly(vector2,euler2)

        poss = []
        poss1 = Tmodule.route_planning3(vector_1,vector2_1,hight)
        poss = poss1[1]
        # poss.append(vector2_1)
   
        vector3 = [-443,-700,570]
        euler3 = { 'u':180, 'v':90, 'w':90}
        hight = Tmodule.Hcontrast(vector2[2],vector3[2],limitH1,limitH2)
        vector3_1 =Tmodule.Assembly(vector3,euler3)

        poss1 = Tmodule.route_planning3(vector2_1,vector3_1,hight)
        poss += poss1[1]
        poss.append(vector3_1)
        
        vector4 = [-373.397,-124.056,944]
        euler4 = { 'u':5, 'v':8, 'w':-50}
        vector4_1 =Tmodule.Assembly(vector4,euler4)
        poss.append(vector4_1)

        vector5 = [-327.397,180.056,1000]
        euler5 = { 'u':0, 'v':0, 'w':0}
        vector5_1 =Tmodule.Assembly(vector5,euler5)
        poss.append(vector4_1)

        # prehook_x：仅26/28/30上钩由调用方传−20(世界X偏移)；其它情况默认0，保持原值-317.397
        vector6 = [round(-317.397 + float(prehook_x), 3),180.056,1150]
        euler6 = { 'u':0, 'v':0, 'w':0}
        vector6_1 =Tmodule.Assembly(vector6,euler6)
        poss.append(vector6_1)

        vector1_1 =Tmodule.Assembly(vector1,euler1)
        poss.append(vector1_1)
    
        a = {"poss":poss,"vector1_1":vector1_1}
        return a
        
    def recognition2_ts1(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):

        hight =0
        vector2 = copy.deepcopy(vector)
        vector2[0] = -160
        vector2[1] = -800
        vector2[2] = 211 + parameter3 + 150
        euler2 = euler
        hight = Tmodule.Hcontrast(vector[2],vector2[2],limitH1,limitH2)
        vector_1 =Tmodule.Assembly(vector,euler)
        vector2_1 =Tmodule.Assembly(vector2,euler2)

        poss = []
        poss1 = Tmodule.route_planning3(vector_1,vector2_1,hight)
        poss = poss1[1]
        # poss.append(vector2_1)
   
        vector3 = [-443,-700,570]
        euler3 = { 'u':180, 'v':90, 'w':90}
        hight = Tmodule.Hcontrast(vector2[2],vector3[2],limitH1,limitH2)
        vector3_1 =Tmodule.Assembly(vector3,euler3)

        poss1 = Tmodule.route_planning3(vector2_1,vector3_1,hight)
        poss += poss1[1]
        poss.append(vector3_1)
        
        vector4 = [-403.397,-124.056,944]
        euler4 = { 'u':5, 'v':8, 'w':-50}
        
        vector4_1 =Tmodule.Assembly(vector4,euler4)
        poss.append(vector4_1)

        vector1_1 =Tmodule.Assembly(vector1,euler1)
        poss.append(vector1_1)
    
        a = {"poss":poss,"vector1_1":vector1_1}
        return a
        
        
    def recognition2_ts2(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):

        hight =0
        vector2 = copy.deepcopy(vector)
        vector2[0] = -160
        vector2[1] = -800
        vector2[2] = 211 + parameter3 + 150
        euler2 = euler
        hight = Tmodule.Hcontrast(vector[2],vector2[2],limitH1,limitH2)
        vector_1 =Tmodule.Assembly(vector,euler)
        vector2_1 =Tmodule.Assembly(vector2,euler2)

        poss = []
        poss1 = Tmodule.route_planning3(vector_1,vector2_1,hight)
        poss = poss1[1]
        # poss.append(vector2_1)
   
        #vector3 = [-443,-700,570]
        #euler3 = { 'u':180, 'v':90, 'w':90}
        vector3 = [-792,-523,vector2[2]]
        euler3 = { 'u':45, 'v':88, 'w':-94}
        hight = Tmodule.Hcontrast(vector2[2],vector3[2],limitH1,limitH2)
        vector3_1 =Tmodule.Assembly(vector3,euler3)

        poss1 = Tmodule.route_planning3(vector2_1,vector3_1,hight)
        poss += poss1[1]
        poss.append(vector3_1)
        
        vector4 = [-403.397,-124.056,944]
        euler4 = { 'u':5, 'v':8, 'w':-50}
        
        vector4_1 =Tmodule.Assembly(vector4,euler4)
        poss.append(vector4_1)

        vector1_1 =Tmodule.Assembly(vector1,euler1)
        poss.append(vector1_1)
    
        a = {"poss":poss,"vector1_1":vector1_1}
        return a
        
    #直接到点位（世界）
    def Straight_to_the_point(self,vector,euler):
        vector_1 =Tmodule.Assembly(vector,euler)
        poss = []
        poss.append(vector_1)
        
        links1 = []
        links1 = self.setLinks.links_action4(poss,1000) 
        links1 += self.setLinks.links_action7() 
    
        self.links = links1
        return vector_1
    #直接到点位（关节）
    def Straight_to_the_point1(self,vector):
        poss = []
        poss.append(vector)
        
        links1 = []
        links1 = self.setLinks.links_action6(poss) 
        links1 += self.setLinks.links_action7() 
    
        self.links = links1
        return 

    #一次走多个关节点（连续轨迹，中途不逐点等停）
    def straight_to_point_path(self,joints,speedRatio=None,radius=None):
        self.links = self.setLinks.links_joint_path(joints,speedRatio,radius)
        return 
        
    #回零点
    def Power_on_return_to_zero1(self,vector,vector1,euler1):

        current_vector = self.Straight_to_the_point1(vector)
        vector_1 =Tmodule.Assembly(vector1,euler1)
        vector100_1 = vector_1
    
        return vector100_1

    #识别同一侧纱锭放置位置（门字/空）
    def object_empty(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):
    
        current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,limitH2)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        links1 = []
        links1 = []
        links1 += self.setLinks.links_action9()
        links1 += self.setLinks.links_action8(poss)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1)        
        links1 += self.setLinks.links_visulIdent(Mode = 0x86,visualType = 0,ID = "VISUAL",InnerD = 135,OutsideD = self.sopso["parameter1"] + 80,SpindlesId = 0,SpindlesHeight = 300,CameraHeight = 780)#放置位
    
        self.links = links1
        return vector100_1
    
    def object_empty_2323(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):
    
        current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,limitH2)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        links1 = []
        links1 = []
        links1 += self.setLinks.links_action9()
        links1 += self.setLinks.links_action8(poss)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1)  
    
        self.links = links1
        return vector100_1
    
    #识别不同侧纱锭放置位置（满）
    def object_empty3(self,vector,euler,vector1,euler1,limitH1,limitH2):
    
        poss = []
        vector = [-45,-570,540]
        euler =  { 'u':0, 'v':90, 'w':-90}
        vector_1 = Tmodule.Assembly(vector,euler)
        poss.append(vector_1)
        
        current_vector = self.recognition3(vector,euler,vector1,euler1,limitH1,limitH2)
        poss += current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        links1 = self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1)
        
        links1 += self.setLinks.links_visulIdent(Mode = 0x86,visualType = 0,ID = "VISUAL",InnerD = 135,OutsideD = self.sopso["parameter1"],SpindlesId = 0,SpindlesHeight = 300,CameraHeight = 960)#放置位
    
        self.links = links1
        return vector100_1
    

    #识别不同侧纱锭放置位置（满）
    def object_empty2(self,vector,euler,vector1,euler1,limitH1,limitH2):
    
        poss = []
        vector = [-45,-570,540]
        euler =  { 'u':0, 'v':90, 'w':-90}
        links1 = []
        vector1_1 =Tmodule.Assembly(vector1,euler1)
        current_vector = self.recognition3_121(vector,euler,vector1,euler1,limitH1,limitH2)
        poss.append(current_vector["poss"][0])
        links1 += self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7()   # 等抬升/移动到位后再发下一条 WayPoint2，避免 20018
        poss = []
        poss.append(current_vector["poss"][4])
        poss.append(current_vector["poss"][5])
        poss.append(vector1_1)
        vector100_1 = vector1_1
        vector3 = [54.788,-37.400,86.149,-192.845,26.824,-167]
        config.currentaxle = copy.deepcopy(vector3)
    
        links1 += self.setLinks.links_action8(poss)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1) 
        links1 += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 0,ID = "VISUAL",InnerD = 135,OutsideD = self.sopso["parameter1"],SpindlesId = 0,SpindlesHeight = 300,CameraHeight = 960)#识别全局纱锭
    
        self.links = links1
        return vector100_1
        
    #识别物体满（门字）
    def object_full(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3,ssaa):
    
        current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,limitH2)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        links1 = []
        links1 += self.setLinks.links_action9()
        links1 += self.setLinks.links_action8(poss)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1)        
        links1 += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 0,ID = "VISUAL",InnerD = 135,OutsideD = self.sopso["parameter1"],SpindlesId = 0,SpindlesHeight = 300,CameraHeight = ssaa)#识别全局纱锭
    
        self.links = links1
        return vector100_1
    
    #识别二维码
    def QR_code(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):
        links1 = []
        current_vector = self.recognition2(vector,euler,vector1,euler1,limitH1,limitH2,parameter3)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        vector1_1 =Tmodule.Assembly(vector1,euler1)
                
        links1 = self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1)
        links1 += self.setLinks.links_visulIdent(Mode = 0x87,ID = "VISUAL",BarcodeLeft =25,BarcodeRight = 26)#识别二维码
    
        self.links = links1
        return vector100_1

    #识别二维码
    def QR_code_ts(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):
        links1 = []
        current_vector = self.recognition2_ts1(vector,euler,vector1,euler1,limitH1,limitH2,parameter3)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        vector1_1 =Tmodule.Assembly(vector1,euler1)
                
        links1 = self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1)
        links1 += self.setLinks.links_visulIdent(Mode = 0x87,ID = "VISUAL",BarcodeLeft =25,BarcodeRight = 26)#识别二维码
    
        self.links = links1
        return vector100_1
      
    #识别物体满（下沙动作）
    def object_empty100(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):
    
        links1 = []
        #vector3_1 = {'x':-114.729,'y':-89.573,'z':-69.553,'u':-192.223,'v':108.702,'w':-184.475}
        vector3_1 = {'x':-142.680,'y':-8.592,'z':109.631,'u':-174.804,'v':33.634,'w':-184.475}
        poss = []
        poss.append(vector3_1)
        links1 += self.setLinks.links_action6(poss) 
        
        #vector3_1 = {'x':-95.395,'y':0.165,'z':112.784,'u':-193.795,'v':23.223,'w':-167.285}
        #poss = []
        #poss.append(vector3_1)
        #links1 += self.setLinks.links_action6(poss) 
        
        poss = []
        current_vector =  self.recognition1(vector,euler,vector1,euler1,limitH1,limitH2,parameter3)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
        poss.append(vector100_1)
                
        links1 += self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7()
        self.links = links1

        return vector100_1
        
    #识别物体满（下沙动作）
    def object_empty100_ts(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):
    
        links1 = []
        vector3_1 = {'x':-134.729,'y':-89.573,'z':-69.554,'u':-192.223,'v':108.702,'w':-184.000}
        #vector3_1 = {'x':-142.680,'y':-8.592,'z':109.631,'u':-174.804,'v':33.634,'w':-184.475}
        poss = []
        poss.append(vector3_1)
        links1 += self.setLinks.links_action6(poss) 
        
        vector3_1 = {'x':-124.235,'y':-15.283,'z':95.324,'u':-242.650,'v':39.300,'w':-123.759}
        poss = []
        poss.append(vector3_1)
        links1 += self.setLinks.links_action6(poss) 
        
        poss = []
        current_vector =  self.recognition1_ts(vector,euler,vector1,euler1,limitH1,limitH2,parameter3)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
        poss.append(vector100_1)
                
        links1 += self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7()
        self.links = links1
        
        return vector100_1
        
    #识别物体满（下沙动作）
    def object_empty1(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3,ssaa):
    
        links1 = []
        #vector3_1 = {'x':-114.729,'y':-89.573,'z':-69.553,'u':-192.223,'v':108.702,'w':-184.475}
        vector3_1 = {'x':-142.680,'y':-8.592,'z':109.631,'u':-174.804,'v':33.634,'w':-184.475}
        poss = []
        poss.append(vector3_1)
        links1 += self.setLinks.links_action6(poss) 
        
        #vector3_1 = {'x':-95.395,'y':0.165,'z':112.784,'u':-193.795,'v':23.223,'w':-167.285}
        #poss = []
        #poss.append(vector3_1)
        #links1 += self.setLinks.links_action6(poss) 
        
        poss = []
        current_vector =  self.recognition1(vector,euler,vector1,euler1,limitH1,limitH2,parameter3)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
        poss.append(vector100_1)
                
        links1 += self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7()
        links1 += self.setLinks.links_action5(1)
        #links1 += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 0,ID = "VISUAL",InnerD = 125,OutsideD = 250,SpindlesId = 0,SpindlesHeight = 300)#识别全局纱锭
        links1 += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 0,ID = "VISUAL",InnerD = 135,OutsideD = self.sopso["parameter1"],SpindlesId = 0,SpindlesHeight = 300,CameraHeight = ssaa)
        self.links = links1

        return vector100_1

    def object_empty1_ts(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3,ssaa):
    
        links1 = []
        vector3_1 = {'x':-134.729,'y':-89.573,'z':-69.554,'u':-192.223,'v':108.702,'w':-184.000}
        #vector3_1 = {'x':-142.680,'y':-8.592,'z':109.631,'u':-174.804,'v':33.634,'w':-184.475}
        poss = []
        poss.append(vector3_1)
        links1 += self.setLinks.links_action6(poss) 
        
        vector3_1 = {'x':-124.235,'y':-15.283,'z':95.324,'u':-242.650,'v':39.300,'w':-123.759}
        poss = []
        poss.append(vector3_1)
        links1 += self.setLinks.links_action6(poss) 
        
        poss = []
        current_vector =  self.recognition1_ts(vector,euler,vector1,euler1,limitH1,limitH2,parameter3)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
        poss.append(vector100_1)
                
        links1 += self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7()
        links1 += self.setLinks.links_action5(1)
        links1 += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 0,ID = "VISUAL",InnerD = 135,OutsideD = self.sopso["parameter1"],SpindlesId = 0,SpindlesHeight = 300,CameraHeight = ssaa)
        self.links = links1

        return vector100_1
        
    #精确识别挂钩（初始运动）
    def hooks_code3(self,vector,euler,vector1,euler1):
        links1 = []
        poss = []
        
        vector2 = [vector[0],vector[1],vector1[2]]
        euler2 = euler
        
        vector3_1 = {'x':-159.828,'y':-89.573,'z':-69.553,'u':-192.223,'v':108.702,'w':-184.475}
        
        vector_1 = Tmodule.Assembly(vector,euler)
        vector1_1 = Tmodule.Assembly(vector1,euler1)
        vector2_1 = Tmodule.Assembly(vector2,euler2)
        
        poss.append(vector_1)
        poss.append(vector2_1)
        links1 = self.setLinks.links_action4(poss,1000)
        poss = []
        poss.append(vector3_1)
        links1 += self.setLinks.links_action6(poss)
        poss = []
        poss.append(vector1_1)
        vector100_1 = vector1_1
                
        links1 += self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1) 
        links1 += self.setLinks.links_visulIdent(Mode = 0x83,visualType = 0,ID = "VISUAL")#识别下挂钩
        #links1 += self.setLinks.links_action5(1) 
    
        self.links = links1
        return vector100_1
        
    #精确识别上挂钩
    def hooks_code2(self,vector,euler,vector1,euler1):
        links1 = []
        poss = []
        poss = []
        vector2 = [vector[0],vector[1],600]
        vector3 = [vector1[0],vector1[1],600]

        vector_1 = Tmodule.Assembly(vector2,euler)#下降
        vector_2 = Tmodule.Assembly(vector3,euler1)#平移
        vector_3 = Tmodule.Assembly(vector1,euler1)#上升

        poss.append(vector_1)
        poss.append(vector_2)
        poss.append(vector_3)
        vector100_1 = vector_3
                
        links1 = self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1) 
        links1 += self.setLinks.links_visulIdent(Mode = 0x83,visualType = 0,ID = "VISUAL")#识别上挂钩
        #links1 += self.setLinks.links_action5(1) 
    
        self.links = links1
        return vector100_1



    #精确识别挂钩（初始运动）
    def hooks_code1(self,vector,euler,vector1,euler1):
        links1 = []
        poss = []
        
        vector2 = [vector[0],vector[1],841]
        euler2 = euler
        
        vector3_1 = {'x':-166.060,'y':-90.450,'z':-72.945,'u':-185.568,'v':106.529,'w':-181.990}
        
        vector_1 = Tmodule.Assembly(vector,euler)
        vector1_1 = Tmodule.Assembly(vector1,euler1)
        vector2_1 = Tmodule.Assembly(vector2,euler2)
        
        poss.append(vector_1)
        poss.append(vector2_1)
        links1 = self.setLinks.links_action4(poss,1000)
        poss = []
        poss.append(vector3_1)
        links1 += self.setLinks.links_action6(poss)
        poss = []
        poss.append(vector1_1)
        vector100_1 = vector1_1
                
        links1 += self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1) 
        links1 += self.setLinks.links_visulIdent(Mode = 0x83,visualType = 1,ID = "VISUAL")#识别下挂钩
        config.log.logger.info("识别下挂钩")
        #links1 += self.setLinks.links_action5(1) 
    
        self.links = links1
        return vector100_1

    #精确识别挂钩
    def hooks_code(self,vector,euler,vector1,euler1):
        links1 = []
        poss = []
        poss = []
        vector2 = [vector[0],vector[1],vector1[2]]
        euler2 = euler1
        vector_1 = Tmodule.Assembly(vector,euler)
        vector1_1 = Tmodule.Assembly(vector1,euler1)
        vector2_1 = Tmodule.Assembly(vector2,euler2)
        poss.append(vector_1)
        poss.append(vector2_1)
        poss.append(vector1_1)
        vector100_1 = vector1_1
                
        links1 = self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1) 
        links1 += self.setLinks.links_visulIdent(Mode = 0x83,visualType = 1,ID = "VISUAL")#识别下挂钩
        #links1 += self.setLinks.links_action5(1) 
    
        self.links = links1
        return vector100_1
        
    #识别单个纱锭 （门字）
    def single_yarn(self,vector,euler,vector1,euler1,limitH1,limitH2):
    
        links1 = []
        vector[2] = vector[2]-20
        current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,limitH2)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        links1 = self.setLinks.links_action9() 
        links1 += self.setLinks.links_action8(poss)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1) 
        links1 += self.setLinks.links_action21()   # 看纱锭前夹爪先闭合到 0mm
        links1 += self.setLinks.links_action5(1) 
        links1 += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 1,ID = "VISUAL",InnerD = self.sopso["parameter2"],OutsideD = self.sopso["parameter1"],SpindlesId = 0,SpindlesHeight = 300,CameraHeight = 680)#识别单个纱锭
        #links1 += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 1,ID = "VISUAL",InnerD = 80,OutsideD = 150,SpindlesId = 0,SpindlesHeight = 125,CameraHeight = 530)#识别单个纱锭
        self.links = links1

        return vector100_1


    def single_yarn_12(self,vector,euler,vector1,euler1,limitH1,limitH2):
    
        links1 = []
        vector = np.array([58,609,331])
        euler = { 'u':0, 'v':90, 'w':90}
        current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,limitH2)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
        
        vector3 = [82.302,-12.588,127.261,-190.028,50.284,-173.554]
        config.currentaxle = copy.deepcopy(vector3)
        
        links1 = self.setLinks.links_action9() 
        links1 += self.setLinks.links_action8(poss)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1) 
        links1 += self.setLinks.links_action21()   # 看纱锭前夹爪先闭合到 0mm
        links1 += self.setLinks.links_action5(1) 
        links1 += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 1,ID = "VISUAL",InnerD = self.sopso["parameter2"],OutsideD = self.sopso["parameter1"],SpindlesId = 0,SpindlesHeight = 300,CameraHeight = 680)#识别单个纱锭
        self.links = links1

        return vector100_1
        
    #识别不同侧单个纱锭 
    def single_yarn3(self,vector,euler,vector1,euler1,limitH1,limitH2):
    
        links1 = []
        poss = []
        euler2 = { 'u':0, 'v':90, 'w':90}
        vector1_1 =Tmodule.Assembly(vector1,euler1)
        vector112 = copy.deepcopy(vector1)
        if vector112[1] < 400:
            vector112[1] = 400
        current_vector = self.recognition3_121(vector,euler,vector112,euler2,limitH1,limitH2)
        poss.append(current_vector["poss"][0])
        #links1 = self.setLinks.links_action9() 
        links1 = self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7()   # 等抬升/移动到位后再发下一条 WayPoint2，避免 20018
        config.log.logger.info("识别纱锭详细位置不同侧移动轨迹1"+":"+str(poss))
        poss = []
        poss.append(current_vector["poss"][4])
        #poss.append(current_vector["poss"][5])
        poss.append(vector1_1)
        config.log.logger.info("识别纱锭详细位置不同侧移动轨迹2"+":"+str(poss))
        vector100_1 = vector1_1
        vector3 = [54.788,-37.400,86.149,-192.845,26.824,-167]
        config.currentaxle = copy.deepcopy(vector3)
    
        links1 += self.setLinks.links_action8(poss)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1) 
        links1 += self.setLinks.links_action21()   # 看纱锭前夹爪先闭合到 0mm
        links1 += self.setLinks.links_action5(1) 
        links1 += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 1,ID = "VISUAL",InnerD = self.sopso["parameter2"],OutsideD = self.sopso["parameter1"],SpindlesId = 0,SpindlesHeight = 300,CameraHeight = 680)#识别单个纱锭
        self.links = links1

        return vector100_1
        
        
    #识别不同侧单个纱锭 
    def single_yarn4(self,vector,euler,vector1,euler1,limitH1,limitH2):
    
        links1 = []
        poss = []
        current_vector = self.recognition3(vector,euler,vector1,euler1,limitH1,limitH2)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        vector3 = [87,-37.400,86.149,-192.845,26.824,-167]
        config.currentaxle = copy.deepcopy(vector3)
    
        links1 += self.setLinks.links_action8(poss)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1) 
        links1 += self.setLinks.links_visulIdent(Mode = 0x84,visualType = 1,ID = "VISUAL",InnerD = 135,OutsideD = self.sopso["parameter1"],SpindlesId = 0,SpindlesHeight = 300,CameraHeight = 530)#识别单个纱锭
        self.links = links1

        return vector100_1
  
    #识别不同侧单个纱锭 
    def single_yarn4_1(self,vector,euler,vector1,euler1,limitH1,limitH2):
    
        links1 = []
        poss = []
        current_vector = self.recognition3(vector,euler,vector1,euler1,limitH1,limitH2)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        vector3 = [87,-37.400,86.149,-192.845,26.824,-167]
        config.currentaxle = copy.deepcopy(vector3)
    
        links1 += self.setLinks.links_action8(poss)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1) 
        self.links = links1

        return vector100_1
              
    #识别纱勾上的单个纱锭 （直接到点）
    def single_yarn2(self,vector,euler):
        
        vector_1 =Tmodule.Assembly(vector,euler)
        poss = []
        poss.append(vector_1)
        
        links1 = []
        links1 = self.setLinks.links_action4(poss,1000) 
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1) 
        links1 += self.setLinks.links_visulIdent(Mode = 0x85,visualType = 1,ID = "VISUAL",InnerD = 135,OutsideD = self.sopso["parameter1"],SpindlesId = 0,SpindlesHeight = 125,CameraHeight = 580)#识别单个纱锭
    
        self.links = links1

        return vector_1
    
    #识别纱勾上的单个纱锭 （上纱）
    def single_yarn1(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3):

        vector2 = [-408,-163,841]
        euler2 =  { 'u':0, 'v':0, 'w':-35}

        vector1_1 =Tmodule.Assembly(vector1,euler1)
        links1 = []
        current_vector = self.recognition2(vector,euler,vector2,euler2,limitH1,limitH2,parameter3)
        poss = current_vector["poss"]
        poss.append(vector1_1)
        vector100_1 = vector1_1
    
        links1 = self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1) 
        links1 += self.setLinks.links_visulIdent(Mode = 0x85,visualType = 1,ID = "VISUAL",InnerD = 135,OutsideD = self.sopso["parameter1"],SpindlesId = 0,SpindlesHeight = 300,CameraHeight = 580)#识别单个纱锭
    
        self.links = links1

        return vector100_1

    #识别回收纱放置位置（细看 门字）
    def recovery(self,vector,euler,vector1,euler1,limitH1,limitH2):

        links1 = []
        current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,limitH2)
        poss = current_vector["poss"]
        vector100_1 = current_vector["vector1_1"]
    
        links1 = self.setLinks.links_action4(poss,1000)
        links1 += self.setLinks.links_action7() 
        links1 += self.setLinks.links_action5(1)        
        links1 += self.setLinks.links_visulIdent(Mode = 0x86,visualType = 0,ID = "VISUAL",InnerD = 135,OutsideD = self.sopso["parameter1"],SpindlesId = 0,SpindlesHeight = 300,CameraHeight = 530)#
        self.links = links1

        return vector100_1

    """
    上纱动作小组
    vector,euler  起始点
    vector1,euler1  夹取点
    vector2,euler2  放置点前方
    vector3,euler3  放置点
    vector4,euler4  回点
    limit1 限高
    limit2 限低
    parameter3 纱锭高度
    """
    def grab1 (self,vector,euler,vector1,euler1,vector2,euler2,vector3,euler3,vector4,euler4,limitH1,limitH2,parameter3):
        action = 0
        while config.moveState != True:
            if self.motion_fault is not None:
                raise MotionFault(self.motion_fault)
            if self.cancel_evt.is_set():
                raise TaskCancelled()
            if action == 0:
                if self.getStep() == False: 
                    poss = []
                    vector1[2] = vector1[2]
                    current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,0)
                    poss = current_vector["poss"]
                    vector100_1 = current_vector["vector1_1"]

                    links1 = []
                    links1 = self.setLinks.links_action4(poss,1000) 
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action2(5)   # 上纱: 张开后持续撑开5s即停止
                    links1 += self.setLinks.links_action5(1) 
    
                    self.links = links1
                    action = 1
                
            if action == 1:
                if self.getStep() == False: 
                    links1 = []
                    vector5 = copy.deepcopy(vector2)
                    euler5 = euler2
                    poss = []
                    current_vector =  self.recognition2(vector1,euler1,vector2,euler2,limitH1,limitH2,parameter3)
                    poss.append(current_vector["poss"][0])
                    poss.append(current_vector["poss"][1])
                    vector100_1 = current_vector["vector1_1"]
                    links1 = self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7()   # 等抬升/移动到位后再发下一条 WayPoint2，避免 20018
                    
                    poss = []
                    poss.append(current_vector["poss"][2])
                    poss.append(current_vector["poss"][3])
                    poss.append(current_vector["poss"][4])
                    links1 += self.setLinks.links_action9() 
                    links1 += self.setLinks.links_action8(poss)
                    links1 += self.setLinks.links_action7() 
                    #links1 += self.setLinks.links_action5(1) 
                    links1 += self.setLinks.links_action9() 
                    
                    poss = []
                    vector3_1 =Tmodule.Assembly(vector3,euler3)
                    poss.append(vector3_1)
                
                    links1 += self.setLinks.links_action4(poss,HOOK_INSERT_SPEED)   # 最终插入段降速(原1000)
                    links1 += self.setLinks.links_action7()
                    links1 += self.setLinks.links_action3()
                    links1 += self.setLinks.links_action5(1)
                
                    self.links = links1
                    action = 2
                
            if action == 2:
                if self.getStep() == False: 
                    vector15 = copy.deepcopy(config.currentaxle)
                    vector15_1 = {'x':vector15[0],'y':vector15[1],'z':vector15[2],'u':vector15[3],'v':vector15[4],'w':vector15[5]}
                    config.log.logger.info("过渡点关节坐标"+":"+str(vector15_1))
                    
                    vector6 = copy.deepcopy(vector3)
                    vector6[2] = vector6[2]-20-10
                    euler6 = euler3
                    
                    vector9 = (vector6+vector2)/2
                    vector9[2] = vector9[2] -10 -10
                    vector8 = (vector6+vector9)/2
                    vector8[2] = vector8[2] -40 -10

                    config.log.logger.info("过渡坐标"+":"+str(vector8))
                    vector6_1 = Tmodule.Assembly(vector6,euler6)
                    vector8_1 = Tmodule.Assembly(vector8,euler6)
                    vector9_1 = Tmodule.Assembly(vector9,euler6)
                    
                    vector2_1 = Tmodule.Assembly(vector2,euler2)
                    
                    links1 = []
                    poss = []
                    poss.append(vector6_1)
                    links1 += self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7()   # 等抬升/移动到位后再发下一条 WayPoint2，避免 20018
                    
                    
                    
                    poss = []
                    poss.append(vector8_1)
                    poss.append(vector9_1)
                    
                    config.currentaxle = copy.deepcopy(vector15)
                    #links1 += self.setLinks.links_action9() 
                    links1 += self.setLinks.links_action8(poss)

                    if UPPER_RETRACT_LINEAR_ESCAPE:
                        # 上钩退钩（防撞纸筒上沿）：先在低位水平后退到 gua_long 正后方，完全脱离纸筒后再竖直抬升到 gua_long
                        vector_back_low = [vector2[0], vector2[1], vector9[2]]
                        vector_back_low_1 = Tmodule.Assembly(vector_back_low, euler6)
                        config.log.logger.info("上钩退钩低位后退: vector9 -> {} (保持Z={:.3f}，退离纸筒后直接由回程路径回基准位，不再抬升到gua_long，speed={})".format(
                            [round(float(x), 3) for x in vector_back_low], float(vector9[2]), UPPER_RETRACT_ESCAPE_SPEED))
                        links1 += self.setLinks.links_action4([vector_back_low_1], UPPER_RETRACT_ESCAPE_SPEED, None, UPPER_RETRACT_ESCAPE_RADIUS)
                        links1 += self.setLinks.links_action7()
                    else:
                        poss = []
                        poss.append(vector15_1)
                        links1 += self.setLinks.links_action6(poss)
                        links1 += self.setLinks.links_action7() 
                    #links1 += self.setLinks.links_action2() 
                    
                    vector20 = [-606,-428,395]
                    euler20 = { 'u':-148, 'v':87, 'w':69}
                    poss = []
                    current_vector =  self.recognition1(vector20,euler20,vector4,euler4,limitH1,limitH2,parameter3)
                    if not UPPER_RETRACT_LINEAR_ESCAPE:
                        poss.append(vector2_1)
                    poss += current_vector["poss"]
                    vector100_1 = current_vector["vector1_1"]
                
                    links1 += self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action3() 
                    
                    self.links = links1
                    action = 3
                
            if action == 3:
                if self.getStep() == False: 
                    return  vector100_1

    def grab1_ts (self,vector,euler,vector1,euler1,vector2,euler2,vector3,euler3,vector4,euler4,limitH1,limitH2,parameter3,prehook_x=0.0):
        action = 0
        while config.moveState != True:
            if self.motion_fault is not None:
                raise MotionFault(self.motion_fault)
            if self.cancel_evt.is_set():
                raise TaskCancelled()
            if action == 0:
                if self.getStep() == False: 
                    poss = []
                    vector1[2] = vector1[2]
                    current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,limitH2)
                    poss = current_vector["poss"]
                    vector100_1 = current_vector["vector1_1"]

                    links1 = []
                    links1 = self.setLinks.links_action4(poss,1000) 
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action2(5)   # 上纱: 张开后持续撑开5s即停止
                    links1 += self.setLinks.links_action5(1) 
    
                    self.links = links1
                    action = 1
                
            if action == 1:
                if self.getStep() == False: 
                    links1 = []
                    vector5 = copy.deepcopy(vector2)
                    euler5 = euler2
                    poss = []
                    current_vector =  self.recognition2_ts(vector1,euler1,vector2,euler2,limitH1,limitH2,parameter3,prehook_x)
                    poss.append(current_vector["poss"][0])
                    vector100_1 = current_vector["vector1_1"]
                    links1 = self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7()   # 等抬升/移动到位后再发下一条 WayPoint2，避免 20018
                    poss = []
                    poss = current_vector["poss"]
                    links1 += self.setLinks.links_action9() 
                    links1 += self.setLinks.links_action8(poss)
                    links1 += self.setLinks.links_action7() 
                    #links1 += self.setLinks.links_action5(1) 
                    links1 += self.setLinks.links_action9() 
                    
                    poss = []
                    vector3_1 =Tmodule.Assembly(vector3,euler3)
                    poss.append(vector3_1)
                
                    links1 += self.setLinks.links_action4(poss,HOOK_INSERT_SPEED)   # 最终插入段降速(原1000)
                    links1 += self.setLinks.links_action7()
                    links1 += self.setLinks.links_action3()
                    links1 += self.setLinks.links_action5(1)
                
                    self.links = links1
                    action = 2
                
            if action == 2:
                if self.getStep() == False: 
                    vector15 = copy.deepcopy(config.currentaxle)
                    vector15_1 = {'x':vector15[0],'y':vector15[1],'z':vector15[2],'u':vector15[3],'v':vector15[4],'w':vector15[5]}
                    config.log.logger.info("过渡点关节坐标"+":"+str(vector15_1))
                    
                    vector6 = copy.deepcopy(vector3)
                    vector6[2] = vector6[2]-20-10
                    euler6 = euler3
                    
                    vector9 = (vector6+vector2)/2
                    vector9[2] = vector9[2] -10 -10
                    vector8 = (vector6+vector9)/2
                    vector8[2] = vector8[2] -40 -10

                    config.log.logger.info("过渡坐标"+":"+str(vector8))
                    vector6_1 = Tmodule.Assembly(vector6,euler6)
                    vector8_1 = Tmodule.Assembly(vector8,euler6)
                    vector9_1 = Tmodule.Assembly(vector9,euler6)
                    
                    vector2_1 = Tmodule.Assembly(vector2,euler2)
                    
                    links1 = []
                    poss = []
                    poss.append(vector6_1)
                    links1 += self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7()   # 等抬升/移动到位后再发下一条 WayPoint2，避免 20018
                    
                    poss = []
                    poss.append(vector8_1)
                    poss.append(vector9_1)
                    
                    config.currentaxle = copy.deepcopy(vector15)
                    #links1 += self.setLinks.links_action9() 
                    links1 += self.setLinks.links_action8(poss)

                    if UPPER_RETRACT_LINEAR_ESCAPE:
                        # 上钩退钩（防撞纸筒上沿）：先在低位水平后退到 gua_long 正后方，完全脱离纸筒后再竖直抬升到 gua_long
                        vector_back_low = [vector2[0], vector2[1], vector9[2]]
                        vector_back_low_1 = Tmodule.Assembly(vector_back_low, euler6)
                        config.log.logger.info("上钩退钩低位后退: vector9 -> {} (保持Z={:.3f}，退离纸筒后直接由回程路径回基准位，不再抬升到gua_long，speed={})".format(
                            [round(float(x), 3) for x in vector_back_low], float(vector9[2]), UPPER_RETRACT_ESCAPE_SPEED))
                        links1 += self.setLinks.links_action4([vector_back_low_1], UPPER_RETRACT_ESCAPE_SPEED, None, UPPER_RETRACT_ESCAPE_RADIUS)
                        links1 += self.setLinks.links_action7()
                    else:
                        poss = []
                        poss.append(vector15_1)
                        links1 += self.setLinks.links_action6(poss)
                        links1 += self.setLinks.links_action7() 
                    #links1 += self.setLinks.links_action2() 
                    
                    vector20 = [-606,-428,395]
                    euler20 = { 'u':-148, 'v':87, 'w':69}
                    poss = []
                    current_vector =  self.recognition1_ts(vector20,euler20,vector4,euler4,limitH1,limitH2,parameter3)
                    if not UPPER_RETRACT_LINEAR_ESCAPE:
                        poss.append(vector2_1)
                    poss += current_vector["poss"]
                    vector100_1 = current_vector["vector1_1"]
                
                    links1 += self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action3() 
                    self.links = links1
                    action = 3
                
            if action == 3:
                if self.getStep() == False: 
                    return  vector100_1
                    
    def grab1_ts1 (self,vector,euler,vector1,euler1,vector2,euler2,vector3,euler3,vector4,euler4,limitH1,limitH2,parameter3):
        action = 0
        while config.moveState != True:
            if self.motion_fault is not None:
                raise MotionFault(self.motion_fault)
            if self.cancel_evt.is_set():
                raise TaskCancelled()
            if action == 0:
                if self.getStep() == False: 
                    poss = []
                    vector1[2] = vector1[2]
                    current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,limitH2)
                    poss = current_vector["poss"]
                    vector100_1 = current_vector["vector1_1"]

                    links1 = []
                    links1 = self.setLinks.links_action4(poss,1000) 
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action2(5)   # 上纱: 张开后持续撑开5s即停止
                    links1 += self.setLinks.links_action5(1) 
    
                    self.links = links1
                    action = 1
                
            if action == 1:
                if self.getStep() == False: 
                    links1 = []
                    vector5 = copy.deepcopy(vector2)
                    euler5 = euler2
                    poss = []
                    current_vector =  self.recognition2_ts1(vector1,euler1,vector2,euler2,limitH1,limitH2,parameter3)
                    poss.append(current_vector["poss"][0])
                    vector100_1 = current_vector["vector1_1"]
                    links1 = self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7()   # 等抬升/移动到位后再发下一条 WayPoint2，避免 20018
                    poss = []
                    poss = current_vector["poss"]
                    links1 += self.setLinks.links_action9() 
                    links1 += self.setLinks.links_action8(poss)
                    links1 += self.setLinks.links_action7() 
                    #links1 += self.setLinks.links_action5(1) 
                    links1 += self.setLinks.links_action9() 
                    
                    poss = []
                    vector3_1 =Tmodule.Assembly(vector3,euler3)
                    poss.append(vector3_1)
                
                    links1 += self.setLinks.links_action4(poss,HOOK_INSERT_SPEED)   # 最终插入段降速(原1000)
                    links1 += self.setLinks.links_action7()
                    links1 += self.setLinks.links_action3()
                    links1 += self.setLinks.links_action5(1)
                
                    self.links = links1
                    action = 2
                
            if action == 2:
                if self.getStep() == False: 
                    vector15 = copy.deepcopy(config.currentaxle)
                    vector15_1 = {'x':vector15[0],'y':vector15[1],'z':vector15[2],'u':vector15[3],'v':vector15[4],'w':vector15[5]}
                    config.log.logger.info("过渡点关节坐标"+":"+str(vector15_1))
                    
                    vector6 = copy.deepcopy(vector3)
                    drop6, drop9, drop8 = RETRACT_DROP['ts1']
                    vector6[2] = vector6[2] - drop6
                    euler6 = euler3
                    
                    vector9 = (vector6+vector2)/2
                    vector9[2] = vector9[2] - drop9
                    vector8 = (vector6+vector9)/2
                    vector8[2] = vector8[2] - drop8

                    config.log.logger.info("过渡坐标"+":"+str(vector8))
                    vector6_1 = Tmodule.Assembly(vector6,euler6)
                    vector8_1 = Tmodule.Assembly(vector8,euler6)
                    vector9_1 = Tmodule.Assembly(vector9,euler6)
                    
                    vector2_1 = Tmodule.Assembly(vector2,euler2)
                    
                    links1 = []
                    poss = []
                    poss.append(vector6_1)
                    links1 += self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7()   # 等抬升/移动到位后再发下一条 WayPoint2，避免 20018
                    
                    poss = []
                    poss.append(vector8_1)
                    poss.append(vector9_1)
                    
                    config.currentaxle = copy.deepcopy(vector15)
                    #links1 += self.setLinks.links_action9() 
                    links1 += self.setLinks.links_action8(poss)

                    poss = []
                    poss.append(vector15_1)
                    
                    links1 += self.setLinks.links_action6(poss)
                    links1 += self.setLinks.links_action7() 
                    #links1 += self.setLinks.links_action2() 
                    
                    vector20 = [-606,-428,395]
                    euler20 = { 'u':-148, 'v':87, 'w':69}
                    poss = []
                    current_vector =  self.recognition1_ts(vector20,euler20,vector4,euler4,limitH1,limitH2,parameter3)
                    poss.append(vector2_1)
                    poss += current_vector["poss"]
                    vector100_1 = current_vector["vector1_1"]
                
                    links1 += self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action3() 
                    self.links = links1
                    action = 3
                
            if action == 3:
                if self.getStep() == False: 
                    return  vector100_1
            
    def grab1_ts2 (self,vector,euler,vector1,euler1,vector2,euler2,vector3,euler3,vector4,euler4,limitH1,limitH2,parameter3):
        action = 0
        while config.moveState != True:
            if self.motion_fault is not None:
                raise MotionFault(self.motion_fault)
            if self.cancel_evt.is_set():
                raise TaskCancelled()
            if action == 0:
                if self.getStep() == False: 
                    poss = []
                    vector1[2] = vector1[2]
                    current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,limitH2)
                    poss = current_vector["poss"]
                    vector100_1 = current_vector["vector1_1"]

                    links1 = []
                    links1 = self.setLinks.links_action4(poss,1000) 
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action2(5)   # 上纱: 张开后持续撑开5s即停止
                    links1 += self.setLinks.links_action5(1) 
    
                    self.links = links1
                    action = 1
                
            if action == 1:
                if self.getStep() == False: 
                    links1 = []
                    vector5 = copy.deepcopy(vector2)
                    euler5 = euler2
                    poss = []
                    current_vector =  self.recognition2_ts2(vector1,euler1,vector2,euler2,limitH1,limitH2,parameter3)
                    poss.append(current_vector["poss"][0])
                    vector100_1 = current_vector["vector1_1"]
                    links1 = self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7()   # 等抬升/移动到位后再发下一条 WayPoint2，避免 20018
                    poss = []
                    poss = current_vector["poss"]
                    links1 += self.setLinks.links_action9() 
                    links1 += self.setLinks.links_action8(poss)
                    links1 += self.setLinks.links_action7() 
                    #links1 += self.setLinks.links_action5(1) 
                    links1 += self.setLinks.links_action9() 
                    
                    poss = []
                    vector3_1 =Tmodule.Assembly(vector3,euler3)
                    poss.append(vector3_1)
                
                    links1 += self.setLinks.links_action4(poss,HOOK_INSERT_SPEED)   # 最终插入段降速(原1000)
                    links1 += self.setLinks.links_action7()
                    links1 += self.setLinks.links_action3()
                    links1 += self.setLinks.links_action5(1)
                
                    self.links = links1
                    action = 2
                
            if action == 2:
                if self.getStep() == False: 
                    vector15 = copy.deepcopy(config.currentaxle)
                    vector15_1 = {'x':vector15[0],'y':vector15[1],'z':vector15[2],'u':vector15[3],'v':vector15[4],'w':vector15[5]}
                    config.log.logger.info("过渡点关节坐标"+":"+str(vector15_1))
                    
                    vector6 = copy.deepcopy(vector3)
                    drop6, drop9, drop8 = RETRACT_DROP['ts2']
                    vector6[2] = vector6[2] - drop6
                    euler6 = euler3
                    
                    vector9 = (vector6+vector2)/2
                    vector9[2] = vector9[2] - drop9
                    vector8 = (vector6+vector9)/2
                    vector8[2] = vector8[2] - drop8

                    config.log.logger.info("过渡坐标"+":"+str(vector8))
                    vector6_1 = Tmodule.Assembly(vector6,euler6)
                    vector8_1 = Tmodule.Assembly(vector8,euler6)
                    vector9_1 = Tmodule.Assembly(vector9,euler6)
                    
                    vector2_1 = Tmodule.Assembly(vector2,euler2)
                    
                    links1 = []
                    poss = []
                    poss.append(vector6_1)
                    links1 += self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7()   # 等抬升/移动到位后再发下一条 WayPoint2，避免 20018
                    
                    poss = []
                    poss.append(vector8_1)
                    poss.append(vector9_1)
                    
                    config.currentaxle = copy.deepcopy(vector15)
                    #links1 += self.setLinks.links_action9() 
                    links1 += self.setLinks.links_action8(poss)

                    poss = []
                    poss.append(vector15_1)
                    
                    links1 += self.setLinks.links_action6(poss)
                    links1 += self.setLinks.links_action7() 
                    #links1 += self.setLinks.links_action2() 
                    
                    vector20 = [-606,-428,395]
                    euler20 = { 'u':-148, 'v':87, 'w':69}
                    poss = []
                    current_vector =  self.recognition1_ts1(vector20,euler20,vector4,euler4,limitH1,limitH2,parameter3)
                    poss.append(vector2_1)
                    poss += current_vector["poss"]
                    vector100_1 = current_vector["vector1_1"]
                
                    links1 += self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action3() 
                    self.links = links1
                    action = 3
                
            if action == 3:
                if self.getStep() == False: 
                    return  vector100_1
                    
                    
    """
    下纱动作小组
    vector,euler  起始点
    vector1,euler1  夹取点
    vector2,euler2  放置点
    vector3,euler3  放置点
    vector4,euler4  回点
    limit1 限高
    limit2 限低
    parameter3 纱锭高度
    """
    def discharge1 (self,vector,euler,vector1,euler1,vector2,euler2,vector3,euler3,vector4,euler4,limitH1,limitH2,parameter3):
        action = 0
        while config.moveState != True:
            if self.motion_fault is not None:
                raise MotionFault(self.motion_fault)
            if self.cancel_evt.is_set():
                raise TaskCancelled()
            if action == 0:
                if self.getStep() == False: 
                    vector_1 = Tmodule.Assembly(vector,euler)
                    vector1[2] = vector1[2]
                    vector1_1 = Tmodule.Assembly(vector1,euler1)
                    poss = []
                    poss.append(vector_1)
                    poss.append(vector1_1)
                    vector100_1 = vector1_1

                    links1 = []
                    links1 = self.setLinks.links_action4(poss,1000) 
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action2() 
                    links1 += self.setLinks.links_action5(1) 
    
                    self.links = links1
                    action = 1
                
            if action == 1:
                if self.getStep() == False: 
                    vector1[2] = vector1[2]+20
                    vector1_1 = Tmodule.Assembly(vector1,euler1)
                    vector3 = copy.deepcopy(vector)
                    vector4 = [-500,-185,841]
                    euler4 =  { 'u':0, 'v':0, 'w':0}
                    vector3[2] = vector3[2]+20
                    vector3_1 = Tmodule.Assembly(vector3,euler)
                    vector4_1 = Tmodule.Assembly(vector4,euler4)
                    links1 = []
                    poss = []
                    poss.append(vector3_1)
                    poss.append(vector4_1)
                    vector2[2] = vector2[2]
                    current_vector =  self.recognition1(vector1,euler1,vector2,euler2,limitH1,limitH2,parameter3)
                    poss += current_vector["poss"]
                    vector100_1 = current_vector["vector1_1"]
                    # vector2_1 =Tmodule.Assembly(vector2,vector2)
                    # poss.append(vector2_1)
                
                    links1 = self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action3()
                    links1 += self.setLinks.links_action5(1) 
                
                    self.links = links1
                    action = 2
            if action == 2:
                if self.getStep() == False: 
                    vector6 = [vector2[0],vector2[1],vector2[2]+300]
                    euler6 = euler2
                    poss = []
                    vector6_1 = Tmodule.Assembly(vector6,euler6)
                    poss.append(vector6_1)

                    links1 = self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7() 
                    
                    self.links = links1
                    action = 3
                    
            if action == 3:
                if self.getStep() == False: 
                    return  vector100_1
              

    #从托盘或者载台抓纱
    def grab2 (self,vector,euler,vector1,euler1,vector2,euler2,limitH1,limitH2):
                  #   起始点，       夹取点，         放置点
        action = 0
        while config.moveState != True:
            if self.motion_fault is not None:
                raise MotionFault(self.motion_fault)
            if self.cancel_evt.is_set():
                raise TaskCancelled()
            if action == 0:
                if self.getStep() == False: 
                    poss = []
                    current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,-9999)
                    poss = current_vector["poss"]
                    vector100_1 = current_vector["vector1_1"]

                    links1 = []
                    
                    links1 += self.setLinks.links_action4(poss,1000) 
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action2() 
                    links1 += self.setLinks.links_action5(1) 
    
                    self.links = links1
                    action = 1
                
            if action == 1:
                if self.getStep() == False: 
                    links1 = []
                    current_vector = self.recognition3(vector1,euler1,vector2,euler2,limitH1,limitH2)
                    vector100_1 = current_vector["vector1_1"]
                    vector10 = copy.deepcopy(vector1)
                    vector10[2] = 500
                    euler10 = { 'u':0, 'v':90, 'w':90}
                    
                    poss = []
                    poss.append(current_vector["poss"][0])
                    vector200 = [87,-37.400,86.149,-192.845,26.824,-178]
                    config.currentaxle = copy.deepcopy(vector200)
                    links1 += self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7()   # 等抬升/移动到位后再发下一条 WayPoint2，避免 20018
                    
                    poss = []
                    vector10[0] = 350
                    current_vector = self.recognition3(vector10,euler10,vector2,euler2,limitH1,limitH2)
                    vector100_1 = current_vector["vector1_1"]
                    poss.append(current_vector["poss"][1])
                    #poss.append(current_vector["poss"][2])
                    poss.append(current_vector["poss"][4])
                    links1 += self.setLinks.links_action8(poss)
                    
                    poss = []
                    #poss.append(current_vector["poss"][4])
                    target = current_vector["poss"][5]
                    config.log.logger.info(
                        "放置最终段目标: x={:.2f} y={:.2f} z={:.2f} u={} v={} w={}".format(
                            target['x'], target['y'], target['z'],
                            target['u'], target['v'], target['w']))
                    poss.append(target)
                    links1 += self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action22()   # 先闭合到(读取位置-5)微松
                    links1 += self.setLinks.links_action5(1)   # 等 1s
                    links1 += self.setLinks.links_action3()    # 再闭合到默认位置
                    links1 += self.setLinks.links_action5(1) 
                   
                    self.links = links1
                    action = 2
                    
            if action == 2:
                if self.getStep() == False: 
                    vector6 = [vector2[0],vector2[1],500]
                    vector8 = [vector2[0],vector2[1],500]
                    euler6 = euler2
                    euler7 = { 'u':0, 'v':90, 'w':-90}
                    poss = []
                    vector6_1 = Tmodule.Assembly(vector6,euler6)
                    vector7_1 = Tmodule.Assembly(vector6,euler7)
                    vector8_1 = Tmodule.Assembly(vector8,euler6)
                    poss.append(vector6_1)
                    
                    links1 = self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7()   # 等抬升/移动到位后再发下一条 WayPoint2，避免 20018
                    
                    poss = []
                    poss.append(vector7_1)
                    vector3 = [-97.788,-37.400,86.149,-192.845,26.824,-167]
                    config.currentaxle = copy.deepcopy(vector3)
    
                    links1 += self.setLinks.links_action8(poss)
                    # 放纱完成抬起后不再“张开75mm→等1s→闭合”：直接闭合到 0mm，并在下一步运动中同时完成
                    links1 += self.setLinks.links_action21()
                    links1 += self.setLinks.links_action7() 
                    
                    self.links = links1
                    action = 3
            if action == 3:
                if self.getStep() == False: 
                    return  vector7_1


    #从托盘或者载台抓纱
    def grab3 (self,vector,euler,vector1,euler1,vector2,euler2,limitH1,limitH2):
                  #   起始点，       夹取点，         放置点
        action = 0
        while config.moveState != True:
            if self.motion_fault is not None:
                raise MotionFault(self.motion_fault)
            if self.cancel_evt.is_set():
                raise TaskCancelled()
            if action == 0:
                if self.getStep() == False: 
                    poss = []
                    current_vector = self.recognition(vector,euler,vector1,euler1,limitH1,-9999)
                    poss = current_vector["poss"]
                    vector100_1 = current_vector["vector1_1"]

                    links1 = []
                    
                    links1 += self.setLinks.links_action4(poss,1000) 
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action2() 
                    links1 += self.setLinks.links_action5(1) 
    
                    self.links = links1
                    action = 1
                
            if action == 1:
                if self.getStep() == False: 
                    links1 = []
                    current_vector = self.recognition3(vector1,euler1,vector2,euler2,limitH1,limitH2)
                    
                    vector10 = copy.deepcopy(vector1)
                    vector10[2] = 500
                    euler10 = { 'u':0, 'v':90, 'w':-90}
                    euler11 = { 'u':0, 'v':90, 'w':90}
                    
                    poss = []
                    poss.append(current_vector["poss"][0])
                    links1 += self.setLinks.links_action8(poss)
                    
                    poss = []
                    current_vector = self.recognition3(vector10,euler10,vector2,euler11,limitH1,limitH2)
                    poss.append(current_vector["poss"][0])
                    poss.append(current_vector["poss"][1])
                    poss.append(current_vector["poss"][2])
                    poss.append(current_vector["poss"][3])
                    

                    vector200 = [3,-37.400,86.149,-192.845,26.824,-167]
                    config.currentaxle = copy.deepcopy(vector200)
                    links1 += self.setLinks.links_action8(poss)
                    
                    current_vector = self.recognition3(vector2,euler11,vector2,euler2,limitH1,limitH2)
                    poss = []
                    poss.append(current_vector["poss"][4])
                    poss.append(current_vector["poss"][5])
                    links1 += self.setLinks.links_action8(poss)
                    links1 += self.setLinks.links_action7() 
                    links1 += self.setLinks.links_action3()
                    links1 += self.setLinks.links_action5(1) 
                   
                    self.links = links1
                    action = 2
                    
            if action == 2:
                if self.getStep() == False: 
                    vector6 = [vector2[0],vector2[1],500]
                    euler6 = euler2
                    euler7 = { 'u':0, 'v':90, 'w':90}
                    
                    poss = []
                    vector6_1 = Tmodule.Assembly(vector6,euler6)
                    poss.append(vector6_1)
                    links1 = self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7()   # 等抬升/移动到位后再发下一条 WayPoint2，避免 20018
                    
                    poss = []
                    vector7_1 = Tmodule.Assembly(vector6,euler7)
                    poss.append(vector7_1)
                    vector200 = [87,-37.400,86.149,-192.845,26.824,-167]
                    config.currentaxle = copy.deepcopy(vector200)
                    links1 += self.setLinks.links_action8(poss)
                    links1 += self.setLinks.links_action7() 
                    
                    self.links = links1
                    action = 3
            if action == 3:
                if self.getStep() == False: 
                    return  vector7_1

                   

    def monivisual(self,link):
        print(link)
        time.sleep(0.1)
        point1 = Coordinate(1,2,3)
        point2 = Coordinate(4,5,6)
        point3 = Coordinate(7,8,9)
        ident = identRuseult()
        ident.Grab.append(point1)
        ident.Code.append(point2)
        ident.Code.append(point3)
        ident.UpperHook.append(point1)
        ident.UpperHook.append(point2)
        ident.UpperHook.append(point3)
        ident.BottomHook.append(point1)
        ident.BottomHook.append(point2)
        ident.BottomHook.append(point3)
        ident.Location.append(point1)
        ident.Location.append(point2)
        ident.Location.append(point3)

        print(ident.Results)
        print(ident.SpindlesNum)
        print(ident.Grab[0].x)
        print(ident.Grab[0].y)
        print(ident.Grab[0].z)
        print(ident.UpperHook[1].x)

        return True,ident

class Coordinate:
    def __init__(self,x,y,z):
        self.x = x
        self.y = y
        self.z = z

class identRuseult:
    def __init__(self):
        self.Mode = 0x83 #功能码
        self.Grab = [] #抓取坐标（纱锭坐标）
        self.Code = [] #二维码坐标
        self.UpperHook =[] #上挂钩
        self.BottomHook = [] #下挂钩
        self.Location = [] #放置位置
        self.Exception = 0 #异常代码
        self.Results = True #识别结果
        self.SpindlesNum = 3 #纱锭个数
        self.ID = "VISUAL"  #流水号
        self.State = 0 #状态（暂时没用）
        #11.20 10.23MoveJ_3 


# robot.py 里写的是 SingleAction2(...)，而本文件的类名是 SingleAction（与 ActionSingle.py 同名）。
# 提供别名，避免启动时报 name 'SingleAction2' is not defined。
SingleAction2 = SingleAction
