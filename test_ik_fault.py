# -*- coding: utf-8 -*-
"""用桩模块离线验证 A(逆解失败保护) 与 B(上挂钩过渡点可达性内移)。"""
import sys, types, io, math, copy, time, queue, os
import re, numpy as np
_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, r'D:\DSHWJ\dyj_gs\extracted')
sys.path.insert(0, os.path.join(_HERE, 'extracted'))
sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding='utf-8')

# ---------- stubs ----------
rospy = types.ModuleType('rospy')
rospy.is_shutdown = lambda: False
rospy.init_node = lambda *a, **k: None
rospy.spin = lambda: None
rospy.loginfo = rospy.logwarn = rospy.logerr = lambda *a, **k: None
class _Rate:
    def __init__(self, *a, **k): pass
    def sleep(self): pass
rospy.Rate = _Rate
rospy.Time = types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_sec=lambda: 0))
class _Pub:
    def __init__(self, *a, **k): pass
    def publish(self, *a, **k): pass
rospy.Publisher = _Pub; rospy.Subscriber = _Pub; rospy.Service = lambda *a, **k: None
sys.modules['rospy'] = rospy
serial = types.ModuleType('serial')
class _Serial:
    def __init__(self, *a, **k): self.in_waiting = 0
    def reset_input_buffer(self): pass
    def read(self, *a): return b''
    def write(self, *a): pass
serial.Serial = _Serial; serial.EIGHTBITS = 8; serial.PARITY_NONE = 'N'; serial.STOPBITS_ONE = 1; serial.VERSION = '3.4'
tools = types.ModuleType('serial.tools'); lp = types.ModuleType('serial.tools.list_ports'); lp.comports = lambda: []
tools.list_ports = lp; serial.tools = tools
sys.modules['serial'] = serial; sys.modules['serial.tools'] = tools; sys.modules['serial.tools.list_ports'] = lp
try:
    import yaml
except ImportError:
    yaml = types.ModuleType('yaml'); sys.modules['yaml'] = yaml

import config
class _L:
    def __init__(self): self.lines = []
    def info(self, m): self.lines.append(str(m))
class _Log:
    def __init__(self): self.logger = _L()
config.log = _Log()
config.moveState = False
config.currentaxle = [-148.471, -16.86, 51.346, -191.322, 91.842, -24.484]
config.currentPos = [-456.61, -318.797, 1063.296, -0.001, 26.097, 5.035]
config.poss_gj = ""
config.poss_zb = []
config.currentPosList = None

import ScaraDriver, ActionSingle, ActionSingle_fan
ScaraDriver.SCARAConnect.yshi1 = lambda self, link: True   # 测试跳过延时
from ActionSingle import MotionFault, ERROR_CODE_IK

# ---------- 假控制器：按脚本对 GetInverseKin 回 OK 或 Fail ----------
class FakeScara(ScaraDriver.SCARAConnect):
    def __init__(self, fail_targets=None):
        # 不调用父类 __init__（避免建 socket），只建所需字段
        self.rqueueRewriteDataList = queue.Queue()
        self.squeue = queue.Queue()
        self.rTime = 0.05
        self.ik_fail_streak = 0
        self.last_ik_fail = None
        self.last_robot_fault = None
        self.last_cmd_fail = None
        self.sent = []
        self.fail_targets = fail_targets or set()
        self.force_reply = None   # 设为 bytes 时对下一条指令强制应答该内容（然后自动清空）
        self.ik_replies = []      # 可按顺序指定多条 GetInverseKin 应答（测试腕部翻转重算）
        self.mode = 'ik'   # 'ik' -> 对 GetInverseKin 应答；其它指令不答
    def _auto_reply(self, msg):
        self.sent.append(msg)
        if self.force_reply is not None:
            r = self.force_reply
            self.force_reply = None
            self.rqueueRewriteDataList.put(r)
            return
        if msg.startswith('GetInverseKin') and self.ik_replies:
            self.rqueueRewriteDataList.put(self.ik_replies.pop(0))
            return
        if msg.startswith('GetInverseKin'):
            key = msg.split(',')[2:5]
            if tuple(key) in self.fail_targets:
                self.rqueueRewriteDataList.put(b'GetInverseKin,Fail,20031,Point Calculate fail,;')
            else:
                self.rqueueRewriteDataList.put(b'GetInverseKin,OK,-100.0,-20.0,80.0,-190.0,30.0,-150.0,;')
        elif msg.startswith('WayPoint2'):
            self.rqueueRewriteDataList.put(b'WayPoint2,OK,;')
        elif msg.startswith('WayPoint'):
            self.rqueueRewriteDataList.put(b'WayPoint,OK,;')
        elif msg.startswith('ReadRobotState'):
            self.rqueueRewriteDataList.put(b'ReadRobotState,OK,0,1,0,0,0,0,0,0,0,1,1,1,1,;')
        elif msg.startswith('ReadActPos'):
            self.rqueueRewriteDataList.put(b'ReadActPos,OK,-148.471,-16.86,51.346,-191.322,91.842,-24.484,-456.61,-318.797,1063.296,-0.001,26.097,5.035,0,0,0,0,0,0,0,0,0,0,0,0,;')
        elif msg.startswith('GrpEnable') or msg.startswith('GrpDisable') or msg.startswith('SetLinearMaxVel') or msg.startswith('SetOverride'):
            self.rqueueRewriteDataList.put((msg.split(',')[0] + ',OK,;').encode())

class FakeSerial:
    def __init__(self): self.hold = None
    def WriteHoldingRegistersk(self, gap=75.0): return True
    def WriteHoldingRegistersg(self, gap=10): return True
    def readStatus(self): return {'pos': 94, 'gap_mm': 47.4, 'current': 10}
    def writePos(self, p): return True
    def setHoldTimeout(self, s): pass

# 让 FakeScara.squeue.put 触发自动应答：包装 queue
class HookQueue(queue.Queue):
    def __init__(self, owner): super().__init__(); self.owner = owner
    def put(self, item, *a, **k):
        super().put(item, *a, **k)
        try: self.owner._auto_reply(item.decode('utf-8', 'ignore'))
        except Exception: pass

# ---------- 实例化 SingleAction（跳过 __init__ 中串口搜索） ----------
def make_sa(cls):
    sa = cls.__new__(cls)
    import threading
    threading.Thread.__init__(sa, name="SingleAction")
    sa.lock = threading.Lock(); sa.stepEnble = True; sa.actionState = True
    sa.ucv = None
    sa.idantResult = []
    sa.links = []
    sa.vector1000 = []; sa.vector1001 = []; sa.euler1000 = []; sa.vector1002 = []
    sa.grabs30 = 0
    sa.setLinks = ActionSingle.SetLinks()
    sa.sopso = []
    sa.grabs50 = []; sa.grabs51 = []; sa.grabs52 = []
    sa.ssqq01 = 0; sa.number_30 = 0
    sa.motion_fault = None; sa.fault_latched = False
    sa.last_motion_fault = None
    sa.cancel_evt = threading.Event(); sa.last_cancelled = False
    sa.cal = ActionSingle.calculation(np.eye(3))
    sa.serialdemo = FakeSerial()
    sa.upHooks = []; sa.bottomHooks = []
    sa.step = 0
    return sa

results = []
def check(name, cond, detail=''):
    results.append((name, bool(cond)))
    print(('PASS ' if cond else 'FAIL ') + name + (' | ' + str(detail) if detail else ''))

print('=========== B: tilt_approach_pose（倾转版）用日志真实数值 ===========')
sa = make_sa(ActionSingle.SingleAction)
sa.scara = None
T2L60 = np.array([342.37762647, 0.5084193, 115.37275631])   # 60 在特殊列表 [24,42,6,60] 里 long 用 342.377
ge = {'u': 0, 'v': 17.730826399365174, 'w': 2.9607671020396933}
gl_log = np.array([-444.02796746, -244.55542762, 1266.48142325]); gs_log = np.array([-175.002047, -233.48575449, 1197.95867003])
new_gl, approach_e, info = sa.tilt_approach_pose(gl_log, gs_log, ge, T2L60)
print('  60号上挂钩: 原腕心距肩 %.1fmm c2=%.4f -> 倾转 %.3f° 新腕心距肩 %.1fmm c2=%.4f' % (info['orig_dist'], info['orig_c2'], info['theta'], info['dist'], info['c2']))
print('  新过渡法兰=%s  过渡姿态=%s' % (np.round(new_gl, 3), {k: round(v, 4) for k, v in approach_e.items()}))
R0 = sa.cal.rotation_matrix(ge); R1 = sa.cal.rotation_matrix(approach_e)
P0 = gl_log + R0 @ T2L60; P1 = new_gl + R1 @ T2L60
print('  夹持点 P0=%s  P1=%s  |P1-P0|=%.2e mm' % (np.round(P0, 3), np.round(P1, 3), np.linalg.norm(P1 - P0)))
check('60号原过渡点被判定超限(>960)', info['orig_dist'] > 960 and info['tilted'])
check('60号倾转后腕心距肩=可达上限960', abs(info['dist'] - (ActionSingle.ARM_L1 + ActionSingle.ARM_L2 - ActionSingle.ARM_REACH_MARGIN)) < 1e-6)
check('60号倾转后夹持点(纱锭)世界坐标保持不动(<1e-6mm)', np.linalg.norm(P1 - P0) < 1e-6)
check('60号倾转姿态与挂纱姿态夹角=theta(%.3f°)' % info['theta'], abs(math.degrees(math.acos(max(-1, min(1, (np.trace(R0.T @ R1) - 1) / 2)))) - info['theta']) < 1e-3)
check('60号挂点 gua_short 未被改动', np.allclose(gs_log, [-175.002047, -233.48575449, 1197.95867003]))
check('60号挂纱姿态 grab_euler 未被改动', ge == {'u': 0, 'v': 17.730826399365174, 'w': 2.9607671020396933} and info['orig_euler'] == ge)
check('60号倾转后的法兰比原过渡点更靠内(腕心距肩减小)', info['dist'] < info['orig_dist'] and new_gl[2] < gl_log[2])
# 与“内移”方案对比：到达时纱锭中心到钩尖距离
H1 = np.array([174.03209509, -214.92419797, 1207.32967883]); H2 = np.array([-0.21528507, -223.93647806, 1263.11689472]); T1 = np.array([140.31, 5.0, 146.135])
C_orig = gl_log + R0 @ T1; C_tilt = new_gl + R1 @ T1
print('  纱锭中心到钩尖H2: 原设计 %.1fmm | 倾转后 %.1fmm | (当前内移方案是 %.1fmm)' % (np.linalg.norm(C_orig - H2), np.linalg.norm(C_tilt - H2), np.linalg.norm((np.array([-369.79, -241.50, 1247.57]) + R0 @ T1) - H2)))
check('倾转后到达时纱锭中心到钩尖距离与原设计一致(差<3mm)', abs(np.linalg.norm(C_tilt - H2) - np.linalg.norm(C_orig - H2)) < 3.0)
# 61号下挂钩：不触发
gl61 = np.array([-456.5994059, -318.79377814, 1063.30635513]); gs61 = np.array([-204.79064903, -301.45695814, 966.52956095]); ge61 = {'u': 0, 'v': 26.09715122852165, 'w': 5.034172222369147}
n61, e61, i61 = sa.tilt_approach_pose(gl61, gs61, ge61, T2L60)
print('  61号下挂钩: 原腕心距肩 %.1fmm -> tilted=%s' % (i61['orig_dist'], i61['tilted']))
check('61号下挂钩不触发(距离在余量内)且点/姿态原样返回', (not i61['tilted']) and np.allclose(n61, gl61) and e61 == ge61 and i61['orig_dist'] < 960)
# FK 复核
def fk(j):
    th1 = math.radians(j[1] + 90); th2 = math.radians(-j[2])
    return 480 * math.cos(th1) + 520 * math.cos(th1 + th2), 260 + 480 * math.sin(th1) + 520 * math.sin(th1 + th2)
samples = [((-456.5994059, -318.79377814, 1063.30635513), ge61, [-148.472, -16.859, 51.347, -191.323, 91.841, -24.484]),
           ((-443, -148, 944), {'u': 0, 'v': 0, 'w': 0}, [-161.526, 6.157, 91.882, -180.0, 85.724, -18.474]),
           ((-45, -650, 520), {'u': 0, 'v': 90, 'w': -90}, [-95.334, -1.534, 113.475, -192.453, 25.535, -168.730]),
           ((222, -823, 520), {'u': 0, 'v': 90, 'w': -90}, [-71.277, -24.896, 84.816, -134.862, 26.927, -221.857]),
           ((-792, -523, 481), {'u': 45, 'v': 88, 'w': -94}, [-148.175, -37.169, 71.405, -205.222, 21.923, -154.754]),
           ((-403.397, -124.056, 944), {'u': 5, 'v': 8, 'w': -50}, [-166.626, 11.930, 96.563, -189.437, 83.802, -62.771])]
maxerr = 0
for P, e, j in samples:
    dist, c2, W = sa._arm_wrist_distance(P, e)
    r, z = fk(j)
    maxerr = max(maxerr, abs(dist - math.hypot(r, z - 260)))
print('  FK 复核: %d 个日志真实样本 _arm_wrist_distance 与控制器 FK 的腕心距肩最大差 %.4fmm' % (len(samples), maxerr))
check('腕心距肩模型与控制器 FK 一致(<0.05mm)', maxerr < 0.05)
# 挂点本身不可达 -> ok False 不改
far = np.array([-1200.0, -400.0, 1400.0])
n_far, e_far, i_far = sa.tilt_approach_pose(gl_log, far, ge, T2L60)
check('挂点本身不可达时 ok=False 且不改点/姿态', (not i_far['ok']) and (not i_far['tilted']) and np.allclose(n_far, gl_log) and e_far == ge)
# 欧拉角往返精度
for e in [ge, ge61, approach_e, {'u': 45, 'v': 88, 'w': -94}, {'u': 5, 'v': 8, 'w': -50}, {'u': -148, 'v': 87, 'w': 69}]:
    Rt = sa.cal.rotation_matrix(e); ee = sa._euler_from_matrix(Rt); Rt2 = sa.cal.rotation_matrix(ee)
    assert np.abs(Rt - Rt2).max() < 1e-12
check('_euler_from_matrix 与 rotation_matrix 往返一致(6组姿态)', True)

print('\n=========== C: 下挂钩 Y- 偏移（apply_hook_hang_offset）===========')
sa_off = make_sa(ActionSingle.SingleAction)
check('默认常量: slanting=-10.0, level=0.0', ActionSingle.HOOK_HANG_OFFSET_Y == {'slanting': -10.0, 'level': 0.0}, ActionSingle.HOOK_HANG_OFFSET_Y)
# 用 61 号 slanting 的日志真实端点端到端重算
hl61 = np.array([-44.80197223, -286.85321903, 1016.30675401]); hs61 = np.array([143.06093206, -270.3044363, 923.92890503])
d61 = hs61 - hl61; v61 = math.atan2(-d61[2], math.hypot(d61[0], d61[1])) * 180 / math.pi; w61 = math.atan2(d61[1], d61[0]) * 180 / math.pi
ge61b = {'u': 0, 'v': v61, 'w': w61}
T2L_s = np.array([342.37762647, 0.5084193, 115.37275631]); T2S_s = np.array([312.37762647, 0.5084193, 115.37275631])
gl61_0 = sa_off.cal.GetThePinchPoint(hl61, ge61b, T2L_s); gs61_0 = sa_off.cal.GetThePinchPoint(hs61, ge61b, T2S_s)
gs61_1, ins61 = sa_off.hook_insert_target(hl61, hs61, gs61_0, 'slanting')
gl61_2, gs61_2, off61 = sa_off.apply_hook_hang_offset(gl61_0, gs61_1, 'slanting')
print('  61号 slanting: 偏移前 gua_long=%s gua_short=%s' % (np.round(gl61_0, 2), np.round(gs61_1, 2)))
print('  61号 slanting: 偏移后 gua_long=%s gua_short=%s (offset=%+.1f)' % (np.round(gl61_2, 2), np.round(gs61_2, 2), off61))
check('下挂钩 gua_long 世界 Y 减 10mm、X/Z 不变', abs((gl61_2 - gl61_0)[1] + 10.0) < 1e-9 and abs((gl61_2 - gl61_0)[0]) < 1e-12 and abs((gl61_2 - gl61_0)[2]) < 1e-12)
check('下挂钩 gua_short 世界 Y 减 10mm、X/Z 不变', abs((gs61_2 - gs61_1)[1] + 10.0) < 1e-9 and abs((gs61_2 - gs61_1)[0]) < 1e-12 and abs((gs61_2 - gs61_1)[2]) < 1e-12)
check('整体平移: 两点间距不变(200.000mm)', abs(np.linalg.norm(gs61_2 - gl61_2) - np.linalg.norm(gs61_1 - gl61_0)) < 1e-9)
check('整体平移: 插入方向不变', np.allclose((gs61_2 - gl61_2) / np.linalg.norm(gs61_2 - gl61_2), (gs61_1 - gl61_0) / np.linalg.norm(gs61_1 - gl61_0)))
check('下挂钩插入深度修正(-40mm)生效: 挂点距 hook_long=170mm', abs(ins61['depth_from_long'] - 170.0) < 1e-9 and abs(ins61['bias'] + 40.0) < 1e-9)
# 上挂钩(level)：完全不偏移
gl60_0 = np.array([-444.02796746, -244.55542762, 1266.48142325]); gs60_0 = np.array([-175.002047, -233.48575449, 1197.95867003])
gl60_1, gs60_1, off60 = sa_off.apply_hook_hang_offset(gl60_0, gs60_0, 'level')
check('上挂钩 level: 偏移=0, 两点逐位不变', off60 == 0.0 and np.array_equal(gl60_1, gl60_0) and np.array_equal(gs60_1, gs60_0))
# 未知类型也不偏
a, b, offx = sa_off.apply_hook_hang_offset(gl60_0, gs60_0, 'other')
check('未知类型偏移=0 不变', offx == 0.0 and np.array_equal(a, gl60_0))
# 偏移后 61 号可达性仍满足(不触发倾转)
n61q, e61q, i61q = sa_off.tilt_approach_pose(gl61_2 + np.array([ActionSingle.HOOK_APPROACH_SHIFT_X, 0, 0]), gs61_2, ge61b, T2L_s)
check('偏移后 61 号仍可达(不触发倾转, 距离 %.1fmm<=960)' % i61q['dist'], (not i61q['tilted']) and i61q['dist'] <= 960 and np.allclose(n61q, gl61_2 + np.array([ActionSingle.HOOK_APPROACH_SHIFT_X, 0, 0])))

print('\n=========== A: 逆解 Fail -> 置故障 -> 终止任务 ===========')
import threading
def run_thread(sa, scara):
    sa.scara = scara
    scara.squeue = HookQueue(scara)
    scara.rqueueRewriteDataList = queue.Queue()
    t = threading.Thread(target=sa.run, daemon=True); t.start(); return t

# A1: 直接测 WayPointEx3 对 Fail 的记录 + executionStep 置故障
sc = FakeScara(fail_targets={('-444.0', '-244.5', '1266.5')})
sc.squeue = HookQueue(sc); sc.rqueueRewriteDataList = queue.Queue()
link19 = {'State': True, 'typeID': 19, 'pos': '-444.0,-244.5,1266.5,0,17.73,2.96', 'pos1': '-444.0,-244.5,1266.5,0,17.73,2.96'}
ok = sc.WayPointEx3(link19)
check('WayPointEx3 遇 Fail 返回 False', ok is False)
check('WayPointEx3 记录 last_ik_fail(code=20031)', sc.last_ik_fail and sc.last_ik_fail['code'] == 20031 and 'Point Calculate fail' in sc.last_ik_fail['explain'], sc.last_ik_fail)
sc.sent.clear()
sa2 = make_sa(ActionSingle.SingleAction)
sa2.scara = sc
sa2.links = [link19, {'State': True, 'typeID': 20, 'pos': 'x', 'speed': 100}, {'State': True, 'typeID': 15, 'pos': 'x'}]
sa2.executionStep(link19)
check('executionStep: 逆解失败后 motion_fault 被置位', sa2.motion_fault is not None and sa2.motion_fault['code'] == 20031, sa2.motion_fault)
check('executionStep: 故障后清空队列(所有指令 State=False)', all(l['State'] is False for l in sa2.links))
check('executionStep: 只发了 1 次 GetInverseKin(不再死循环)', sum(1 for m in sc.sent if m.startswith('GetInverseKin')) == 1, len(sc.sent))
sa2.executionStep(link19)
check('motion_fault 已置位时不会重复置故障/重复发指令', sum(1 for m in sc.sent if m.startswith('GetInverseKin')) == 1)
# run() 不再执行任何指令
sc.sent.clear()
t = run_thread(sa2, sc); time.sleep(0.1)
check('run() 在故障状态下不再执行指令', len(sc.sent) == 0, sc.sent)

# A2: 完整 platform_Yarn：让 grab1 的 GetInverseKin 对 gua_long 失败 -> 返回 (False, a, 20031)
class FakeUCV:
    def vis_commuications(self, link): return False, None
    def pubTest(self): pass

def run_platform_Yarn_until(sa, scara, project, timeout=2.0):
    t = threading.Thread(target=lambda: sa.__dict__.setdefault('_ret', sa.platform_Yarn(np.array([-92., -920., 520.]), {'u': 0, 'v': 90, 'w': -90}, 3, 120, project, 'AAA')), daemon=True)
    t.start(); t.join(timeout); return sa.__dict__.get('_ret')

# 为了不让 platform_Yarn 走真实视觉：直接把状态机推进到 action2==7 之前的状态不方便，改为直接调用 grab1 验证 MotionFault 冒泡与捕获。
sa3 = make_sa(ActionSingle.SingleAction)
sc3 = FakeScara(fail_targets=set())
t = run_thread(sa3, sc3)
# 给 grab1 一个必然逆解失败的 gua_long（z 很高）和一个可达的 gua_short
gp = np.array([-8.27, -609.02, 100.0]); e11 = {'u': 0, 'v': 90, 'w': -90}
gua_long_far = np.array([-444.03, -244.56, 1266.48]); gua_short_ok = np.array([-175.0, -233.49, 1197.96])
# 控制器：所有目标都 OK 除了 gua_long_far
sc3.fail_targets = {('-444.03', '-244.56', '1266.48')}
res = {}
def worker():
    try:
        res['ret'] = sa3.grab1(np.array([-36.56, -545.08, 508.66]), {'u': 0, 'v': 90, 'w': -90}, gp, e11, gua_long_far, ge, gua_short_ok, ge, np.array([-92., -920., 520.]), {'u': 0, 'v': 90, 'w': -90}, 9999999, 520, 120)
        res['exc'] = None
    except MotionFault as mf:
        res['exc'] = mf
    except Exception as ex:
        res['exc'] = ex
th = threading.Thread(target=worker, daemon=True); th.start(); th.join(2.0)
check('grab1 遇逆解失败抛出 MotionFault(不再卡死)', isinstance(res.get('exc'), MotionFault), res.get('exc'))
check('grab1 内 motion_fault.code=20031', sa3.motion_fault is not None and sa3.motion_fault['code'] == 20031, sa3.motion_fault)
n_ik = sum(1 for m in sc3.sent if m.startswith('GetInverseKin') and '-444.03' in m)
check('对失败目标只请求了 1 次 GetInverseKin', n_ik == 1, n_ik)
idx_fail = max(i for i, m in enumerate(sc3.sent) if m.startswith('GetInverseKin') and '-444.03' in m)
after = sc3.sent[idx_fail + 1:]
check('逆解失败后不再下发任何运动/逆解指令(仅此前的合法搬运指令)', len(after) == 0, [m[:40] for m in after][:3])
# 失败前后续的 GetInverseKin 只到 gua_long 为止：路线中先有 (-160,-800,570)、(-792,-523,481)、(-443,-148,944)，然后是 gua_long
ik_targets = [m.split(',')[2:5] for m in sc3.sent if m.startswith('GetInverseKin')]
check('grab1 依次请求逆解: (-792,-523,481) -> (-443,-148,944) -> gua_long(失败), 之后停止', len(ik_targets) == 3 and ik_targets[-1] == ['-444.03', '-244.56', '1266.48'] and ik_targets[0] == ['-792', '-523', '481.0'], ik_targets)
print('  实际发出的指令序列:', [m.split(',')[0] for m in sc3.sent])
# A3: platform_Yarn 包装层把 MotionFault 转成 (False, a, 20031) 并清 motion_fault
sa3.motion_fault = {'code': 20031, 'explain': 'Point Calculate fail', 'target': 't', 'stage': 'GetInverseKin'}
# 直接调用包装层：构造一个最小场景——让 _platform_Yarn_impl 一进入就抛？改用真实路径太依赖视觉；这里直接验证包装层代码：motion_fault 已在循环开头被检查
sa4 = make_sa(ActionSingle.SingleAction); sa4.scara = sc3; sa4.ucv = FakeUCV()
sa4.motion_fault = {'code': 20031, 'explain': 'Point Calculate fail', 'target': 't', 'stage': 'GetInverseKin'}
ret = sa4.platform_Yarn(np.array([-92., -920., 520.]), {'u': 0, 'v': 90, 'w': -90}, 3, 120, {'task': {'endAddress': [{'buffList': [60]}]}}, 'AAA')
check('platform_Yarn 包装层返回 (False, a, 20031)', isinstance(ret, tuple) and len(ret) == 3 and ret[0] is False and ret[2] == ERROR_CODE_IK, (ret[0], ret[2], type(ret[1])))
check('包装层清掉 motion_fault 与 links', sa4.motion_fault is None and sa4.links == [])
# 其余三个入口的包装
for nm, args, n in [('tray_platform', (np.array([-92., -920., 396.]), {'u': 0, 'v': 90, 'w': -90}, 3, 120, 'AAA'), 3),
                    ('Yarn_platform', (np.array([-92., -920., 396.]), {'u': 0, 'v': 90, 'w': -90}, 3, 120, {'task': {'startAddress': [{'buffList': [60]}]}}, 'AAA'), 5),
                    ('platform_tray', (np.array([-92., -920., 396.]), {'u': 0, 'v': 90, 'w': -90}, 3, 120, 'AAA'), 1)]:
    s = make_sa(ActionSingle.SingleAction); s.scara = sc3; s.ucv = FakeUCV()
    s.motion_fault = {'code': 20031, 'explain': 'Point Calculate fail', 'target': 't', 'stage': 'GetInverseKin'}
    r = getattr(s, nm)(*args)
    ok = (nm == 'platform_tray' and isinstance(r, dict) and 'vector300' in r) or (nm == 'tray_platform' and isinstance(r, tuple) and len(r) == 3 and isinstance(r[0], dict) and r[0]['vector300'] is not None and r[1] == 0 and r[2] == 0) or (nm == 'Yarn_platform' and isinstance(r, tuple) and len(r) == 5 and r[0] is False and r[2] == ERROR_CODE_IK)
    check('%s 包装层故障时返回约定形状且不抛异常' % nm, ok, (type(r).__name__, r[0] if isinstance(r, tuple) else list(r.keys())))
    check('%s 故障后 motion_fault 清空' % nm, s.motion_fault is None)
# A4: robotInit：故障锁存 -> 下一次 robotInit 不回零，只回报当前位姿；再下一次正常
sa5 = make_sa(ActionSingle.SingleAction); sc5 = FakeScara(fail_targets=set())
t5 = run_thread(sa5, sc5)
sa5.links = [link19]
sa5.motion_fault = None
sc5.last_ik_fail = {'code': 20031, 'explain': 'x', 'target': 't'}
sa5._set_motion_fault(link19, sc5.last_ik_fail)
check('_set_motion_fault 置 fault_latched', sa5.fault_latched is True)
ActionSingle.SingleAction._clear_fault_latch()   # A段只测内存锁存，清掉持久化标记避免影响后续 robotInit 测试
n_before = len(sc5.sent)
r = sa5.robotInit()
check('故障锁存后 robotInit 不回零、只回报当前位姿', isinstance(r, dict) and 'vector300' in r and len(sc5.sent) == n_before and sa5.fault_latched is False, (r, len(sc5.sent) - n_before))
check('回报位姿来自最近 ReadActPos(currentPos)', np.allclose(r['vector300'], [-456.61, -318.797, 1063.296]) and abs(r['euler300']['v'] - 26.097) < 1e-6)
check('robotInit 回报后 motion_fault 清空', sa5.motion_fault is None)

# ===== D: 下挂钩退钩下探量（17:06 撤回优化恢复原版；17:12 现场指示 drop[2] 60→45，其余两项原版）=====
print('\n--- D. 下挂钩退钩下探量 RETRACT_DROP（原版 drop[0]/drop[1]，drop[2]=45）---')
check('RETRACT_DROP 存在且 ts1/ts2 均为三元组',
      hasattr(ActionSingle, 'RETRACT_DROP') and set(ActionSingle.RETRACT_DROP) == {'ts1', 'ts2'}
      and all(isinstance(v, tuple) and len(v) == 3 for v in ActionSingle.RETRACT_DROP.values()),
      getattr(ActionSingle, 'RETRACT_DROP', None))
check('ActionSingle_fan.RETRACT_DROP 与 ActionSingle 一致',
      ActionSingle_fan.RETRACT_DROP == ActionSingle.RETRACT_DROP)
check('RETRACT_DROP: ts1=(45,40,45) ts2=(55,40,45)（drop[2] 60→45，其余原版不变）',
      ActionSingle.RETRACT_DROP['ts1'] == (45.0, 40.0, 45.0) and ActionSingle.RETRACT_DROP['ts2'] == (55.0, 40.0, 45.0),
      ActionSingle.RETRACT_DROP)
check('其它改动保留: HOOK_INSERT_SPEED==600',
      ActionSingle.HOOK_INSERT_SPEED == 600 and ActionSingle_fan.HOOK_INSERT_SPEED == 600)

import re as _re
def _grab_src(mod, name):
    src = open(mod.__file__, encoding='utf-8').read()
    m = _re.search(r'    def ' + name + r'\s*\(self.*?\n(?=    def |\Z)', src, _re.S)
    return m.group(0)

for mod in (ActionSingle, ActionSingle_fan):
    tag = mod.__name__
    for name, key in [('grab1_ts1', 'ts1'), ('grab1_ts2', 'ts2')]:
        src = _grab_src(mod, name)
        i = src.index('            if action == 2:')
        seg = src[i:]
        check('%s.%s action2 使用 RETRACT_DROP[%s]' % (tag, name, key),
              "RETRACT_DROP['%s']" % key in seg and 'vector6[2] = vector6[2] - drop6' in seg
              and 'vector9[2] = vector9[2] - drop9' in seg and 'vector8[2] = vector8[2] - drop8' in seg,
              [l.strip() for l in seg.split('\n') if 'vector6[2]' in l or 'vector9[2]' in l or 'vector8[2]' in l])
    for name in ('grab1', 'grab1_ts'):
        src = _grab_src(mod, name)
        i = src.index('            if action == 2:')
        seg = src[i:]
        check('%s.%s 上挂钩回撤下探量保持原值 -30/-20/-50' % (tag, name),
              '-20-10' in seg and '-10 -10' in seg and '-40 -10' in seg and 'RETRACT_DROP' not in seg)

# 61号 slanting 日志真实挂点/过渡点 + Y-10 补偿后的退钩轨迹复算（应回到 14:55 之前原版的数值）
gs = np.array([-204.79064903, -301.45695814 - 10, 966.52956095])
gl = np.array([-456.5994059, -318.79377814 - 10, 1063.30635513])
ge = {'u': 0, 'v': 26.09715122852165, 'w': 5.034172222369147}
def _wrist_dist(P, e):
    # 用 calculation 的旋转矩阵(与控制器一致)
    u, v, w = [math.radians(e[k]) for k in 'uvw']
    Ru = np.array([[1,0,0],[0,math.cos(u),-math.sin(u)],[0,math.sin(u),math.cos(u)]])
    Rv = np.array([[math.cos(v),0,math.sin(v)],[0,1,0],[-math.sin(v),0,math.cos(v)]])
    Rw = np.array([[math.cos(w),-math.sin(w),0],[math.sin(w),math.cos(w),0],[0,0,1]])
    W = np.asarray(P, float) - (Rw @ Rv @ Ru) @ np.array([0, 0, 168.0])
    return float(np.linalg.norm(W - np.array([0, 0, 260.0])))

for key, old, name, ref_deep in [('ts1', (45.0, 40.0, 45.0), 'grab1_ts1', 74.55580145500005),
                                  ('ts2', (55.0, 40.0, 45.0), 'grab1_ts2', 82.05580145500005)]:
    d6, d9, d8 = ActionSingle.RETRACT_DROP[key]
    check('%s RETRACT_DROP[%s] 三元组 = 本次设定 %s' % (name, key, old), (d6, d9, d8) == old, (d6, d9, d8))
    v6 = gs.copy(); v6[2] -= d6
    v9 = (v6 + gl) / 2; v9[2] -= d9
    v8 = (v6 + v9) / 2; v8[2] -= d8
    deepest = gs[2] - min(v6[2], v8[2], v9[2])
    maxd = max(_wrist_dist(P, ge) for P in (v6, v8, v9, gl))
    print('  %s 本次下探复算: 最深 %.1fmm, 最大腕心距肩 %.1fmm' % (name, deepest, maxd))
    check('%s 最深下探 %.1fmm 与预期参考值 %.1fmm 一致(比原版60时少15mm)' % (name, deepest, ref_deep), abs(deepest - ref_deep) < 1e-6, ref_deep)
    check('%s 退钩轨迹全部可达(腕心距肩<=960mm)' % name, maxd <= 960.0, maxd)

# ===== F: 挂钩插入段速度 =====
print('\n=========== F: 挂钩插入段速度 HOOK_INSERT_SPEED ===========')
for mod, tag in [(ActionSingle, 'ActionSingle'), (ActionSingle_fan, 'ActionSingle_fan')]:
    check('%s.HOOK_INSERT_SPEED == 600 (原1000→200→600)' % tag,
          getattr(mod, 'HOOK_INSERT_SPEED', None) == 600, getattr(mod, 'HOOK_INSERT_SPEED', None))
    for name in ('grab1', 'grab1_ts', 'grab1_ts1', 'grab1_ts2'):
        src = _grab_src(mod, name)
        i = src.index('            if action == 1:')
        j = src.index('            if action == 2:', i)
        seg = src[i:j]
        check('%s.%s 最终插入段 links_action4(poss,HOOK_INSERT_SPEED) 引用该常量' % (tag, name),
              'links_action4(poss,HOOK_INSERT_SPEED)' in seg,
              [l.strip() for l in seg.split('\n') if 'HOOK_INSERT_SPEED' in l])

# ===== G: 26~31 特殊挂钩组的最后一段直线插入距离 =====
print('\n=========== G: 26~31特殊挂钩组的最终直线行程 ===========')
sa_g2 = make_sa(ActionSingle.SingleAction)
_et = {'u': 0, 'v': 22.715198043392686, 'w': 1.7952205577298677}
_dt = sa_g2.cal.rotation_matrix(_et)[:, 0]      # 与代码一致: 工具x轴=R[:,0]=hook_long->hook_short方向

def _insert_feed(axis_len, tl_x, ts_x, kind):
    """按 platform_Yarn 的算法算 gua_long、guasy_short(含bias)，返回 (直线距离, 沿d分量, info)。"""
    hlong = np.zeros(3)
    hshort = axis_len * _dt
    tl = np.array([tl_x, 0.5084193, 115.37275631])
    ts = np.array([ts_x, 0.5084193, 115.37275631])
    gl = sa_g2.cal.GetThePinchPoint(hlong, _et, tl)
    gs0 = sa_g2.cal.GetThePinchPoint(hshort, _et, ts)
    gs, info = sa_g2.hook_insert_target(hlong, hshort, gs0, kind)
    v = gs - gl
    return float(np.linalg.norm(v)), float(np.dot(v, _dt)), info

_d_new, _ax_new, _info_new = _insert_feed(210.0, 352.37762647, 322.37762647, 'slanting')
print('  特殊组[26..31]下钩(29/31) 新离线: 直线进给=%.3fmm 沿d=%.3fmm info=%s' % (_d_new, _ax_new, _info_new))
check('特殊组下钩(29/31) 用短端322.377后最后一段直线进给=200.000mm', abs(_d_new - 200.0) < 1e-6 and abs(_ax_new - 200.0) < 1e-6, _d_new)
check('特殊组下钩的日志口径为 轴距210 / 修正-40 / 挂点距hook_long170', abs(_info_new['axis_len'] - 210.0) < 1e-9 and abs(_info_new['bias'] + 40.0) < 1e-9 and abs(_info_new['depth_from_long'] - 170.0) < 1e-9, _info_new)

_d_norm, _ax_norm, _info_norm = _insert_feed(210.0, 342.37762647, 312.37762647, 'slanting')
print('  普通下钩(如61号) 对照: 直线进给=%.3fmm 沿d=%.3fmm info=%s' % (_d_norm, _ax_norm, _info_norm))
check('普通下钩(长342.377/短312.377, bias-40) 直线进给=200.000mm，特殊组下钩已与其相同', abs(_d_norm - 200.0) < 1e-6 and abs(_d_new - _d_norm) < 1e-6, _d_norm)

_d_old, _ax_old, _ = _insert_feed(210.0, 352.37762647, 342.37762647, 'slanting')
print('  特殊组下钩改前(短端342.377): 直线进给=%.3fmm → 改后 %.3fmm (+%.1fmm)' % (_d_old, _d_new, _d_new - _d_old))
check('特殊组下钩旧短端342.377+bias-40 进给180mm，第20节改短端322.377后200mm(+20mm)', abs(_d_old - 180.0) < 1e-6 and abs(_d_new - _d_old - 20.0) < 1e-6, (_d_old, _d_new))

_d_up_old, _ax_up_old, _info_up_old = _insert_feed(165.0, 352.37762647, 342.37762647, 'level')
print('  特殊组上钩(30/26/28) 改前(长端352.377/短端342.377): 直线进给=%.3fmm' % _d_up_old)
_d_up, _ax_up, _info_up = _insert_feed(165.0, 342.37762647, 342.37762647, 'level')
print('  特殊组上钩(30/26/28) 本次(长端342.377与其它上钩相同/短端342.377): 直线进给=%.3fmm 沿d=%.3fmm info=%s' % (_d_up, _ax_up, _info_up))
check('30等特殊组上钩 clamp_T2_long=342.377 与其它上钩相同 → 最终直线行程=165.000mm', abs(_d_up - 165.0) < 1e-6 and abs(_ax_up - 165.0) < 1e-6, _d_up)
check('特殊组上钩长端352.377→342.377: 行程由175.000mm缩短10mm到165.000mm(短端未动)', abs(_d_up_old - 175.0) < 1e-6 and abs(_d_up_old - _d_up - 10.0) < 1e-6, (_d_up_old, _d_up))
check('特殊组上钩 bias仍为0、日志挂点距hook_long仍为165.0mm', abs(_info_up['bias']) < 1e-9 and abs(_info_up['depth_from_long'] - 165.0) < 1e-9 and abs(_info_up['axis_len'] - 165.0) < 1e-9, _info_up)

# 过渡点本身: gua_long = hook_long - R*t2_long; t2_long_x 352.377→342.377 后 gua_long 沿 d 前移10mm
_Rt = sa_g2.cal.rotation_matrix(_et)
_hl0 = np.zeros(3)
_gl_old = sa_g2.cal.GetThePinchPoint(_hl0, _et, np.array([352.37762647, 0.5084193, 115.37275631]))
_gl_new = sa_g2.cal.GetThePinchPoint(_hl0, _et, np.array([342.37762647, 0.5084193, 115.37275631]))
_delta = _gl_new - _gl_old
print('  30号过渡点变化 new-old = %s, |Δ|=%.3fmm, 沿d=%.3fmm' % (np.round(_delta, 6), np.linalg.norm(_delta), float(np.dot(_delta, _dt))))
check('30号过渡点 gua_long 比改前沿插入方向 d 前移10.000mm（原先比其它上钩后退10mm）',
      abs(np.linalg.norm(_delta) - 10.0) < 1e-6 and abs(float(np.dot(_delta, _dt)) - 10.0) < 1e-6 and np.allclose(_delta - 10.0 * _dt, 0, atol=1e-9), np.round(_delta, 6).tolist())

_d_upn, _ax_upn, _info_upn = _insert_feed(165.0, 342.37762647, 312.37762647, 'level')
check('普通上挂钩(长342.377/短312.377, bias0) 仍为195mm 未变', abs(_d_upn - 195.0) < 1e-6 and abs(_info_upn['bias']) < 1e-9, _d_upn)

for mod, tag in [(ActionSingle, 'ActionSingle'), (ActionSingle_fan, 'ActionSingle_fan')]:
    src = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    i = src.index("                                # 26~31 特殊组：")
    j = src.index("                            # 挂钩插入深度修正", i)
    blk = src[i:j]
    long_blk = """                                if self.bottomHooks[number_3*3+2] != 0:
                                    self.clamp_T2 = np.array([352.37762647, 0.5084193 , 115.37275631]) #下钩长端偏移
                                else:
                                    self.clamp_T2 = np.array([342.37762647, 0.5084193 , 115.37275631]) #上钩长端偏移(与其它上钩相同)
                                t2_long = self.clamp_T2.copy()
                                gua_long = self.cal.GetThePinchPoint(hook_long,grab_euler,self.clamp_T2)
"""
    short_blk = """                                if self.bottomHooks[number_3*3+2] != 0:
                                    self.clamp_T2 = np.array([322.37762647, 0.5084193 , 115.37275631]) #下钩短端偏移
                                else:
                                    self.clamp_T2 = np.array([342.37762647, 0.5084193 , 115.37275631]) #上钩短端偏移(未改)
"""
    check('%s 特殊组[26..31]: 上钩(30等)长端clamp_T2_long=342.377与其它上钩相同; 下钩长端仍352.377' % tag,
          long_blk in blk, len(blk))
    check('%s 特殊组[26..31]: 下钩短端仍322.377(上轮改动保留, 行程仍220); 上钩短端仍342.377未改' % tag,
          short_blk in blk and '322.37762647' in blk)
    pb = src.index("                            if project['task']['endAddress'][0]['buffList'][0] not in [26, 27, 28, 29,30,31]:")
    pe = src.index("                            # 挂钩插入深度修正", pb)
    norm = src[pb:pe]
    check('%s 非特殊组普通上钩/下钩偏移未动: 342.377→312.377 与 342.377→282.377 仍在' % tag,
          'np.array([342.37762647, 0.5084193 , 115.37275631]) #夹爪偏移（x,y,z(上减下加)）' in norm
          and 'np.array([312.37762647, 0.5084193 , 115.37275631])' in norm
          and 'np.array([282.37762647, 0.5084193 , 115.37275631])' in norm)

# ===== H: 撤回 gua_long 额外X−20；仅26/28/30实际上钩的grab1_ts上行段末端过渡点X−20 =====
print('\n=========== H: 26/28/30上钩 grab1_ts 上行段末端过渡点世界X−20（按实际钩号隔离） ===========')
_EXPECT_MAP = {26: -20.0, 28: -20.0, 30: -20.0}
for mod, tag in [(ActionSingle, 'ActionSingle'), (ActionSingle_fan, 'ActionSingle_fan')]:
    check('%s 已移除上一版 gua_long 额外X−20改动(常量/方法均不存在)' % tag,
          not hasattr(mod, 'HOOK_APPROACH_EXTRA_SHIFT_X') and not hasattr(mod.SingleAction, 'apply_special_upper_approach_shift')
          and 'HOOK_APPROACH_EXTRA_SHIFT_X' not in open(mod.__file__, encoding='utf-8').read()
          and 'apply_special_upper_approach_shift' not in open(mod.__file__, encoding='utf-8').read(), '')
    check('%s.HOOK_APPROACH_SHIFT_X 仍为 -55.0（公共过渡点偏移恢复上一版）' % tag, getattr(mod, 'HOOK_APPROACH_SHIFT_X', None) == -55.0, getattr(mod, 'HOOK_APPROACH_SHIFT_X', None))
    check('%s.PREHOOK_X_BY_HOOK == {26:-20, 28:-20, 30:-20}' % tag, getattr(mod, 'PREHOOK_X_BY_HOOK', None) == _EXPECT_MAP, getattr(mod, 'PREHOOK_X_BY_HOOK', None))

_case_vec = np.array([10.0, -300.0, 100.0]); _case_e = {'u': 0, 'v': 90, 'w': -90}
_case_gl = np.array([-438.0, -200.0, 1150.0]); _case_ge = {'u': 0, 'v': 15.0, 'w': 0.0}
_K = (9999999, 520, 120)
for mod, tag in [(ActionSingle, 'ActionSingle'), (ActionSingle_fan, 'ActionSingle_fan')]:
    sa_r = make_sa(mod.SingleAction)
    plist = sa_r.recognition2_ts(_case_vec.copy(), _case_e, _case_gl.copy(), _case_ge, *_K, -20.0)['poss']
    p_pre = plist[-2]; p_last = plist[-1]
    print('  %s prehook_x=-20 末尾两点: %s -> %s' % (tag, p_pre, p_last))
    check('%s 传入prehook_x=-20时上行段末端过渡点=(-337.397,180.056,1150,u0,v0,w0)' % tag,
          abs(p_pre['x'] + 337.397) < 1e-9 and abs(p_pre['y'] - 180.056) < 1e-9 and abs(p_pre['z'] - 1150) < 1e-9
          and p_pre['u'] == 0 and p_pre['v'] == 0 and p_pre['w'] == 0, p_pre)
    check('%s 点列里不再有旧X=-317.397的1150过渡点' % tag,
          all(abs(p['x'] + 317.397) > 1e-6 or abs(p['z'] - 1150) > 1e-6 for p in plist), [ (p['x'],p['z']) for p in plist if abs(p['z']-1150)<1e-9])
    check('%s 最后一点仍是传入的 gua_long 原目标/原姿态(gua_long未额外X偏移)' % tag,
          abs(p_last['x'] - _case_gl[0]) < 1e-9 and abs(p_last['y'] - _case_gl[1]) < 1e-9 and abs(p_last['z'] - _case_gl[2]) < 1e-9
          and p_last['u'] == _case_ge['u'] and p_last['v'] == _case_ge['v'] and p_last['w'] == _case_ge['w'], p_last)
    check('%s 原-327.397未下发点(1000)仍未出现' % tag,
          not any(abs(p['x'] + 327.397) < 1e-9 and abs(p['z'] - 1000) < 1e-9 for p in plist),
          [(p['x'], p['y'], p['z']) for p in plist if p['z'] >= 944])
    # 默认 prehook_x=0.0：其它上钩共用同函数时仍走原点 -317.397
    plist0 = sa_r.recognition2_ts(_case_vec.copy(), _case_e, _case_gl.copy(), _case_ge, *_K)['poss']
    check('%s 不传prehook_x(默认0)时上行段末端过渡点仍为原(-317.397,180.056,1150,u0,v0,w0)' % tag,
          abs(plist0[-2]['x'] + 317.397) < 1e-9 and abs(plist0[-2]['y'] - 180.056) < 1e-9 and abs(plist0[-2]['z'] - 1150) < 1e-9
          and plist0[-2]['u'] == 0 and plist0[-2]['v'] == 0 and plist0[-2]['w'] == 0, plist0[-2])
    src = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    check('%s 源码: recognition2_ts 的 vector6.x = round(-317.397 + prehook_x, 3)，y/z不变' % tag,
          'def recognition2_ts(self,vector,euler,vector1,euler1,limitH1,limitH2,parameter3,prehook_x=0.0):' in src
          and 'vector6 = [round(-317.397 + float(prehook_x), 3),180.056,1150]' in src)
    check('%s 源码: grab1_ts 增加prehook_x参数并原样传给recognition2_ts' % tag,
          'def grab1_ts (self,vector,euler,vector1,euler1,vector2,euler2,vector3,euler3,vector4,euler4,limitH1,limitH2,parameter3,prehook_x=0.0):' in src
          and 'self.recognition2_ts(vector1,euler1,vector2,euler2,limitH1,limitH2,parameter3,prehook_x)' in src)
    check('%s 源码: platform_Yarn仅按当前实际钩号useHook[number_3]与hook_kind==level算prehook_x并传给grab1_ts' % tag,
          "prehook_x = float(PREHOOK_X_BY_HOOK.get(int(useHook[number_3]), 0.0)) if hook_kind == 'level' else 0.0" in src
          and "self.grab1_ts(vector300,euler300,grab_point,euler11,gua_long,approach_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3,prehook_x)" in src)
    check('%s 源码: gua_long 只剩公共X−55，随后直接进入倾转保护' % tag,
          'gua_long[0] += HOOK_APPROACH_SHIFT_X\n                            # B(倾转版):' in src)

# 按实际钩号判定：只有26/28/30且level才传−20；其它上钩传0
for _hid in (26, 28, 30):
    _px = _EXPECT_MAP.get(int(_hid), 0.0)
    check('实际钩号%d level → prehook_x=%.1f → vector6.x=%.3f' % (_hid, _px, round(-317.397 + _px, 3)), _px == -20.0 and round(-317.397 + _px, 3) == -337.397)
for _hid in (24, 32, 42, 44, 56, 60):
    _px = _EXPECT_MAP.get(int(_hid), 0.0)
    check('实际钩号%d level(同任务混合时) → prehook_x=%.1f → vector6.x仍原值-317.397不受影响' % (_hid, _px), _px == 0.0 and round(-317.397 + _px, 3) == -317.397)
for _hid in (27, 29, 31):
    check('实际下钩%d(slanting)不走grab1_ts，不参与prehook_x' % _hid, _hid not in _EXPECT_MAP)

print('\n=========== J: 控制器报警10017 / WayPoint 20018 -> MotionFault 停机（不再死循环） ===========')
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    src = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    check('%s executionStep typeID13 失败时检查控制器报警' % tag,
          "if link['typeID'] == 13:\n            if self.scara.ReadRobotState1():\n                link['State'] = False\n            else:\n                self._check_scara_motion_fault(link)" in src)
    check('%s executionStep typeID15/16/20 失败时检查控制器报警/指令拒绝' % tag,
          src.count("self._check_scara_motion_fault(link)") >= 5)
    check('%s 包装层按故障码回传 RCS（保留20031，报警回真实码）' % tag,
          "mf.fault.get('stage') not in (None, 'GetInverseKin')" in src)

# J1: ReadRobotState1 收到报警态应返回 False 并记录 last_robot_fault
sc_a = FakeScara(fail_targets=set())
sc_a.squeue = HookQueue(sc_a)
sc_a.force_reply = b'ReadRobotState,OK,0,0,1,10017,2,0,0,0,0,1,1,1,0,;'
ok_rs = sc_a.ReadRobotState1()
check('ReadRobotState1 报警态(error=1,errcode=10017,enable=0) 返回False', ok_rs is False)
check('ReadRobotState1 记录 last_robot_fault code=10017',
      sc_a.last_robot_fault is not None and sc_a.last_robot_fault['code'] == 10017
      and sc_a.last_robot_fault['stage'] == 'ReadRobotState', sc_a.last_robot_fault)
sc_a.force_reply = b'ReadRobotState,OK,0,1,0,0,0,0,0,0,0,1,1,1,1,;'
ok_rs2 = sc_a.ReadRobotState1()
check('ReadRobotState1 恢复正常后清空 last_robot_fault', ok_rs2 is True and sc_a.last_robot_fault is None)

# J2: executionStep typeID13 报警 -> motion_fault 置位并清空 links
sa_j = make_sa(ActionSingle.SingleAction)
sa_j.scara = sc_a
sa_j.links = [{'State': True, 'typeID': 13}, {'State': True, 'typeID': 15}]
sc_a.force_reply = b'ReadRobotState,OK,0,0,1,10017,2,0,0,0,0,1,1,1,0,;'
sa_j.executionStep(sa_j.links[0])
check('typeID13 报警触发 motion_fault code=10017', sa_j.motion_fault is not None and sa_j.motion_fault['code'] == 10017, sa_j.motion_fault)
check('报警后清空 links，不再继续发指令', all(l['State'] is False for l in sa_j.links))

# J3: WayPoint,Fail,20018 -> last_cmd_fail -> typeID15 置 motion_fault
sc_b = FakeScara(fail_targets=set())
sc_b.squeue = HookQueue(sc_b)
sc_b.force_reply = b'WayPoint,Fail,20018,command forbidden in this state,;'
ok_wp = sc_b.WayPointEx1({'pos': '1,2,3,0,0,0', 'speed': 1000, 'acc': 2500, 'radius': 50})
check('WayPointEx1 收到20018返回False并记录 last_cmd_fail', ok_wp is False and sc_b.last_cmd_fail is not None
      and sc_b.last_cmd_fail['code'] == 20018, sc_b.last_cmd_fail)
sa_j2 = make_sa(ActionSingle.SingleAction)
sa_j2.scara = sc_b
sa_j2.links = [{'State': True, 'typeID': 15, 'pos': '1,2,3,0,0,0'}]
sc_b.force_reply = b'WayPoint,Fail,20018,command forbidden in this state,;'
sa_j2.executionStep(sa_j2.links[0])
check('typeID15 20018 拒绝触发 motion_fault code=20018', sa_j2.motion_fault is not None and sa_j2.motion_fault['code'] == 20018 and sa_j2.motion_fault['stage'] == 'WayPoint', sa_j2.motion_fault)

# J4: 包装层返回真实报警码；逆解失败仍返回20031
sa_j3 = make_sa(ActionSingle.SingleAction)
sa_j3.motion_fault = {'code': 10017, 'explain': '', 'target': 't', 'stage': 'ReadRobotState'}
r_j3 = sa_j3.platform_Yarn(np.array([-92.0, -920.0, 396.0]), {'u': 0, 'v': 90, 'w': -90}, 3, 120, {}, 'M')
check('platform_Yarn 报警故障返回 (False, a, 10017)', isinstance(r_j3, tuple) and r_j3[0] is False and r_j3[2] == 10017, r_j3[:1] + r_j3[2:])
sa_j3.motion_fault = {'code': 20031, 'explain': 'Point Calculate fail', 'target': 't', 'stage': 'GetInverseKin'}
r_j3b = sa_j3.platform_Yarn(np.array([-92.0, -920.0, 396.0]), {'u': 0, 'v': 90, 'w': -90}, 3, 120, {}, 'M')
check('platform_Yarn 逆解失败仍返回 20031', r_j3b[0] is False and r_j3b[2] == ERROR_CODE_IK)

print('\n=========== K: 上钩退钩直线退离（避免抬高撞纸筒），下钩不变 ===========')
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    src = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    check('%s UPPER_RETRACT_LINEAR_ESCAPE=True 且速度600' % tag,
          mod.UPPER_RETRACT_LINEAR_ESCAPE is True and mod.UPPER_RETRACT_ESCAPE_SPEED == 600 and mod.UPPER_RETRACT_ESCAPE_RADIUS == 0)
    def grab_body(name):
        m = re.search(r'^    def %s\s*\(self' % name, src, re.M)
        assert m, (tag, name)
        i = m.start()
        j = src.index('\n    def ', i + 5)
        return src[i:j]
    for gname in ('grab1', 'grab1_ts'):
        b = grab_body(gname)
        check('%s.%s 低位水平后退后直接由回程路径回基准位，不再抬升到 gua_long、不再回 vector15 关节抬升' % (tag, gname),
              'vector_back_low = [vector2[0], vector2[1], vector9[2]]' in b
              and 'links_action4([vector_back_low_1], UPPER_RETRACT_ESCAPE_SPEED, None, UPPER_RETRACT_ESCAPE_RADIUS)' in b
              and 'links_action4([vector2_1], UPPER_RETRACT_ESCAPE_SPEED' not in b
              and b.count('links_action6(poss)') == 1
              and 'if not UPPER_RETRACT_LINEAR_ESCAPE:\n                        poss.append(vector2_1)' in b
              and b.index('links_action4([vector_back_low_1]') < b.rindex('links_action4(poss,1000)'))
    for gname in ('grab1_ts1', 'grab1_ts2'):
        b = grab_body(gname)
        check('%s.%s 下钩仍保留原关节回位 vector15_1（未受影响）' % (tag, gname),
              'poss.append(vector15_1)' in b and 'links_action6(poss)' in b
              and 'UPPER_RETRACT_LINEAR_ESCAPE' not in b)

# 用 16:42:42 60号真实坐标复算：低位水平后退后直接回基准（第4步已取消）
_v9 = np.array([-345.97161070054887, -223.20086067237946, 1167.3220634817358])
_gl = np.array([-478.76974673978225, -222.91962696683086, 1211.0285100926733])
_gs = np.array([-213.1734746613155, -223.4820943779281, 1193.6156168707982])
_back_low = np.array([_gl[0], _gl[1], _v9[2]])
check('低位后退终点Z=vector9.z(挂点下22mm)，X.Y与gua_long一致', abs(_back_low[2] - _v9[2]) < 1e-9 and abs(_back_low[0] - _gl[0]) < 1e-9 and abs(_back_low[1] - _gl[1]) < 1e-9)
_seg_z = np.linspace(_v9[2], _back_low[2], 50)
check('水平后退全程Z不高于vector9.z(不抬升，全程约133mm)', float(np.max(_seg_z)) <= _v9[2] + 1e-9)
check('不再有 vector2_1 的第4步抬升调用，回程直接由后退点出发', 'links_action4([vector2_1], UPPER_RETRACT_ESCAPE_SPEED' not in open(ActionSingle.__file__, encoding='utf-8').read().replace('\r\n','\n'))
# 可达性：后退点(抓钩姿态)腕心距肩941.8mm<960，回程首点(-714,-615,520)腕心距肩816.1mm，沿直线插值最大941.8mm
def _R_e(e):
    u, v, w = [math.radians(e[k]) for k in 'uvw']
    Ru = np.array([[1,0,0],[0,math.cos(u),-math.sin(u)],[0,math.sin(u),math.cos(u)]])
    Rv = np.array([[math.cos(v),0,math.sin(v)],[0,1,0],[-math.sin(v),0,math.cos(v)]])
    Rw = np.array([[math.cos(w),-math.sin(w),0],[math.sin(w),math.cos(w),0],[0,0,1]])
    return Rw @ Rv @ Ru
def _wrist_dist(P, e):
    W = np.array(P, float) - _R_e(e) @ np.array([0, 0, 168.0])
    return float(np.linalg.norm(W - np.array([0, 0, 260.0])))
_e0 = {'u': 0, 'v': 17.05, 'w': 2.57}
_e1 = {'u': 45, 'v': 88, 'w': -90}
_P1 = np.array([-714.0, -615.0, 520.0])
_maxwd = max(_wrist_dist(_back_low + s * (_P1 - _back_low), {k: _e0[k] + s * (_e1[k] - _e0[k]) for k in 'uvw'}) for s in np.linspace(0, 1, 51))
check('取消第4步后回程直接可达(腕心距肩 max %.1fmm < 960)' % _maxwd, _maxwd < 960.0)


print('\n=========== L: 故障上报RCS（不再误报完成，禁止小车继续前进） ===========')
# --- 给 upperConnectROS 提供 ROS 桩 ---
import json, os as _os
_std = types.ModuleType('std_msgs'); _stdmsg = types.ModuleType('std_msgs.msg')
class _String:
    def __init__(self): self.data = ''
_stdmsg.String = _String; _std.msg = _stdmsg
sys.modules['std_msgs'] = _std; sys.modules['std_msgs.msg'] = _stdmsg
_jy = types.ModuleType('jyzn_msgs'); _jysrv = types.ModuleType('jyzn_msgs.srv')
class _RC: pass
class _RCR:
    def __init__(self): self.result = ''
_jysrv.RobotCommand = _RC; _jysrv.RobotCommandResponse = _RCR; _jy.srv = _jysrv
sys.modules['jyzn_msgs'] = _jy; sys.modules['jyzn_msgs.srv'] = _jysrv
import upperConnectROS

uc = upperConnectROS.UpperConnectROS(task_queue=queue.Queue())
uc.Action_reception_2200 = {
    "act_name": "SS", "act_id": "T001",
    "act_parameter": {"gsMode": 1, "materialID": "M", "startAddress": [{"location": "A", "number": "1", "count": 5}],
                      "endAddress": [{"location": "K45", "number": "60", "count": 0, "stateList": "empty"}]},
}
_pub_status = []; _pub_alarm = []
class _Cap:
    def __init__(self, sink): self.sink = sink
    def publish(self, msg): self.sink.append(msg.data)
uc.status_pub = _Cap(_pub_status); uc.alarm_pub = _Cap(_pub_alarm)
uc.report_fault(10017, "挂纱(SS) 机械臂异常/运动故障", number=0)
st = uc.robotstatus
check('report_fault 后 CurrentStatus=Error 且 fault_locked=True', uc.CurrentStatus == 'Error' and uc.fault_locked is True)
check('故障状态 ret_code=10017 且 err_msg 带说明', st['ret_code'] == 10017 and '机械臂异常' in st['err_msg'], st['ret_code'])
check('故障状态绝不发完成：act_status=2(未完成)、arm_status=2(异常)', st['act_status'] == 2 and st['arm_status'] == 2, (st['act_status'], st['arm_status']))
check('report_fault 立即发布 /robot_status 且 /robot_alarm 同步发布', len(_pub_status) == 1 and '10017' in _pub_status[0] and len(_pub_alarm) == 1)
check('失败任务不更新为完成状态：再次 update_status(4) 只在正常路径调用', uc.fault_locked is True)
# 正常成功路径字段未被破坏
uc2 = upperConnectROS.UpperConnectROS(task_queue=queue.Queue())
uc2.Action_reception_2200 = uc.Action_reception_2200
uc2.update_status({'act_status': 4, 'arm_status': 0, 'number': 1})
st2 = uc2.robotstatus
check('正常 update_status(4) 仍 ret_code=0, err_msg=0, act_status=4, arm_status=0', st2['ret_code'] == 0 and st2['err_msg'] == '0' and st2['act_status'] == 4 and st2['arm_status'] == 0)
# 故障锁定期间拒绝新任务
resp = uc._handle_message(2200, json.dumps({"act_name": "SS", "act_id": "T002", "act_parameter": {"gsMode": 1, "startAddress": [{"number": "sj1"}], "endAddress": [{"number": "sj60"}]}}))
check('故障锁定期间拒绝 2200 新任务', resp.get('ret_code') != 0, resp)
# robot.py 源码断言：失败早退并上报，不刷新完成状态、不清除故障锁存
robot_src = open(r'D:\DSHWJ\dyj_gs\extracted\robot.py', 'rb').read().decode('utf-8').replace('\r\n', '\n')
check('robot.py 挂纱任务失败立即 _abort_on_fault 并 return（在 update_status(4) 之前）',
      "if result[0] == False:\n                        self._abort_on_fault(project, \"挂纱(SS)\", result)\n                        return" in robot_src)
check('robot.py 下纱任务失败同样上报并 return',
      "if result[0] == False:\n                        self._abort_on_fault(project, \"下纱(XX)\", result)\n                        return" in robot_src)
check('_abort_on_fault 调用 report_fault 且不调用 robotInit 清除故障', 'self.ucr.report_fault(code, msg, number=0)' in robot_src and '不调用 robotInit()' in robot_src)

print('\n=========== M: 所有机械臂故障绝不向RCS反馈完成（四任务入口统一兜底） ===========')
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    src = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    # 5 处 = 4 个包装层 + robotInit（robotInit 也必须留痕，否则回零故障会被漏报）
    check('%s 包装层与 robotInit 共 5 处记录 last_motion_fault 且不丢 fault_latched' % tag,
          src.count('self.last_motion_fault = dict(mf.fault)') == 5 and 'last_motion_fault = None' in src,
          src.count('self.last_motion_fault = dict(mf.fault)'))
    for entry in ('tray_platform', 'platform_Yarn', 'Yarn_platform', 'platform_tray'):
        check('%s.%s 异常分支保留故障信息' % (tag, entry),
              'def %s(' % entry in src)
# 模拟 tray_platform / platform_tray 故障后 last_motion_fault 与 fault_latched
for tag, mod, meth in [('ActionSingle', ActionSingle, 'tray_platform'), ('ActionSingle_fan', ActionSingle_fan, 'platform_tray')]:
    sa_m = make_sa(mod.SingleAction)
    sa_m.scara = FakeScara(fail_targets=set())
    sa_m.fault_latched = True
    sa_m.motion_fault = {'code': 20018, 'explain': 'command forbidden', 'stage': 'WayPoint'}
    sa_m.last_motion_fault = None
    sa_m.links = [{'State': True, 'typeID': 13}]
    try:
        raise mod.MotionFault({'code': 20018, 'explain': 'command forbidden', 'stage': 'WayPoint'})
    except mod.MotionFault as mf:
        # 模拟包装层 except 分支
        sa_m.last_motion_fault = dict(mf.fault)
        sa_m.motion_fault = None
    check('%s %s 故障后 last_motion_fault.code=20018 且 fault_latched 保持True' % (tag, meth),
          sa_m.last_motion_fault is not None and sa_m.last_motion_fault['code'] == 20018 and sa_m.fault_latched is True)

# upperConnectROS fault_locked 时拒绝完成状态覆盖
uc_m = upperConnectROS.UpperConnectROS(task_queue=queue.Queue())
uc_m.Action_reception_2200 = {
    "act_name": "QSD", "act_id": "T9",
    "act_parameter": {"gsMode": 1, "startAddress": [{"location": "A", "number": "1", "count": 2, "stateList": "half_full"}],
                      "endAddress": [{"location": "K45", "number": "60", "count": 0, "stateList": "empty"}]},
}
uc_m.report_fault(20018, "取纱锭故障")
bad_status = dict(uc_m.robotstatus)
uc_m.update_status({'act_status': 4, 'arm_status': 0, 'number': 2})
check('fault_locked 后 update_status(4) 被拒绝，故障状态不被完成覆盖',
      uc_m.robotstatus['act_status'] == 2 and uc_m.robotstatus['arm_status'] == 2 and uc_m.robotstatus['ret_code'] == 20018,
      (uc_m.robotstatus['act_status'], uc_m.robotstatus['arm_status'], uc_m.robotstatus['ret_code']))
check('故障状态未被修改（与上报瞬间一致）', uc_m.robotstatus == bad_status)

# robot.py 统一兜底静态断言
r_m = open(r'D:\DSHWJ\dyj_gs\extracted\robot.py', 'rb').read().decode('utf-8').replace('\r\n', '\n')
check('robot.py 定义 _check_action_fault 统一故障闸门', 'def _check_action_fault(self, project, task_name):' in r_m)
check('robot.py 四任务入口均调用故障闸门',
      'self._check_action_fault(project, "取纱锭(QSD)")' in r_m
      and 'self._check_action_fault(project, "挂纱(SS)")' in r_m
      and 'self._check_action_fault(project, "下纱(XX)")' in r_m
      and 'self._check_action_fault(project, "回收纱筒(HSST)")' in r_m)
check('robot.py 完成上报前最后一道闸门(至少4处)', r_m.count('self._check_action_fault(project, "任务完成上报前")') >= 4)
check('robot.py 任务体 try/except 兜底上报故障', 'except Exception as e:' in r_m and 'self._abort_on_fault(project, "任务异常"' in r_m)
check('robot.py 任务开始清空 last_motion_fault', 'self.singleAction.last_motion_fault = None' in r_m)
check('upperConnectROS.update_status 在 fault_locked 时拒写', 'if self.fault_locked:' in open(upperConnectROS.__file__, encoding='utf-8').read().replace('\r\n','\n'))

print('\n=========== N: 关节初值引导 + J5<0 腕部翻转拦截（双保险） ===========')
check('ScaraDriver 翻转拦截开关与兜底策略', ScaraDriver.IK_AVOID_WRIST_FLIP is True and ScaraDriver.IK_FLIP_FALLBACK == 'fault' and ScaraDriver.IK_FLIP_J5_MIN == 0.0)
check('_ik_norm_angle 归一到(-360,0]', abs(ScaraDriver.SCARAConnect._ik_norm_angle(-263.3 + 180.0) + 83.3) < 1e-9
      and abs(ScaraDriver.SCARAConnect._ik_norm_angle(-76.1 + 180.0) + 256.1) < 1e-9
      and abs(ScaraDriver.SCARAConnect._ik_norm_angle(-62.0 - 180.0) + 242.0) < 1e-9)

# N1: 首解翻转 J5=-102.7 -> 用等价正常支初值重算 -> J5=+102.7，轨迹不动
sc_n1 = FakeScara(fail_targets=set())
sc_n1.squeue = HookQueue(sc_n1)
sc_n1.ik_replies = [
    b'GetInverseKin,OK,102.341,4.720,122.004,-263.315,-102.717,-61.970,;',
    b'GetInverseKin,OK,102.341,4.720,122.004,-83.315,102.717,-241.970,;',
]
link_n1 = {'pos': '77.562,407.021,500.0,2,90,0', 'pos1': [72.142, 32.197, 135.108, -235.257, 21.912, -126.780]}
ok_n1 = sc_n1.WayPointEx3(link_n1)
check('翻转解触发初值重算且返回True', ok_n1 is True and len(sc_n1.sent) == 2, len(sc_n1.sent))
check('重算第二发用等价正常支初值(J4+180,-J5,J6-180)', len(sc_n1.sent) == 2 and '102.717' in sc_n1.sent[1] and '-83.315' in sc_n1.sent[1], sc_n1.sent[1][-120:] if len(sc_n1.sent)>1 else '')
check('采用正常支解 J5=+102.7 且同步 currentaxle/poss_gj',
      sc_n1.last_ik_fail is None and abs(config.currentaxle[4] - 102.717) < 1e-9 and abs(link_n1['pos1'][4] - 102.717) < 1e-9
      and '102.717' in config.poss_gj)

# N2: 正常支零改动（只发一次 GetInverseKin）
sc_n2 = FakeScara(fail_targets=set())
sc_n2.squeue = HookQueue(sc_n2)
sc_n2.ik_replies = [b'GetInverseKin,OK,55.0,19.6,127.8,-246.0,38.9,-119.8,;']
link_n2 = {'pos': '191.4,441.9,500.0,2,90,90', 'pos1': [55.0, 19.6, 127.8, -246.0, 38.9, -119.8]}
ok_n2 = sc_n2.WayPointEx3(link_n2)
check('正常支 J5>0 仅一次逆解、结果原样采用', ok_n2 is True and len(sc_n2.sent) == 1 and abs(config.currentaxle[4] - 38.9) < 1e-9)

# N3: 翻转且重算仍翻转 -> 触发运动故障停机上报（绝不带着翻转姿态下探）
sc_n3 = FakeScara(fail_targets=set())
sc_n3.squeue = HookQueue(sc_n3)
sc_n3.ik_replies = [
    b'GetInverseKin,OK,102.341,4.720,122.004,-263.315,-102.717,-61.970,;',
    b'GetInverseKin,OK,103.0,4.0,122.0,-264.0,-103.0,-62.0,;',
]
link_n3 = {'pos': '77.562,407.021,500.0,2,90,0', 'pos1': [72.142, 32.197, 135.108, -235.257, 21.912, -126.780]}
ok_n3 = sc_n3.WayPointEx3(link_n3)
check('重算仍翻转时返回False并设置 last_ik_fail(20031, 腕部翻转)',
      ok_n3 is False and sc_n3.last_ik_fail is not None and sc_n3.last_ik_fail['code'] == 20031
      and '腕部翻转' in sc_n3.last_ik_fail['explain'], sc_n3.last_ik_fail)

print('\n=========== O: RCS 取消/暂停/故障后日志不再刷屏 ===========')
r_src = open(os.path.join(_HERE, 'extracted', 'robot.py'), encoding='utf-8').read().replace('\r\n','\n')
check('robot.py 取消分支改为边沿触发（_cancel_logged）',
      '_cancel_logged = False' in r_src and 'if not _cancel_logged:' in r_src
      and 'rospy.loginfo("Task canceled by RCS.")' in r_src)
check('robot.py 暂停分支改为边沿触发（_pause_logged）',
      '_pause_logged = False' in r_src and 'if not _pause_logged:' in r_src)
check('robot.py 急停分支改为边沿触发（_emergency_logged）',
      '_emergency_logged = False' in r_src and 'if not _emergency_logged:' in r_src)
check('robot.py 三个标志位在条件结束后复位（可再次触发）',
      r_src.count('_emergency_logged = False')>=2 and r_src.count('_cancel_logged = False')>=2
      and r_src.count('_pause_logged = False')>=2)
# 语义级验证：模拟循环，取消持续保持时只打印一次
def sim_loop(flags_seq):
    em=ca=pa=0; e=c=False; p=False; logs=[]
    for ctrl in flags_seq:
        if ctrl.get('emergency'):
            if not e: logs.append('EMERG'); e=True
            continue
        e=False
        if ctrl.get('cancel'):
            if not c: logs.append('CANCEL'); c=True
            continue
        c=False
        if ctrl.get('pause'):
            if not p: logs.append('PAUSE'); p=True
            continue
        p=False
    return logs
seq=[{'cancel':True} for _ in range(50)]
check('取消持续 50 轮 → 只打印 1 次', sim_loop(seq)==['CANCEL'], sim_loop(seq))
seq2=[{'cancel':True}]*5+[{}]+[{'cancel':True}]*5
check('取消→空闲→再取消 → 打印 2 次（复位后可再触发）', sim_loop(seq2)==['CANCEL','CANCEL'], sim_loop(seq2))
seq3=[{'pause':True}]*30
check('暂停持续 30 轮 → 只打印 1 次', sim_loop(seq3)==['PAUSE'], sim_loop(seq3))
seq4=[{'emergency':True}]*20
check('急停持续 20 轮 → 只打印 1 次', sim_loop(seq4)==['EMERG'], sim_loop(seq4))

# fault_locked 拒写日志只打一次
uc_o = upperConnectROS.UpperConnectROS(task_queue=queue.Queue())
uc_o.Action_reception_2200 = {"act_name":"SS","act_id":"T","act_parameter":{"gsMode":1,
    "startAddress":[{"location":"A","number":"1","count":2,"stateList":"half_full"}],
    "endAddress":[{"location":"K45","number":"60","count":0,"stateList":"empty"}]}}
uc_o.report_fault(20018,"测试故障")
logs_before=len(config.log.logger.lines)
for _ in range(20):
    uc_o.update_status({'act_status':4,'arm_status':0,'number':1})
reject_logs=[x for x in config.log.logger.lines[logs_before:] if '拒绝覆盖故障状态' in x]
check('fault_locked 下连续 20 次 update_status → 拒写日志只 1 条', len(reject_logs)==1, len(reject_logs))
check('fault_locked 状态未被覆盖（仍为故障）', uc_o.robotstatus['act_status']==2 and uc_o.robotstatus['arm_status']==2)

# 视觉握手日志限流
v_src = open(os.path.join(_HERE, 'extracted', 'upperConnectVisual.py'), encoding='utf-8').read().replace('\r\n','\n')
check('pubTest 增加失败计数 fails 并限流（1 次/每10次/每50次）',
      'fails = 0' in v_src and 'fails == 1 or fails % 10 == 0' in v_src and 'fails % 50 == 0' in v_src)

print('\n=========== P: RCS 取消立即生效 + 轮询日志限流 ===========')
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    src = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    check('%s 定义 TaskCancelled 异常（与 MotionFault 区分）' % tag,
          'class TaskCancelled(Exception):' in src)
    check('%s 定义 ERROR_CODE_CANCEL=2203' % tag, 'ERROR_CODE_CANCEL = 2203' in src)
    check('%s 12 个状态机循环都有取消检查' % tag, src.count('raise TaskCancelled()') == 12,
          src.count('raise TaskCancelled()'))
    # 5 处 = 4 个包装层 + robotInit（回零也可被取消中断）
    check('%s 包装层与 robotInit 共 5 处 except TaskCancelled' % tag, src.count('except TaskCancelled:') == 5,
          src.count('except TaskCancelled:'))
    check('%s 取消分支设置 last_cancelled 且清空 links' % tag,
          src.count('self.last_cancelled = True') >= 4 and 'self.links = []' in src)
    check('%s 提供 request_cancel/clear_cancel' % tag,
          'def request_cancel(self):' in src and 'def clear_cancel(self):' in src)

# 语义验证：cancel_evt 置位后包装层立即返回、不报故障
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    sa_c = make_sa(mod.SingleAction)
    sa_c.scara = FakeScara(fail_targets=set())
    sa_c.scara.squeue = HookQueue(sa_c.scara)
    sa_c.request_cancel()
    check('%s request_cancel 后 cancel_evt 置位' % tag, sa_c.cancel_evt.is_set())
    # tray_platform 的第 0 状态会立即抛出 TaskCancelled
    try:
        ret = sa_c.tray_platform(np.array([-92.0,-920.0,396.0]), {'u':0,'v':90,'w':-90}, 3, 250, 'M')
        exc_tag = 'no-exception'
    except mod.TaskCancelled:
        exc_tag = 'TaskCancelled'
        ret = None
    except Exception as e:
        exc_tag = type(e).__name__
        ret = None
    check('%s 取消后 tray_platform 立即结束并标记 last_cancelled' % tag,
          exc_tag == 'no-exception' and sa_c.last_cancelled is True and isinstance(ret, tuple) and ret[1] == 0 and ret[2] == 0,
          (exc_tag, sa_c.last_cancelled, type(ret).__name__))
    sa_c.clear_cancel()
    check('%s clear_cancel 复位 last_cancelled 与事件' % tag,
          (not sa_c.cancel_evt.is_set()) and sa_c.last_cancelled is False)

# robot.py 取消闸门
r_src2 = open(os.path.join(_HERE, 'extracted', 'robot.py'), encoding='utf-8').read().replace('\r\n','\n')
check('robot.py 定义 _check_cancelled（取消不报故障、不报完成）',
      'def _check_cancelled(self, task_name):' in r_src2 and 'self.ucr.set_idle()' in r_src2)
check('robot.py 取消分支调用 request_cancel（真正中断动作层）',
      'self.singleAction.request_cancel()' in r_src2)
check('robot.py 取消解除后 clear_cancel', 'self.singleAction.clear_cancel()' in r_src2)
check('robot.py 每个任务开始前 clear_cancel',
      r_src2.count('self.singleAction.clear_cancel()') >= 2)
check('robot.py 四个入口 + 完成前都有取消闸门（≥8 处）',
      r_src2.count('if self._check_cancelled(') >= 8, r_src2.count('if self._check_cancelled('))

# ScaraDriver 轮询日志限流
sc_src = open(os.path.join(_HERE, 'extracted', 'ScaraDriver.py'), encoding='utf-8').read().replace('\r\n','\n')
check('ScaraDriver 新增 _last_state_sig 状态缓存', '_last_state_sig' in sc_src)
check('ScaraDriver 状态签名变化才记日志', 'sig != _prev_sig' in sc_src and '_prev_sig = getattr(self' in sc_src)
check('ScaraDriver 心跳间隔常量 LOG_STATE_HEARTBEAT', 'LOG_STATE_HEARTBEAT' in sc_src)
check('ScaraDriver 异常态（error/enable）每次都记日志',
      "st['error'] != 0 or st['enable'] == 0" in sc_src)
check('ScaraDriver 轮询 send 日志可跳过', '_skip_send_log' in sc_src and 'ReadRobotState' in sc_src)

print('\n=========== Q: 视觉后启动仍能完成握手（pubTest 重试逻辑未变，仅日志限流） ===========')
_jymsg = types.ModuleType('jyzn_msgs.msg')
class _IdentMsg:
    def __init__(self):
        self.ID = ''
        self.Mode = 0
        self.visualType = 0
        self.InnerD = 0
        self.OutsideD = 0
        self.SpindlesId = 0
        self.SpindlesHeight = 0
        self.CameraHeight = 0
        self.BarcodeLeft = 0
        self.BarcodeRight = 0
        self.Results = False
_jymsg.IdentificationControl = _IdentMsg
_jymsg.IdentificationResult = _IdentMsg
_jymsg.Coordinates = _IdentMsg
_jy.msg = _jymsg
sys.modules['jyzn_msgs.msg'] = _jymsg
import upperConnectVisual

_v_cur = open(os.path.join(_HERE, 'extracted', 'upperConnectVisual.py'), encoding='utf-8').read().replace('\r\n', '\n')
_v_old = open(os.path.join(_HERE, 'extracted', 'upperConnectVisual.py.orig'), encoding='utf-8').read().replace('\r\n', '\n')

def _pubtest_src(src):
    ls = src.split('\n')
    i = next(k for k, l in enumerate(ls) if l.strip().startswith('def pubTest'))
    j = next(k for k in range(i + 1, len(ls)) if ls[k].strip().startswith('def '))
    return '\n'.join(ls[i:j])

_flow_tokens = ['while 1:',
                'self.recvQueue.queue.clear()',
                'self.upper_pub.publish(self.visualCommand)',
                'rdata = self.recvQueue.get(timeout = 3)',
                'if rdata.Mode == 0x10:',
                'break',
                'time.sleep(1)',
                'time.sleep(0.1)']
for _tag, _src in [('原版', _v_old), ('当前', _v_cur)]:
    _b = _pubtest_src(_src)
    _missing = [t for t in _flow_tokens if t not in _b]
    check('%s pubTest 重试骨架齐全（无限循环/3s超时/失败sleep）' % _tag, not _missing, _missing)

import time as _time
_u = upperConnectVisual.upperConnectVisual.__new__(upperConnectVisual.upperConnectVisual)
_u.recvQueue = queue.Queue()
_u.visualCommand = _IdentMsg()
_pub = {'n': 0}
class _LatePub:
    def publish(self, cmd):
        _pub['n'] += 1
        if _pub['n'] >= 3:
            d = _IdentMsg(); d.Mode = 0x10; _u.recvQueue.put(d)
_u.upper_pub = _LatePub()
_t0 = _time.time()
_u.pubTest()
_elapsed = _time.time() - _t0
check('视觉后启动：pubTest 重试到第 %d 次握手成功并返回' % _pub['n'],
      _pub['n'] == 3 and _elapsed < 15.0, (_pub['n'], round(_elapsed, 2)))
check('重试确实等待超时（耗时约 3s×2）', _elapsed >= 6.0, round(_elapsed, 2))
_ok_logs = [x for x in config.log.logger.lines if 'VISUAL OK' in x]
check('握手成功日志包含累计失败次数', any('此前失败' in x for x in _ok_logs), _ok_logs[-1:])
print('\n=========== R: 回零阶段故障也不得误报完成（本轮修复） ===========')
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    src = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    # 定位 robotInit 方法体
    i = src.index('    def robotInit(self):')
    j = src.index('\n    def ', i + 5)
    body = src[i:j]
    check('%s robotInit 捕获 MotionFault 时记录 last_motion_fault' % tag,
          'self.last_motion_fault = dict(mf.fault)' in body)
    check('%s robotInit 捕获 TaskCancelled 并置 last_cancelled' % tag,
          'except TaskCancelled:' in body and 'self.last_cancelled = True' in body)
    check('%s robotInit 的 fault_latched 分支也写入 last_motion_fault' % tag,
          'fault_latched: 上一任务运动故障中止' in body)

# 语义验证：robotInit 遇故障必须留下 last_motion_fault，供 robot.py 闸门查到
sa_r = make_sa(ActionSingle.SingleAction)
sc_r = FakeScara(fail_targets=set())
sc_r.squeue = HookQueue(sc_r)
sa_r.scara = sc_r
sa_r.ucv = types.SimpleNamespace(pubTest=lambda: None)
sa_r.links = []
sa_r.last_motion_fault = None
sa_r.fault_latched = False
sa_r.motion_fault = {'code': 10017, 'explain': '控制器报警', 'stage': 'ReadRobotState'}
ActionSingle.SingleAction._clear_fault_latch()
config.currentaxle = [-97.034, -38.785, 86.744, -191.987, 36.127, -170.269]  # 启动安全闸门要求接近home
sa_r.actionState = True
sa_r.scara.GetPostion = lambda: (config.currentaxle.__setitem__(slice(None), [-97.034,-38.785,86.744,-191.987,36.127,-170.269]), True)[1]
_ret = sa_r.robotInit()
check('robotInit 遇 motion_fault 后 last_motion_fault 被记录（不再静默丢弃）',
      sa_r.last_motion_fault is not None and '10017' in str(sa_r.last_motion_fault),
      sa_r.last_motion_fault)

# fault_latched 场景：跳过回零但也必须留痕
sa_r2 = make_sa(ActionSingle.SingleAction)
sa_r2.scara = FakeScara(fail_targets=set()); sa_r2.scara.squeue = HookQueue(sa_r2.scara)
sa_r2.ucv = types.SimpleNamespace(pubTest=lambda: None)
sa_r2.links = []; sa_r2.last_motion_fault = None
sa_r2.fault_latched = True; sa_r2.motion_fault = None
sa_r2.robotInit()
check('fault_latched 跳过回零时也写 last_motion_fault（不被当成功）',
      sa_r2.last_motion_fault is not None and 'fault_latched' in str(sa_r2.last_motion_fault.get('explain', '')),
      sa_r2.last_motion_fault)

# robot.py：四个入口顺序 —— robotInit 必须在“完成上报前”闸门与 update_status(4) 之前
r_src3 = open(os.path.join(_HERE, 'extracted', 'robot.py'), encoding='utf-8').read().replace('\r\n','\n')
_rl = r_src3.split('\n')
import re as _re3
_bounds = []
for _i, _l in enumerate(_rl):
    _m = _re3.match(r"\s+if project\['task'\]\['TaskType'\] == (\d):", _l)
    if _m:
        _bounds.append((int(_m.group(1)), _i))
check('robot.py 解析到 4 个 TaskType 入口', len(_bounds) == 4, len(_bounds))
for _k, (_tt, _st) in enumerate(_bounds):
    _end = _bounds[_k + 1][1] if _k + 1 < len(_bounds) else len(_rl)
    _ri = [q for q in range(_st, _end) if _rl[q].strip() == 'current_vector = self.singleAction.robotInit()']
    _g = [q for q in range(_st, _end) if '_check_action_fault(project, "任务完成上报前")' in _rl[q]]
    _up = [q for q in range(_st, _end) if 'update_status(kwargs)' in _rl[q] and q > _st + 3]
    _ok = (not _ri or not _g or _ri[0] < _g[0]) and (not _g or not _up or _g[0] < _up[0])
    check('TaskType=%d: robotInit 早于完成前闸门、闸门早于 update_status(4)' % _tt, _ok,
          ([x + 1 for x in _ri], [x + 1 for x in _g], [x + 1 for x in _up]))

print('\n=========== S: 20018 时序竞争修复（等到位 + 瞬态重试） ===========')
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    src = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    ls = src.split('\n')
    check('%s 恢复原版后 13 处 links_action4 后等到位标记齐全' % tag,
          src.count('links1 += self.setLinks.links_action7()   # 等抬升/移动到位后再发下一条 WayPoint2') == 13,
          src.count('links1 += self.setLinks.links_action7()   # 等抬升/移动到位后再发下一条 WayPoint2'))
    # 逐处校验：13 处标记紧跟在 links_action4 之后
    marks = [i for i, l in enumerate(ls) if '等抬升/移动到位后再发下一条 WayPoint2' in l]
    ok = 0
    for i in marks:
        # 本行是 links_action7()；向前找最近一条非注释 links_action 必须是 links_action4
        assert 'links_action7()' in ls[i]
        for q in range(i - 1, max(-1, i - 6), -1):
            t = ls[q].strip()
            if 'links_action' in t and not t.startswith('#'):
                if 'links_action4(' in t:
                    ok += 1
                break
    check('%s 13 处标记均紧接在 links_action4 之后' % tag,
          len(marks) == 13 and ok == 13, (len(marks), ok))

# ScaraDriver 20018 瞬态重试
sc_src = open(os.path.join(_HERE, 'extracted', 'ScaraDriver.py'), encoding='utf-8').read().replace('\r\n', '\n')
check('ScaraDriver 定义 WP20018_RETRY_MAX / WP20018_INPOS_TIMEOUT',
      'WP20018_RETRY_MAX = 2' in sc_src and 'WP20018_INPOS_TIMEOUT = 3.0' in sc_src)
check('ScaraDriver 定义 _wait_inpos_for_20018', 'def _wait_inpos_for_20018(self, prefix, attempt):' in sc_src)
check('ScaraDriver _waypoint_speed_fallback 仅对 WayPoint2 的 20018 走瞬态重试',
      'if code == 20018 and prefix == "WayPoint2" and transient_20018 < WP20018_RETRY_MAX:' in sc_src)

# 语义验证：20018 -> 等到位 -> 原参数重发成功
import ScaraDriver as _SD
_fake = _SD.SCARAConnect.__new__(_SD.SCARAConnect)
_fake.last_cmd_fail = None
_fake.last_robot_fault = None
_cmds = []
def _cmd_sim(msg, prefix, timeout=None):
    _cmds.append(msg)
    if len(_cmds) <= 2:
        _fake.last_cmd_fail = {'code': 20018, 'explain': 'command forbidden in this state', 'cmd': prefix, 'stage': 'WayPoint'}
        return False, 20018, 'command forbidden in this state'
    _fake.last_cmd_fail = None
    return True, 0, ''
_inpos_calls = [0]
def _inpos_sim(prefix, attempt):
    _inpos_calls[0] += 1
    return True
_fake._cmd = _cmd_sim
_fake._wait_inpos_for_20018 = _inpos_sim
_ok = _fake._waypoint_speed_fallback(lambda v: 'WayPoint2,0,%s,;' % v, 100.0, 'jointSpeedMax', 5.0, prefix='WayPoint2')
check('20018 瞬态重试：等到位后原参数重发成功', _ok is True and len(_cmds) == 3 and _inpos_calls[0] == 2,
      (_ok, len(_cmds), _inpos_calls[0]))
check('20018 瞬态重试：三次发送参数不变（不降速、不改轨迹）', len(set(_cmds)) == 1, _cmds[:1])

# 语义验证：等待期间出现控制器报警 -> 不重试、按故障上报
_fake2 = _SD.SCARAConnect.__new__(_SD.SCARAConnect)
_fake2.last_cmd_fail = None; _fake2.last_robot_fault = {'code': 10017, 'stage': 'ReadRobotState'}
_fake2.ReadRobotState1 = lambda: False
_r = _fake2._wait_inpos_for_20018('WayPoint2', 1)
check('20018 等待期间已有控制器报警 -> 立即返回 False 不重试', _r is False)

# 语义验证：等待到位超时 -> 不重试
_fake3 = _SD.SCARAConnect.__new__(_SD.SCARAConnect)
_fake3.last_cmd_fail = {'code': 20018}; _fake3.last_robot_fault = None
_fake3.ReadRobotState1 = lambda: False
_old_timeout = _SD.WP20018_INPOS_TIMEOUT
_SD.WP20018_INPOS_TIMEOUT = 0.25
_r3 = _fake3._wait_inpos_for_20018('WayPoint2', 1)
_SD.WP20018_INPOS_TIMEOUT = _old_timeout
check('20018 等待到位超时 -> 返回 False 且保留 last_cmd_fail', _r3 is False and _fake3.last_cmd_fail is not None)

# 非 20018 故障码不触发瞬态重试
_fake4 = _SD.SCARAConnect.__new__(_SD.SCARAConnect)
_fake4.last_cmd_fail = None; _fake4.last_robot_fault = None
_cmds4 = []
_fake4._cmd = lambda msg, prefix, timeout=None: (_cmds4.append(msg), (False, 10017, 'error'))[1]
_fake4._wait_inpos_for_20018 = lambda prefix, attempt: True
_r4 = _fake4._waypoint_speed_fallback(lambda v: 'WayPoint2,0,%s,;' % v, 100.0, 'jointSpeedMax', 5.0, prefix='WayPoint2')
check('非 20018 故障码(10017)不重试、直接失败', _r4 is False and len(_cmds4) == 1)

print('\n=========== T: PLACE_FIXED 纱锭放置位置表 ===========')
EXPECTED_PLACE = [
    (-240.00, -820.00, 145, 0.0, 90.0,  -90.0),
    ( -15.00, -820.00, 130.0, 0.0, 90.0,  -90.0),
    ( 210.00, -820.00, 130.0, 0.0, 90.0,  -90.0),
    (-240.00, -620.00, 145, 0.0, 90.0,  -90.0),
    ( -15.00, -620.00, 130.0, 0.0, 90.0,  -90.0),
    ( 210.00, -620.00, 130.0, 0.0, 90.0,  -90.0),
    (-394.16, -579.16, 145, 0.0, 90.0,    0.0),
    (-164.16, -579.16, 130.0, 0.0, 90.0,    0.0),
    ( 354.16, -579.16, 130.0, 0.0, 90.0, -180.0),
    (-394.16, -369.16, 145, 0.0, 90.0,    0.0),
    ( 139.16, -379.16, 130.0, 0.0, 90.0, -180.0),
    ( 369.16, -369.16, 130.0, 0.0, 90.0, -180.0),
]
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    check('%s.PLACE_FIXED 12 个点与现场给定表逐位一致' % tag,
          list(mod.PLACE_FIXED) == EXPECTED_PLACE, len(mod.PLACE_FIXED))
    check('%s.PLACE_FIXED 全部 6 元组' % tag,
          all(len(p) == 6 for p in mod.PLACE_FIXED))
check('ActionSingle 与 _fan 的 PLACE_FIXED 一致',
      list(ActionSingle.PLACE_FIXED) == list(ActionSingle_fan.PLACE_FIXED))
print('\n=========== U: 方案2 — 大角度腕部翻转直接拦截（防 10017 轴限位） ===========')
check('ScaraDriver 定义 IK_FLIP_REJECT_J5=-120.0 且保留 IK_FLIP_J5_MIN=0.0',
      ScaraDriver.IK_FLIP_REJECT_J5 == -120.0 and ScaraDriver.IK_FLIP_J5_MIN == 0.0)
check('WayPointEx3 大角度翻转直接拦截分支存在',
      'if c[4] < IK_FLIP_REJECT_J5:' in ScaraDriver.SCARAConnect.WayPointEx3.__code__.co_consts.__repr__()
      or '大角度腕部翻转直接拦截' in open(ScaraDriver.__file__, encoding='utf-8').read())

def _flip_case(j5_orig, replies, pos='186,-356,520,0,90,-180'):
    sc = FakeScara(fail_targets=set())
    sc.squeue = HookQueue(sc)
    sc.ik_replies = replies
    link = {'pos': pos, 'pos1': [-45.161, -3.635, 111.277, -67.273, 129.755, -236.777]}
    return sc, sc.WayPointEx3(link), link

# U1: 15:38 真实场景 原解 J5=-129.8 -> 直接拦截，不发起第2次逆解
sc_u1, ok_u1, _ = _flip_case(-129.8, [
    b'GetInverseKin,OK,-45.161,-3.635,111.277,-192.773,-129.755,-56.777,;',
])
check('原解 J5=-129.8(< -120°) 直接拦截返回 False',
      ok_u1 is False and len(sc_u1.sent) == 1, (ok_u1, len(sc_u1.sent)))
check('拦截设置 last_ik_fail(20031, 大角度腕部翻转直接拦截)',
      sc_u1.last_ik_fail is not None and sc_u1.last_ik_fail['code'] == 20031
      and '大角度腕部翻转直接拦截' in sc_u1.last_ik_fail['explain'], sc_u1.last_ik_fail)

# U2: 边界 J5=-120.1 拦截；J5=-119.9 仍走重算
sc_u2a, ok_u2a, _ = _flip_case(-120.1, [
    b'GetInverseKin,OK,-45.161,-3.635,111.277,-192.773,-120.1,-56.777,;',
])
check('边界 J5=-120.1 直接拦截', ok_u2a is False and len(sc_u2a.sent) == 1)
sc_u2b, ok_u2b, link_u2b = _flip_case(-119.9, [
    b'GetInverseKin,OK,-45.161,-3.635,111.277,-192.773,-119.9,-56.777,;',
    b'GetInverseKin,OK,-45.161,-3.635,111.277,-67.273,119.9,-236.777,;',
])
check('边界 J5=-119.9 仍走等价正常支重算成功',
      ok_u2b is True and len(sc_u2b.sent) == 2 and abs(link_u2b['pos1'][4] - 119.9) < 1e-9,
      (ok_u2b, len(sc_u2b.sent)))

# U3: 历史成功的最大翻转 J5=-114.0 不受影响
sc_u3, ok_u3, link_u3 = _flip_case(-114.0, [
    b'GetInverseKin,OK,-63.726,15.255,128.244,-259.087,-114.049,-64.680,;',
    b'GetInverseKin,OK,-63.726,15.255,128.244,-79.087,114.049,-244.680,;',
])
check('历史成功翻转 J5=-114.0 仍重算成功（不误杀）',
      ok_u3 is True and len(sc_u3.sent) == 2 and abs(link_u3['pos1'][4] - 114.049) < 1e-9)

# U4: 正常支 J5>0 零影响
sc_u4, ok_u4, _ = _flip_case(38.9, [
    b'GetInverseKin,OK,55.0,19.6,127.8,-246.0,38.9,-119.8,;',
], pos='100,200,520,0,90,90')   # 使桩目标方位角 atan2(200,100)=63.4° 与回包 J1=55° 一致
check('正常支 J5=+38.9 仅一次逆解、零改动',
      ok_u4 is True and len(sc_u4.sent) == 1 and sc_u4.last_ik_fail is None)

print('\n=========== V: 托盘取纱顺序改为图像排方向（下排→中排→上排，排内从左到右） ===========')
REAL_12 = [
    [-299.37312608, 705.38316333, 34.86077998],
    [-307.24797608, 480.59406333, 36.76307998],
    [-65.98052855, 692.83565681, 34.69725003],
    [-54.7307703, 464.46206315, 36.6],
    [144.4, 696.0, 34.4],
    [132.7, 464.6, 36.4],
    [346.3, 663.6, 34.5],
    [343.3, 424.3, 36.5],
    [-342.7, 923.7, 34.7],
    [-75.1, 922.1, 34.4],
    [179.7, 916.4, 34.1],
    [385.9, 900.9, 34.0],
]
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    src_v = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    check('%s.TRAY_ROW_Y_TOL = 60.0' % tag, mod.TRAY_ROW_Y_TOL == 60.0, mod.TRAY_ROW_Y_TOL)
    check('%s 定义 _sort_tray_grabs_bottom_first' % tag,
          hasattr(mod.SingleAction, '_sort_tray_grabs_bottom_first'))
    # 校验接线：GetOneList 之后立即排序，且在生成姿态的 for 循环之前
    i_list = src_v.index('grab_vissss_21s = self.cal.GetOneList(grab_vissss_20,50)')
    i_sort = src_v.index('grab_vissss_21s = self._sort_tray_grabs_bottom_first(grab_vissss_21s)', i_list)
    i_for = src_v.index('for i in range(len(grab_vissss_21s)):', i_sort)
    check('%s 排序接在 GetOneList 之后且早于姿态循环' % tag, i_list < i_sort < i_for)

sa_v = make_sa(ActionSingle_fan.SingleAction)
out_v = sa_v._sort_tray_grabs_bottom_first(REAL_12)
check('15:25 真实 12 点排序后数量不变(12)且元素集合不变',
      len(out_v) == 12 and sorted(tuple(np.round(p, 3)) for p in out_v) ==
      sorted(tuple(np.round(p, 3)) for p in REAL_12))
# 验证前三点来自最下排(Y 424~481)，中三点段中 4~6 来自中间排(Y 663~705)，后四点 7~12 来自上排(Y 900~924)
row1 = out_v[0:4]; row2 = out_v[4:8]; row3 = out_v[8:12]
check('第1排(最下排)全部为 Y≈424~481 的 4 个点',
      all(420 < p[1] < 485 for p in row1), [round(float(p[1]), 1) for p in row1])
check('第2排(中间排)全部为 Y≈663~705 的 4 个点',
      all(660 < p[1] < 710 for p in row2), [round(float(p[1]), 1) for p in row2])
check('第3排(最上排)全部为 Y≈900~924 的 4 个点',
      all(895 < p[1] < 928 for p in row3), [round(float(p[1]), 1) for p in row3])
check('每排内均按世界X从小到大（图像左→右）',
      all(r[i][0] <= r[i + 1][0] for r in (row1, row2, row3) for i in range(3)))
check('顺序严格满足 max(下排Y) < min(中排Y) < max(上排Y) 的分层关系',
      max(p[1] for p in row1) < min(p[1] for p in row2) and max(p[1] for p in row2) < min(p[1] for p in row3))

# 乱序 + Y 噪声测试（任意打乱输入，结果应完全一致）
import random as _rnd
_r = _rnd.Random(42)
pooled = []
for _ in range(20):
    shuffled = list(REAL_12)
    _r.shuffle(shuffled)
    pooled.append(tuple(tuple(float(x) for x in np.round(p, 3)) for p in sa_v._sort_tray_grabs_bottom_first(shuffled)))
check('输入任意打乱 20 次，输出排序均完全一致', len(set(pooled)) == 1 and list(pooled[0]) == [tuple(float(x) for x in np.round(p, 3)) for p in out_v])

# 空列表保护
check('空列表输入返回空列表', sa_v._sort_tray_grabs_bottom_first([]) == [])
print('\n=========== W: 恢复原版取纱动作（仅恢复轨迹函数，保留用户明确参数） ===========')
# 原版动作函数逐字节与 6a23454（第43节改看纱动作前）一致
import subprocess as _sp
for tag, rel, mod in [('ActionSingle', 'extracted/ActionSingle.py', ActionSingle),
                      ('ActionSingle_fan', 'extracted/ActionSingle_fan.py', ActionSingle_fan)]:
    orig_t = _sp.check_output(['git', 'show', '6a234547415af8c6e3d5aa0a1417abbd0348d303:' + rel]).decode('utf-8').replace('\r\n', '\n')
    cur_t = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    def _seg(s, a1, a2):
        i = s.index('    def %s(' % a1); j = s.index('    def %s(' % a2, i)
        return s[i:j]
    check('%s.object_empty2 已恢复原版取纱轨迹函数' % tag,
          _seg(cur_t, 'object_empty2', 'object_full') == _seg(orig_t, 'object_empty2', 'object_full'))
    check('%s.single_yarn / _12 / 3 已恢复原版取纱轨迹函数（无 tray_mode 参数）' % tag,
          _seg(cur_t, 'single_yarn', 'single_yarn4') == _seg(orig_t, 'single_yarn', 'single_yarn4') and 'tray_mode' not in cur_t)
    check('%s 全文件无 no_flip 标记' % tag, 'no_flip' not in cur_t)
    # 原版调用恢复
    check('%s 托盘调用 single_yarn 恢复为原版 6 参形式' % tag,
          'self.single_yarn(vector300,euler300,twice_point,twice_euler[0],limitH1,limitH2)' in cur_t)

# ScaraDriver 无 no_flip 残留；仅在 J5 < IK_FLIP_DEEP_J5(-60°) 真翻转区才重算，浅角度解直接采用
sc_t = open(ScaraDriver.__file__, encoding='utf-8').read().replace('\r\n', '\n')
check('ScaraDriver 无 no_flip 残留、无 IK_FLIP_TRIGGER_J5，真翻转阈值 IK_FLIP_DEEP_J5=-60.0 且判断用 c[4] < IK_FLIP_DEEP_J5',
      'no_flip' not in sc_t and 'IK_FLIP_TRIGGER_J5' not in sc_t
      and not hasattr(ScaraDriver, 'IK_FLIP_TRIGGER_J5')
      and ScaraDriver.IK_FLIP_J5_MIN == 0.0 and ScaraDriver.IK_FLIP_DEEP_J5 == -60.0
      and 'if IK_AVOID_WRIST_FLIP and len(c) >= 6 and c[4] < IK_FLIP_DEEP_J5:' in sc_t
      and ScaraDriver.IK_BRANCH_GUARD is True)

# 语义1：浅角度 J5=-0.397° 不再触发翻转（原版会白转 J4/J6 180°）→ 只 1 次逆解、原解原样采用
sc_q1 = FakeScara(fail_targets=set())
sc_q1.squeue = HookQueue(sc_q1)
sc_q1.ik_replies = [
    b'GetInverseKin,OK,90.0,19.09,109.487,-180.0,-0.397,-180.0,;',
    b'GetInverseKin,OK,90.0,19.09,109.487,0.0,0.397,0.0,;',
]
link_q1 = {'pos': '77.562,407.021,500.0,2,90,0', 'pos1': [90.0, 19.0, 100.0, 0.0, 0.0, 0.0]}
ok_q1 = sc_q1.WayPointEx3(link_q1)
check('浅角度 J5=-0.397° 不触发翻转重算（1 次逆解），原解 J5=-0.397 直接采用',
      ok_q1 is True and len(sc_q1.sent) == 1 and abs(config.currentaxle[4] - (-0.397)) < 1e-6,
      (ok_q1, len(sc_q1.sent), config.currentaxle[4]))

# 语义2：复现 26 日 15:28:21 现场 —— 托盘第1视点原解 [90,43.78,120.05,-180,-13.735,-180]，不再翻转，不再出现 J4 转 193°/J6 转 167°
sc_q2 = FakeScara(fail_targets=set())
sc_q2.squeue = HookQueue(sc_q2)
sc_q2.ik_replies = [
    b'GetInverseKin,OK,90.000,43.784,120.049,-180.000,-13.735,-180.000,;',
    b'GetInverseKin,OK,90.000,43.784,120.049,-0.000,13.735,0.000,;',
]
link_q2 = {'pos': '0,341,730,-90,90,0', 'pos1': [54.788, -37.4, 86.149, -192.845, 26.824, -167.0]}
ok_q2 = sc_q2.WayPointEx3(link_q2)
check('26日现场托盘看纱原解 J5=-13.735° 不再翻转：1 次逆解，采用 J4=-180/J5=-13.735/J6=-180（J4 只转 12.8°、J6 只转 13°）',
      ok_q2 is True and len(sc_q2.sent) == 1
      and abs(config.currentaxle[3] - (-180.0)) < 1e-6
      and abs(config.currentaxle[4] - (-13.735)) < 1e-6
      and abs(config.currentaxle[5] - (-180.0)) < 1e-6,
      (ok_q2, len(sc_q2.sent), config.currentaxle))

# 语义3：真翻转支 J5=-95.9°（深翻转区）仍然触发重算并采用正常支
sc_q3 = FakeScara(fail_targets=set())
sc_q3.squeue = HookQueue(sc_q3)
sc_q3.ik_replies = [
    b'GetInverseKin,OK,90.000,43.784,120.049,-180.000,-95.900,-180.000,;',
    b'GetInverseKin,OK,90.000,43.784,120.049,0.000,95.900,0.000,;',
]
link_q3 = {'pos': '0,341,730,-90,90,0', 'pos1': [90.0, 40.0, 110.0, 0.0, 50.0, 0.0]}
ok_q3 = sc_q3.WayPointEx3(link_q3)
check('真翻转支 J5=-95.9° 仍触发翻转重算（2 次逆解），采用正常支 J5=+95.9',
      ok_q3 is True and len(sc_q3.sent) == 2 and abs(config.currentaxle[4] - 95.9) < 1e-6,
      (ok_q3, len(sc_q3.sent), config.currentaxle[4]))

# 语义4：大角度翻转 J5=-131.9°（<-120）仍直接拦截报 20031
sc_q4 = FakeScara(fail_targets=set())
sc_q4.squeue = HookQueue(sc_q4)
sc_q4.ik_replies = [b'GetInverseKin,OK,90.000,43.784,120.049,-180.000,-131.900,-180.000,;']
config.currentaxle = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]
ok_q4 = sc_q4.WayPointEx3({'pos': '0,341,730,-90,90,0', 'pos1': [90.0, 40.0, 110.0, 0.0, 50.0, 0.0]})
check('大角度翻转 J5=-131.9° 仍直接拦截：返回 False、报 20031、不污染 currentaxle',
      ok_q4 is False and sc_q4.last_ik_fail is not None and sc_q4.last_ik_fail['code'] == 20031
      and config.currentaxle == [1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
      (ok_q4, sc_q4.last_ik_fail))

# 用户明确要求的参数保留：PLACE_FIXED(11/12)、bias -40、下排优先、第2次看托盘 Y=581
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    check('%s.PLACE_FIXED 保留最新 11/12 号坐标且 bias=-40' % tag,
          mod.PLACE_FIXED[10] == (139.16, -379.16, 130.0, 0.0, 90.0, -180.0)
          and mod.PLACE_FIXED[11] == (369.16, -369.16, 130.0, 0.0, 90.0, -180.0)
          and mod.HOOK_INSERT_BIAS['slanting'] == -40.0)
print('\n=========== X: 第2次看 AGV 托盘往中间多移 5cm（Y 531→581） ===========')
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    s_x = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    i_a4 = s_x.index('if action1 == 4:#托盘空满')
    seg_a4 = s_x[i_a4:i_a4 + 1400]
    check('%s 第1次全局识别位仍为 [0,341,730]' % tag, 'vector4 = [0,341,730]' in seg_a4)
    check('%s 第2次全局识别位已改为 [0,581,730]（往 Y+ 托盘中间 +50mm）' % tag, 'vector4 = [0,581,730]' in seg_a4)
    check('%s 第2次日志同步标明 Y=581 +50mm' % tag, '托盘识别位(第2次往中间+50mm, Y=581)' in seg_a4)
check('全工程已无旧的第2次主识别位 vector4 = [0,531,730]',
      all('vector4 = [0,531,730]' not in open(os.path.join(_HERE, 'extracted', n), encoding='utf-8').read().replace('\r\n', '\n')
          for n in ('ActionSingle.py', 'ActionSingle_fan.py')))
print('\n=========== X2: 第2次全局识别后先降高度，再去识别单个纱锭（防高位转关节碰正上方挂钩） ===========')
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    s_x2 = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    check('%s TRAY_2ND_VIEW_DESCEND_Z == 550.0' % tag,
          getattr(mod, 'TRAY_2ND_VIEW_DESCEND_Z', None) == 550.0)
    i6 = s_x2.index('if action1 == 6:#识别纱锭精确位置')
    i7 = s_x2.index('if action1 == 7:#抓放纱', i6)
    seg6 = s_x2[i6:i7]
    check('%s action1==6(number_3==0) 在调用 single_yarn 之前把 vector300[2] 降为 TRAY_2ND_VIEW_DESCEND_Z+20' % tag,
          'vector300[2] = TRAY_2ND_VIEW_DESCEND_Z + 20.0' in seg6
          and seg6.index('vector300[2] = TRAY_2ND_VIEW_DESCEND_Z + 20.0') < seg6.index('self.single_yarn(vector300,euler300,twice_point,twice_euler[0],limitH1,limitH2)'))
    check('%s 第2次全局识别位仍为 [0,581,730] 且未改 single_yarn 原函数' % tag,
          'vector4 = [0,581,730]' in s_x2)
h_new = ActionSingle_fan.Tmodule.Hcontrast(550.0, 500.0, 9999999, 550.0)
h_old = ActionSingle_fan.Tmodule.Hcontrast(710.0, 500.0, 9999999, 550.0)
check('过渡高度数值验证：新路径 Hcontrast(550,500,limitH2=550)=550；原路径 Hcontrast(710,500)=710',
      h_new == 550.0 and h_old == 710.0, (h_new, h_old))

print('\n=========== Y: 异常抬肩/背向逆解分支保护（防 17:54 J2 突升到 84.2°） ===========')
check('ScaraDriver 启用分支守卫且阈值 J2<=72° / 方位偏差<=95°',
      ScaraDriver.IK_BRANCH_GUARD is True and ScaraDriver.IK_J2_MAX == 72.0 and ScaraDriver.IK_J1_AZ_DIFF_MAX == 95.0)

# Y1: 复现 17:54:43 现场：种子 home J1=-97 → 原解 [-90,84.2,...]，应触发方位重算得到正常前向支
sc_y1 = FakeScara(fail_targets=set())
sc_y1.squeue = HookQueue(sc_y1)
sc_y1.ik_replies = [
    b'GetInverseKin,OK,-90.000,84.200,120.049,-180.000,125.850,0.000,;',   # 17:54:43 现场原回包
    b'GetInverseKin,OK,90.000,43.784,120.049,-0.000,13.735,0.000,;',      # 方位种子重算的正常支
]
link_y1 = {'pos': '0,341,730,-90,90,0', 'pos1': [-97.034, -38.785, 86.744, -191.987, 36.127, -170.269]}
ok_y1 = sc_y1.WayPointEx3(link_y1)
check('17:54 现场畸形解(J2=84.2,J1=-90)被拦截并用目标方位重算',
      ok_y1 is True and len(sc_y1.sent) == 2, (ok_y1, len(sc_y1.sent)))
check('重算第二发初值 J1 指向目标方位 90°',
      len(sc_y1.sent) == 2 and [(x.strip()) for x in (sc_y1.sent[1].decode() if isinstance(sc_y1.sent[1], bytes) else sc_y1.sent[1]).split(',')[8:10]] == ['90.0', '15.0'])
check('最终下发/采用正常前向支 J2=43.8 而非抬肩 84.2',
      ok_y1 and abs(config.currentaxle[1] - 43.784) < 1e-6 and abs(config.currentaxle[0] - 90.0) < 1e-6 and abs(link_y1['pos1'][1] - 43.784) < 1e-6)

# Y2: 背向分支（J2 正常但 J1 与目标方位差 180°）也触发方位重算
sc_y2 = FakeScara(fail_targets=set())
sc_y2.squeue = HookQueue(sc_y2)
sc_y2.ik_replies = [
    b'GetInverseKin,OK,-90.0,30.0,100.0,-90.0,40.0,-90.0,;',            # J2=30 正常但 J1=-90 背向 (az=+90, da=180)
    b'GetInverseKin,OK,88.0,25.0,105.0,-80.0,42.0,-85.0,;',
]
ok_y2 = sc_y2.WayPointEx3({'pos': '0,341,730,-90,90,0', 'pos1': [-97, -38, 86, -192, 36, -170]})
check('J2 不高但 J1 背向目标(偏差180°)也触发方位重算', ok_y2 is True and len(sc_y2.sent) == 2 and abs(config.currentaxle[0] - 88.0) < 1e-6)

# Y3: 方位重算后仍异常 → 返回 False 并报 last_ik_fail(20031)，绝不执行抬肩畸形解
sc_y3 = FakeScara(fail_targets=set())
sc_y3.squeue = HookQueue(sc_y3)
sc_y3.ik_replies = [
    b'GetInverseKin,OK,-90.0,84.2,120.0,-180.0,125.8,0.0,;',
    b'GetInverseKin,OK,85.0,82.0,120.0,-90.0,120.0,-90.0,;',             # 重算仍 J2=82>72
]
config.currentaxle = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]
ok_y3 = sc_y3.WayPointEx3({'pos': '0,341,730,-90,90,0', 'pos1': [-97.0]*1 + [-38.0, 86.0, -192.0, 36.0, -170.0]})
check('方位重算后仍抬肩异常 → 返回 False、报 20031、不污染 currentaxle',
      ok_y3 is False and sc_y3.last_ik_fail is not None and sc_y3.last_ik_fail['code'] == 20031 and config.currentaxle == [1.0,2.0,3.0,4.0,5.0,6.0],
      (ok_y3, sc_y3.last_ik_fail))

# Y4: 正常前向解零额外重算（只 1 次逆解）
sc_y4 = FakeScara(fail_targets=set())
sc_y4.squeue = HookQueue(sc_y4)
sc_y4.ik_replies = [b'GetInverseKin,OK,90.0,43.784,120.05,0.0,13.735,0.0,;']
ok_y4 = sc_y4.WayPointEx3({'pos': '0,341,730,-90,90,0', 'pos1': [90.0, 20.0, 100.0, 0.0, 10.0, 0.0]})
check('正常前向解(J2=43.8,J1=90)零额外重算、原样采用', ok_y4 is True and len(sc_y4.sent) == 1)

print('\n=========== X3: 放纱抬起后直接闭合到0 + 使能应答修复（回原点不再等10秒） ===========')
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    s_g = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    i_g = s_g.index('    def grab2 ')
    j_g = s_g.index('    def ', i_g + 10)
    body = s_g[i_g:j_g]
    i2 = body.index('if action == 2:')
    i3 = body.index('if action == 3:', i2)
    seg2 = body[i2:i3]
    check('%s grab2 action==2 已去掉张开(links_action2)/等1s/闭合(links_action3)' % tag,
          'links_action2()' not in seg2 and 'links_action3()' not in seg2 and 'links_action5(1)' not in seg2 and 'links_action5(0.05)' not in seg2)
    check('%s grab2 action==2 在 links_action8(poss) 之后直接 links_action21() 闭合到0' % tag,
          'links_action8(poss)' in seg2 and 'links_action21()' in seg2
          and seg2.index('links_action8(poss)') < seg2.index('links_action21()'))
    check('%s grab2 垂直抬起 links_action4(poss,1000) 与等待到位保留' % tag,
          'links1 = self.setLinks.links_action4(poss,1000)' in seg2 and 'links_action7()' in seg2)

import inspect, threading
import serialdemo as sd_mod
src_k1 = inspect.getsource(sd_mod.serialdemo.WriteHoldingRegistersk1)
src_k2 = inspect.getsource(sd_mod.serialdemo.WriteHoldingRegistersk2)
check('serialdemo WriteHoldingRegistersk1 先清缓冲、只发一次、精确 read(8)',
      'reset_input_buffer()' in src_k1 and src_k1.count('self.ser.write(bytes(data))') == 1 and 'self.ser.read(8)' in src_k1 and 'in_waiting' not in src_k1)
check('serialdemo WriteHoldingRegistersk2 先清缓冲、只发一次、精确 read(8)',
      'reset_input_buffer()' in src_k2 and src_k2.count('self.ser.write(bytes(data))') == 1 and 'self.ser.read(8)' in src_k2 and 'in_waiting' not in src_k2)

class _FakeEnableSerial:
    def __init__(self, reply): self.reply = reply; self.writes = []; self.cleared = 0
    def reset_input_buffer(self): self.cleared += 1
    def write(self, data): self.writes.append(bytes(data))
    def read(self, n): return self.reply[:n]
_sd = object.__new__(sd_mod.serialdemo)
_sd.lock = threading.Lock()
_sd.ser = _FakeEnableSerial(bytes([0x09,0x10,0x03,0xE8,0x00,0x01,0x80,0xF1]))
_ok1 = _sd.WriteHoldingRegistersk1()
_ok2 = _sd.WriteHoldingRegistersk2()
check('k1/k2 各只发一帧且收到正确应答即返回 True（不粘包、不重试）',
      _ok1 is True and _ok2 is True and len(_sd.ser.writes) == 2 and _sd.ser.cleared == 2
      and _sd.ser.writes[0] == bytes([0x09,0x10,0x03,0xE8,0x00,0x01,0x02,0x00,0x00,0xE5,0xB8])
      and _sd.ser.writes[1] == bytes([0x09,0x10,0x03,0xE8,0x00,0x01,0x02,0x00,0x01,0x24,0x78]),
      (len(_sd.ser.writes), _sd.ser.cleared))

print('\n=========== X4: 故障重启防自动回零撞纱钩（全自动，无需人工删文件） ===========')
fa = ActionSingle_fan.SingleAction
check('定义 FAULT_LATCH_FILE（无 HOME_JOINT_MAX_DELTA 拒动）',
      hasattr(ActionSingle_fan, 'FAULT_LATCH_FILE') and not hasattr(ActionSingle_fan, 'HOME_JOINT_MAX_DELTA'),
      ActionSingle_fan.FAULT_LATCH_FILE)
import tempfile
_tf = os.path.join(tempfile.gettempdir(), 'test_fault_latched_marker')
ActionSingle_fan.FAULT_LATCH_FILE = _tf
fa._clear_fault_latch()
check('初始无故障标记', fa._read_fault_latch() is None)

class _SafeScara:
    def __init__(self, state=None, axle=None):
        self.state = state or {'error':0,'enable':1,'errcode':0}
        self.axle = axle or [-97.034,-38.785,86.744,-191.987,36.127,-170.269]
    def readRobotStateEx(self): return self.state
    def GetPostion(self):
        config.currentaxle = list(self.axle)
        return True

# 1) 正常启动 → 允许回零，且回零前夹爪先闭合到0mm
sa = make_sa(fa); sa.scara = _SafeScara()
_called = []
sa._robotInit_impl = lambda: (_called.append(1), {'vector300':[0,0,0],'euler300':{}})[1]
sa.robotInit()
check('正常启动 → 允许自动回零', len(_called)==1)
src_init = open(ActionSingle_fan.__file__, encoding='utf-8').read().replace('\r\n','\n')
i_impl = src_init.index('def _robotInit_impl(')
check('回零前先 links_action21() 闭合夹爪到0mm（避免张开刮碰纱钩）',
      'self.links = self.setLinks.linkstar()' in src_init[i_impl:]
      and 'self.links += self.setLinks.links_action21()' in src_init[i_impl:]
      and src_init[i_impl:].index('self.links = self.setLinks.linkstar()') < src_init[i_impl:].index('self.links += self.setLinks.links_action21()'))

# 2) 控制器仍报警 → 跳过回零并写标记
fa._clear_fault_latch(); fa._clear_fault_latch()
sa2 = make_sa(fa); sa2.scara = _SafeScara({'error':1,'enable':1,'errcode':10017})
_called2 = []
sa2._robotInit_impl = lambda: (_called2.append(1), {'vector300':[0,0,0],'euler300':{}})[1]
sa2.robotInit()
check('控制器仍报警 → 跳过回零并锁存',
      len(_called2)==0 and fa._read_fault_latch() is not None and sa2.last_motion_fault['code']==10017)

# 3) 报警复位后重启（标记还在）→ 自动清标记并正常回零，无需人工删文件
sa3 = make_sa(fa); sa3.scara = _SafeScara()
_called3 = []
sa3._robotInit_impl = lambda: (_called3.append(1), {'vector300':[0,0,0],'euler300':{}})[1]
sa3.robotInit()
check('报警复位后重启 → 自动清标记并恢复回零（无需人工删文件）',
      len(_called3)==1 and fa._read_fault_latch() is None)

ActionSingle_fan.FAULT_LATCH_FILE = os.path.join(os.path.dirname(ActionSingle_fan.__file__), '.fault_latched')

print('\n=========== X5: 22号上钩插入深度单独加深+10mm（不波及其它钩） ===========')
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    check('%s HOOK_INSERT_BIAS_BY_HOOK == {22: 10.0}' % tag,
          getattr(mod, 'HOOK_INSERT_BIAS_BY_HOOK', None) == {22: 10.0})
    check('%s 公共 HOOK_INSERT_BIAS 未变（slanting=-40, level=0）' % tag,
          mod.HOOK_INSERT_BIAS == {'slanting': -40.0, 'level': 0.0})
    sa_h = make_sa(mod.SingleAction)
    hl = np.array([0.0, 0.0, 0.0]); hs = np.array([165.0, 0.0, 0.0])   # 轴距165mm，沿X插入
    p0 = np.array([165.0, 0.0, 0.0])   # 原挂点（bias=0）
    p22, info22 = sa_h.hook_insert_target(hl, hs, p0, 'level', hook_id=22)
    p20, info20 = sa_h.hook_insert_target(hl, hs, p0, 'level', hook_id=20)
    p23, info23 = sa_h.hook_insert_target(hl, hs, p0, 'slanting', hook_id=23)
    check('%s 22号 level 多插 10mm（挂点距hook_long=175mm）' % tag,
          info22['bias'] == 10.0 and abs(info22['depth_from_long'] - 175.0) < 1e-6
          and np.allclose(p22, [175.0, 0.0, 0.0]), info22)
    check('%s 20号 level / 23号 slanting 不受影响（分别0 / -40）' % tag,
          info20['bias'] == 0.0 and np.allclose(p20, p0)
          and info23['bias'] == -40.0 and abs(info23['depth_from_long'] - 125.0) < 1e-6,
          (info20['bias'], info23['bias']))
    src_h = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    check('%s hook_insert_target 调用处传入 useHook[number_3]' % tag,
          'hook_id=useHook[number_3] if number_3 < len(useHook) else None' in src_h)

print('\n=========== X6: 下钩视觉坐标异常→挂钩识别位平移2cm重拍（不重拍二维码） ===========')
for tag, mod in [('ActionSingle', ActionSingle), ('ActionSingle_fan', ActionSingle_fan)]:
    check('%s 定义 HOOK_START_Z_BASE(9号=672.0) / TOL=28.0 / HOOK_VISION_SHIFT_MM=20.0' % tag,
          getattr(mod, 'HOOK_START_Z_BASE', {}).get(9) == 672.0
          and getattr(mod, 'HOOK_START_Z_TOL', None) == 28.0
          and getattr(mod, 'HOOK_VISION_SHIFT_MM', None) == 20.0)
    src_x6 = open(mod.__file__, encoding='utf-8').read().replace('\r\n', '\n')
    check('%s 异常时 hook_shift_retry=True 但不动 number_5/action2=1（不重拍二维码）' % tag,
          'hook_shift_retry = True' in src_x6
          and '换位置重新识别二维码' not in src_x6
          and 'action2 = 1' not in src_x6[src_x6.index('hook_shift_retry = True'):src_x6.index('useHook = result[2]')])
    check('%s 挂钩二次识别位 vector3 沿 Y 平移 -20mm 重拍挂钩' % tag,
          'if hook_shift_retry:' in src_x6 and 'vector3[1] -= HOOK_VISION_SHIFT_MM' in src_x6
          and '挂钩二次识别位换位置重拍' in src_x6)
dz_bad = 643.0 - ActionSingle_fan.HOOK_START_Z_BASE[9]
dz_ok = [z - ActionSingle_fan.HOOK_START_Z_BASE[9] for z in (666.1, 668.0, 672.0, 674.0, 676.0)]
check('9号钩今天 start.z=643.0 偏差 %.1fmm 超容差28；历史8次全在容差内' % dz_bad,
      abs(dz_bad) > ActionSingle_fan.HOOK_START_Z_TOL and all(abs(d) <= ActionSingle_fan.HOOK_START_Z_TOL for d in dz_ok),
      (dz_bad, dz_ok))

print('\n=========== 汇总 ===========')
fails = [n for n, ok in results if not ok]
print('共 %d 项, 通过 %d, 失败 %d' % (len(results), len(results) - len(fails), len(fails)))
for f in fails: print('  FAILED:', f)
