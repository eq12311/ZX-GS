# -*- coding: utf-8 -*-
"""A+B:
A) 逆解失败保护：ScaraDriver 记录 last_ik_fail；ActionSingle typeID 19 失败时置 motion_fault、清空队列；
   所有 while config.moveState != True 循环检查故障并抛 MotionFault；顶层任务函数捕获并返回失败。
B) 上挂钩过渡点可达性：按日志反推的控制器 FK 估算腕心距肩，超出可达上限时沿 gua_long->gua_short 内移。
"""
import ast, os, shutil, sys

BASE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'extracted')

def patch_driver():
    p = os.path.join(BASE, 'ScaraDriver.py')
    raw = open(p, 'rb').read()
    assert raw[:3] != b'\xef\xbb\xbf' and b'\r\n' not in raw
    s = raw.decode('utf-8')
    if 'last_ik_fail' in s:
        print('ScaraDriver already patched'); return
    if not os.path.exists(p + '.orig'):
        shutil.copyfile(p, p + '.orig')
    # 1) __init__ 增加故障记录字段
    old = "        self.connected = False          # 与控制器是否已建立连接（robot.py 启动前会等待）\n"
    new = old + "        self.last_ik_fail = None        # 最近一次 GetInverseKin 失败信息 {'code','explain','target'}；成功后清空\n        self.ik_fail_streak = 0         # 连续未拿到 OK 的次数（超时/异常保护）\n"
    assert s.count(old) == 1; s = s.replace(old, new)
    # 2) WayPointEx3：区分 OK / Fail / 其它；Fail 记录 last_ik_fail；连续 3 次非 OK 也记录
    old = '''    def WayPointEx3(self,link):
        config.poss_gj = ""
        msg ="GetInverseKin,0,"
        msg += str(link['pos'])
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
                    config.currentaxle = c
                    e = ','.join(a[2:-1])
                    config.poss_gj = e
                    config.log.logger.info('recv data:{}'.format(data))
                    return True
                else:
                    config.log.logger.info('recv data:{}'.format(data))
                    return False
            except Exception as e:
                config.log.logger.info('rewriteDataListStr error:{}'.format(str(e)))
                break
'''
    new = '''    def WayPointEx3(self,link):
        # 逆解保护(A)：明确 Fail 时立刻记录 last_ik_fail；超时/异常/其它回包连续 3 次也记录，避免上层无限重试
        config.poss_gj = ""
        self.last_ik_fail = None
        msg ="GetInverseKin,0,"
        msg += str(link['pos'])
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
                    config.currentaxle = c
                    e = ','.join(a[2:-1])
                    config.poss_gj = e
                    self.ik_fail_streak = 0
                    config.log.logger.info('recv data:{}'.format(data))
                    return True
                if b"GetInverseKin,Fail" in data:
                    text = data.decode('utf-8', 'ignore').strip().strip('\\x00')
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
'''
    assert s.count(old) == 1; s = s.replace(old, new)
    ast.parse(s)
    open(p, 'w', encoding='utf-8', newline='\n').write(s)
    print('ScaraDriver.py patched, lines', s.count('\n'))

CONSTS = '''
# ===== 逆解可达性预估（A/B 保护用；由现场日志 19 个 GetInverseKin 成功样本反推的控制器 FK，最大残差 0.008mm）=====
# 腕心 W = P − R(euler)·(0,0,ARM_WRIST_D)；J1=atan2(Wy,Wx)；肩部在 (0,0,ARM_SHOULDER_Z)
# 平面两连杆：r=480cos(θ1)+520cos(θ1+θ2)，z−260=480sin(θ1)+520sin(θ1+θ2)，θ1=J2+90°，θ2=−J3
# 腕心距肩 > ARM_L1+ARM_L2-ARM_REACH_MARGIN 时控制器会 GetInverseKin Fail 20031（如 60 号上挂钩原过渡点 1011mm>1000mm）
ARM_WRIST_D = 168.0          # 法兰到腕心距离 mm
ARM_SHOULDER_Z = 260.0       # 肩部高度 mm
ARM_L1 = 480.0               # 大臂 mm
ARM_L2 = 520.0               # 小臂 mm
ARM_REACH_MARGIN = 40.0      # 可达余量 mm：腕心距肩 <= L1+L2-余量 才认为可达（历史成功最大 901mm）
ERROR_CODE_IK = 20031        # 逆解失败时返回给 RCS 的错误码（沿用控制器 20031）

class MotionFault(Exception):
    """运动故障（如 GetInverseKin 逆解失败）：执行线程置位 motion_fault，业务线程在状态机循环中抛出并终止当前任务"""
    def __init__(self, fault):
        Exception.__init__(self, str(fault))
        self.fault = fault
'''

def patch_action(fn):
    p = os.path.join(BASE, fn)
    raw = open(p, 'rb').read()
    assert raw[:3] != b'\xef\xbb\xbf' and b'\r\n' not in raw
    s = raw.decode('utf-8')
    if 'MotionFault' in s:
        print(fn, 'already patched'); return
    # 1) 常量 + MotionFault 类：插在 class SingleAction 之前
    anchor = '\n\nclass SingleAction(threading.Thread):\n'
    assert s.count(anchor) == 1
    s = s.replace(anchor, '\n' + CONSTS + '\n\nclass SingleAction(threading.Thread):\n', 1)
    # 2) __init__ 增加 motion_fault
    anchor = "        self.ssqq01 = 0\n        self.number_30 = 0#上一次全局识别后剩余的纱锭数量\n"
    assert s.count(anchor) == 1
    s = s.replace(anchor, anchor + "        self.motion_fault = None   # A: 逆解失败等运动故障信息；非 None 时所有状态机循环终止\n", 1)
    # 3) run() 检查 motion_fault
    old = '''    def run(self):
        while not rospy.is_shutdown():
            if self.stepEnble:
                link = self.getStep()
                if link != False:
                    self.executionStep(link)        
            time.sleep(0.01)
'''
    new = '''    def run(self):
        while not rospy.is_shutdown():
            if self.stepEnble and self.motion_fault is None:
                link = self.getStep()
                if link != False:
                    self.executionStep(link)        
            time.sleep(0.01)
'''
    assert s.count(old) == 1; s = s.replace(old, new)
    # 4) typeID 19 失败时置故障
    old = '''        if link['typeID'] == 19:
            link['pos1'] = config.currentaxle
            if self.scara.WayPointEx3(link):
                link['State'] = False
'''
    new = '''        if link['typeID'] == 19:
            link['pos1'] = config.currentaxle
            if self.scara.WayPointEx3(link):
                link['State'] = False
            else:
                info = getattr(self.scara, 'last_ik_fail', None)
                if info is not None:
                    self._set_motion_fault(link, info)
'''
    assert s.count(old) == 1; s = s.replace(old, new)
    # 5) 所有状态机循环加故障检查
    old = "        while config.moveState != True:\n"
    new = "        while config.moveState != True:\n            if self.motion_fault is not None:\n                raise MotionFault(self.motion_fault)\n"
    n = s.count(old); assert n == 12, n
    s = s.replace(old, new)
    # 6) 顶层函数重命名 + 包装
    def rename(old_def, new_name, wrapper):
        nonlocal s
        assert s.count(old_def) == 1, old_def
        s = s.replace(old_def, wrapper + '\n' + old_def.replace('def ' + new_name + '_impl', 'def ' + new_name + '_impl', 1), 1)
    # 6a robotInit
    old = "    def robotInit(self):\n        action = 0\n"
    wrapper = '''    def robotInit(self):
        """上电初始化/回零入口：捕获逆解失败等运动故障，避免业务线程被异常终止"""
        try:
            return self._robotInit_impl()
        except MotionFault as mf:
            config.log.logger.info("robotInit 因运动故障终止: " + str(mf.fault))
            self.motion_fault = None
            self.links = []
            return self._pose_dict_from_current()

    def _robotInit_impl(self):
        action = 0
'''
    assert s.count(old) == 1; s = s.replace(old, wrapper, 1)
    # 6b tray_platform
    old = "    def tray_platform(self,vector300,euler300,yarn1,parameter3,materialID):\n"
    wrapper = '''    def tray_platform(self,vector300,euler300,yarn1,parameter3,materialID):
        """托盘->载台入口：捕获运动故障，返回 (位姿, 0, 0) 保持与 robot.py 的解包约定"""
        try:
            return self._tray_platform_impl(vector300,euler300,yarn1,parameter3,materialID)
        except MotionFault as mf:
            config.log.logger.info("tray_platform 因运动故障终止: " + str(mf.fault))
            self.motion_fault = None
            self.links = []
            return {"vector300": np.array(vector300, dtype=float), "euler300": dict(euler300) if isinstance(euler300, dict) else euler300}, 0, 0

    def _tray_platform_impl(self,vector300,euler300,yarn1,parameter3,materialID):
'''
    assert s.count(old) == 1; s = s.replace(old, wrapper, 1)
    # 6c platform_Yarn
    old = "    def platform_Yarn(self,vector,euler,yarn1,parameter3,project,materialID):\n"
    wrapper = '''    def platform_Yarn(self,vector,euler,yarn1,parameter3,project,materialID):
        """挂纱(SS)入口：逆解失败等运动故障时返回失败三元组 (False, 位姿, 错误码)"""
        try:
            return self._platform_Yarn_impl(vector,euler,yarn1,parameter3,project,materialID)
        except MotionFault as mf:
            config.log.logger.info("platform_Yarn 因运动故障终止: " + str(mf.fault))
            self.motion_fault = None
            self.links = []
            a = {"vector300": np.array(vector, dtype=float), "euler300": dict(euler) if isinstance(euler, dict) else euler}
            return False, a, ERROR_CODE_IK

    def _platform_Yarn_impl(self,vector,euler,yarn1,parameter3,project,materialID):
'''
    assert s.count(old) == 1; s = s.replace(old, wrapper, 1)
    # 6d Yarn_platform
    old = "    def Yarn_platform(self,vector300,euler300,yarn1,parameter3,project,materialID):\n"
    wrapper = '''    def Yarn_platform(self,vector300,euler300,yarn1,parameter3,project,materialID):
        """下纱(XX)入口：逆解失败等运动故障时返回失败五元组 (False, 位姿, 错误码, 0, 0)"""
        try:
            return self._Yarn_platform_impl(vector300,euler300,yarn1,parameter3,project,materialID)
        except MotionFault as mf:
            config.log.logger.info("Yarn_platform 因运动故障终止: " + str(mf.fault))
            self.motion_fault = None
            self.links = []
            a = {"vector300": np.array(vector300, dtype=float), "euler300": dict(euler300) if isinstance(euler300, dict) else euler300}
            return False, a, ERROR_CODE_IK, 0, 0

    def _Yarn_platform_impl(self,vector300,euler300,yarn1,parameter3,project,materialID):
'''
    assert s.count(old) == 1; s = s.replace(old, wrapper, 1)
    # 6e platform_tray
    old = "    def platform_tray(self,vector300,euler300,yarn1,parameter3,materialID):\n"
    wrapper = '''    def platform_tray(self,vector300,euler300,yarn1,parameter3,materialID):
        """载台->托盘入口：逆解失败等运动故障时返回当前位姿字典"""
        try:
            return self._platform_tray_impl(vector300,euler300,yarn1,parameter3,materialID)
        except MotionFault as mf:
            config.log.logger.info("platform_tray 因运动故障终止: " + str(mf.fault))
            self.motion_fault = None
            self.links = []
            return {"vector300": np.array(vector300, dtype=float), "euler300": dict(euler300) if isinstance(euler300, dict) else euler300}

    def _platform_tray_impl(self,vector300,euler300,yarn1,parameter3,materialID):
'''
    assert s.count(old) == 1; s = s.replace(old, wrapper, 1)
    # 7) 辅助方法：插在 hook_insert_target 之后
    anchor = '''        info = {'kind': hook_kind, 'bias': bias, 'axis_len': axis_len,
                'depth_from_long': axis_len + bias}   # 最终挂点距 hook_long 的沿轴距离(原=axis_len)
        return gua_short, info
'''
    helpers = '''

    def _arm_wrist_distance(self, flange_point, euler):
        """按反推的控制器 FK 估算腕心到肩部距离(mm)与平面逆解余弦 c2；用于发逆解前判断可达性"""
        tz = np.asarray(self.cal.revolve(euler, np.array([0.0, 0.0, ARM_WRIST_D])), dtype=float).reshape(-1)
        W = np.asarray(flange_point, dtype=float).reshape(-1) - tz
        r = math.hypot(W[0], W[1])
        dz = W[2] - ARM_SHOULDER_Z
        dist = math.hypot(r, dz)
        c2 = (r * r + dz * dz - ARM_L1 * ARM_L1 - ARM_L2 * ARM_L2) / (2.0 * ARM_L1 * ARM_L2)
        return dist, c2, W

    def clamp_approach_point(self, gua_long, gua_short, grab_euler):
        """B: 过渡点 gua_long 若超出机械臂可达范围（控制器会 GetInverseKin Fail 20031 并卡死），
        就沿 gua_long->gua_short 直线向内滑到刚好可达（留 ARM_REACH_MARGIN 余量）；只改起点，不改方向、终点和姿态。
        返回 (new_gua_long, info)；若 gua_short 本身也不可达，info['ok']=False。"""
        gua_long = np.array(gua_long, dtype=float)
        gua_short = np.array(gua_short, dtype=float)
        reach = ARM_L1 + ARM_L2 - ARM_REACH_MARGIN
        d0, c0, _ = self._arm_wrist_distance(gua_long, grab_euler)
        info = {'orig_dist': d0, 'orig_c2': c0, 'dist': d0, 'c2': c0, 'moved': 0.0, 's': 0.0, 'ok': True}
        if d0 <= reach and abs(c0) <= 1.0:
            return gua_long, info
        ds, cs, _ = self._arm_wrist_distance(gua_short, grab_euler)
        info['short_dist'] = ds
        info['short_c2'] = cs
        if ds > reach or abs(cs) > 1.0:
            info['ok'] = False
            return gua_long, info
        lo, hi = 0.0, 1.0
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            dm, cm, _ = self._arm_wrist_distance(gua_long + mid * (gua_short - gua_long), grab_euler)
            if dm <= reach and abs(cm) <= 1.0:
                hi = mid
            else:
                lo = mid
        new_long = gua_long + hi * (gua_short - gua_long)
        dm, cm, _ = self._arm_wrist_distance(new_long, grab_euler)
        info.update({'dist': dm, 'c2': cm, 'moved': float(np.linalg.norm(new_long - gua_long)), 's': hi, 'ok': True})
        return new_long, info

    def _set_motion_fault(self, link, info):
        """A: 逆解失败等确定性运动故障：置故障标志并清空待执行指令，由业务线程抛出 MotionFault 终止任务"""
        if self.motion_fault is not None:
            return
        self.motion_fault = {'code': info.get('code', -1), 'explain': info.get('explain', ''),
                             'target': info.get('target', str(link.get('pos', ''))), 'stage': 'GetInverseKin'}
        config.log.logger.info("!!! 运动故障: GetInverseKin 逆解失败 code={} explain={} target={} -> 终止当前任务并清空指令队列".format(
            self.motion_fault['code'], self.motion_fault['explain'], self.motion_fault['target']))
        for l in self.links:
            l['State'] = False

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
'''
    assert s.count(anchor) == 1
    s = s.replace(anchor, anchor + helpers, 1)
    # 8) 状态 7：过渡点可达性检查（在 X 平移之后）
    old = '''                            # 上挂前过渡点(长端)X左移（现场调整，默认55mm）
                            gua_long[0] += HOOK_APPROACH_SHIFT_X
                            config.log.logger.info("抓纱坐标"+str(number_3)+":"+str(grab_point))
'''
    new = '''                            # 上挂前过渡点(长端)X左移（现场调整，默认55mm）
                            gua_long[0] += HOOK_APPROACH_SHIFT_X

                            # B: 过渡点可达性检查——超出可达范围时沿 gua_long->gua_short 直线内移，避免 GetInverseKin Fail 20031
                            gua_long, reach_info = self.clamp_approach_point(gua_long, gua_short, grab_euler)
                            config.log.logger.info(
                                "挂钩过渡点可达性[{}]: 类型={} 原腕心距肩={:.1f}mm -> 新腕心距肩={:.1f}mm (可达上限{:.1f}mm, 内移{:.1f}mm, c2={:.4f})".format(
                                    number_3, hook_kind, reach_info['orig_dist'], reach_info['dist'],
                                    ARM_L1 + ARM_L2 - ARM_REACH_MARGIN, reach_info['moved'], reach_info['c2']))
                            if not reach_info['ok']:
                                config.log.logger.info(
                                    "挂钩过渡点/挂点不可达[{}]: 过渡点腕心距={:.1f}mm 挂点腕心距={:.1f}mm 上限={:.1f}mm -> 放弃本次挂纱并返回错误码{}".format(
                                        number_3, reach_info['orig_dist'], reach_info.get('short_dist', -1.0),
                                        ARM_L1 + ARM_L2 - ARM_REACH_MARGIN, ERROR_CODE_IK))
                                a = {"vector300": vector300, "euler300": euler300}
                                return False, a, ERROR_CODE_IK

                            config.log.logger.info("抓纱坐标"+str(number_3)+":"+str(grab_point))
'''
    assert s.count(old) == 1; s = s.replace(old, new, 1)
    # 9) 状态 71（死代码缓存路径）同样处理
    old = '''                            # 上挂前过渡点(长端)X左移（现场调整，默认55mm；此缓存路径已不使用）
                            gua_long[0] += HOOK_APPROACH_SHIFT_X
                            config.log.logger.info("抓纱坐标"+str(number_3)+":"+str(grab_point))
'''
    new = '''                            # 上挂前过渡点(长端)X左移（现场调整，默认55mm；此缓存路径已不使用）
                            gua_long[0] += HOOK_APPROACH_SHIFT_X
                            # B: 过渡点可达性检查（缓存路径，同样处理）
                            gua_long, reach_info = self.clamp_approach_point(gua_long, gua_short, grab_euler)
                            config.log.logger.info(
                                "挂钩过渡点可达性(缓存路径)[{}]: 原腕心距肩={:.1f}mm -> 新腕心距肩={:.1f}mm 内移{:.1f}mm".format(
                                    number_3, reach_info['orig_dist'], reach_info['dist'], reach_info['moved']))
                            if not reach_info['ok']:
                                a = {"vector300": vector300, "euler300": euler300}
                                return False, a, ERROR_CODE_IK
                            config.log.logger.info("抓纱坐标"+str(number_3)+":"+str(grab_point))
'''
    assert s.count(old) == 1; s = s.replace(old, new, 1)
    ast.parse(s)
    open(p, 'w', encoding='utf-8', newline='\n').write(s)
    print(fn, 'patched, lines', s.count('\n'))

if __name__ == '__main__':
    patch_driver()
    patch_action('ActionSingle.py')
    patch_action('ActionSingle_fan.py')
