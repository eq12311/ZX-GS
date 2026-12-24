# -*- coding: utf-8 -*-
"""把 B 从“沿 gua_long->gua_short 内移”改为“夹持点保持原位、只把过渡姿态朝可达方向倾转一个小角度”。
原因：内移会让到达时纱锭离挂钩太近(60号: 距钩尖外 81.8mm -> 40.8mm)，倾转保持原设计夹持点(距钩尖外 81.8mm)不变。
"""
import ast, os, sys
BASE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'extracted')

OLD_METHOD_START = "    def clamp_approach_point(self, gua_long, gua_short, grab_euler):\n"
NEW_METHOD = '''    @staticmethod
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

'''
OLD_METHOD_END = "        info.update({'dist': dm, 'c2': cm, 'moved': float(np.linalg.norm(new_long - gua_long)), 's': hi, 'ok': True})\n        return new_long, info\n"

# ---- state 7 ----
OLD7 = '''                            if project['task']['endAddress'][0]['buffList'][0] not in [26, 27, 28, 29,30,31]:
                                if project['task']['endAddress'][0]['buffList'][0] in [24, 42, 6, 60]:
                                    self.clamp_T2 = np.array([342.37762647, 0.5084193 , 115.37275631]) #夹爪偏移
                                    gua_long = self.cal.GetThePinchPoint(hook_long,grab_euler,self.clamp_T2)
                                    self.clamp_T2 = np.array([282.37762647, 0.5084193 , 115.37275631]) #夹爪偏移
                                    gua_short = self.cal.GetThePinchPoint(hook_short,grab_euler,self.clamp_T2)
                                else:
                                    self.clamp_T2 = np.array([342.37762647, 0.5084193 , 115.37275631]) #夹爪偏移（x,y,z(上减下加)）
                                    # self.clamp_T2 = np.array([342.37762647, -0.5084193 , 115.37275631]) #夹爪偏移（x,y,z(上减下加)）gui
                                    gua_long = self.cal.GetThePinchPoint(hook_long,grab_euler,self.clamp_T2)
                                    self.clamp_T2 = np.array([312.37762647, 0.5084193 , 115.37275631]) #夹爪偏移
                                    # self.clamp_T2 = np.array([302.37762647, -1.5084193 , 115.37275631]) #夹爪偏移 gui
                                    gua_short = self.cal.GetThePinchPoint(hook_short,grab_euler,self.clamp_T2)
                            else:
                                self.clamp_T2 = np.array([352.37762647, 0.5084193 , 115.37275631]) #夹爪偏移
                                gua_long = self.cal.GetThePinchPoint(hook_long,grab_euler,self.clamp_T2)
                                self.clamp_T2 = np.array([342.37762647, 0.5084193 , 115.37275631]) #夹爪偏移
                                gua_short = self.cal.GetThePinchPoint(hook_short,grab_euler,self.clamp_T2)
                                
'''
NEW7 = '''                            if project['task']['endAddress'][0]['buffList'][0] not in [26, 27, 28, 29,30,31]:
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
                                self.clamp_T2 = np.array([352.37762647, 0.5084193 , 115.37275631]) #夹爪偏移
                                t2_long = self.clamp_T2.copy()
                                gua_long = self.cal.GetThePinchPoint(hook_long,grab_euler,self.clamp_T2)
                                self.clamp_T2 = np.array([342.37762647, 0.5084193 , 115.37275631]) #夹爪偏移
                                gua_short = self.cal.GetThePinchPoint(hook_short,grab_euler,self.clamp_T2)
                                
'''
OLD7B = '''                            # B: 过渡点可达性检查——超出可达范围时沿 gua_long->gua_short 直线内移，避免 GetInverseKin Fail 20031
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
                            config.log.logger.info("抓纱姿态"+str(number_3)+":"+str(euler11))
                            config.log.logger.info("过渡坐标"+str(number_3)+":"+str(gua_long))
                            config.log.logger.info("上挂坐标"+str(number_3)+":"+str(gua_short))
                            config.log.logger.info("上挂姿态"+str(number_3)+":"+str(grab_euler))
                            
                            if self.bottomHooks[number_3*3+2] == 0:
                                 if project['task']['endAddress'][0]['buffList'][0] in [26, 27, 28, 29,30,31]:
                                      current_vector = self.grab1_ts(vector300,euler300,grab_point,euler11,gua_long,grab_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3)
                                 else:
                                      current_vector = self.grab1(vector300,euler300,grab_point,euler11,gua_long,grab_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3)
                            else:
                                 if project['task']['endAddress'][0]['buffList'][0] in [2,3,4,5,6,24,23,22,21,20,42,41,40,39,38,60,59,58,57,56]:
                                      current_vector = self.grab1_ts2(vector300,euler300,grab_point,euler11,gua_long,grab_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3)
                                 else:
                                      current_vector = self.grab1_ts1(vector300,euler300,grab_point,euler11,gua_long,grab_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3)
'''
NEW7B = '''                            # B(倾转版): 过渡点腕心超限时，保持夹持点(纱锭)在世界坐标不动，只把过渡姿态绕夹持点倾转小角度使腕心可达；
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
                                      current_vector = self.grab1_ts(vector300,euler300,grab_point,euler11,gua_long,approach_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3)
                                 else:
                                      current_vector = self.grab1(vector300,euler300,grab_point,euler11,gua_long,approach_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3)
                            else:
                                 if project['task']['endAddress'][0]['buffList'][0] in [2,3,4,5,6,24,23,22,21,20,42,41,40,39,38,60,59,58,57,56]:
                                      current_vector = self.grab1_ts2(vector300,euler300,grab_point,euler11,gua_long,approach_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3)
                                 else:
                                      current_vector = self.grab1_ts1(vector300,euler300,grab_point,euler11,gua_long,approach_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3)
'''
OLD7C = '''                            self.vector1000.append(grab_point)
                            self.vector1001.append(gua_long)
                            self.euler1000.append(grab_euler)
                            self.vector1002.append(gua_short)
                            
'''
NEW7C = '''                            self.vector1000.append(grab_point)
                            self.vector1001.append(gua_long)
                            self.euler1000.append(approach_euler)
                            self.vector1002.append(gua_short)
                            
'''
# ---- state 71 (dead code path) ----
OLD71 = '''                            gua_long = self.cal.GetThePinchPoint(hook_long,grab_euler,self.clamp_T2)
                            gua_short = self.cal.GetThePinchPoint(hook_short,grab_euler,self.clamp_T2)

                            # 上挂前过渡点(长端)X左移（现场调整，默认55mm；此缓存路径已不使用）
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
                            config.log.logger.info("抓纱姿态"+str(number_3)+":"+str(euler11))
                            config.log.logger.info("过渡坐标"+str(number_3)+":"+str(gua_long))
                            config.log.logger.info("上挂坐标"+str(number_3)+":"+str(gua_short))
                            config.log.logger.info("上挂姿态"+str(number_3)+":"+str(grab_euler))

                            if project['task']['endAddress'][0]['buffList'][0] not in [26, 27, 28, 29,30,31]:
                                current_vector = self.grab1(vector300,euler300,grab_point,euler11,gua_long,grab_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3)
                            else:
                                current_vector = self.grab1_ts(vector300,euler300,grab_point,euler11,gua_long,grab_euler, gua_short,grab_euler,vector,euler,limitH1,limitH2,parameter3)
'''
NEW71 = '''                            t2_long = self.clamp_T2.copy()
                            gua_long = self.cal.GetThePinchPoint(hook_long,grab_euler,self.clamp_T2)
                            gua_short = self.cal.GetThePinchPoint(hook_short,grab_euler,self.clamp_T2)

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
'''

def patch(fn):
    p = os.path.join(BASE, fn)
    raw = open(p, 'rb').read()
    assert raw[:3] != b'\xef\xbb\xbf' and b'\r\n' not in raw
    s = raw.decode('utf-8')
    if 'tilt_approach_pose' in s:
        print(fn, 'already patched'); return
    # 1) replace method
    i = s.index(OLD_METHOD_START)
    j = s.index(OLD_METHOD_END, i) + len(OLD_METHOD_END)
    s = s[:i] + NEW_METHOD + s[j:]
    # 2) state 7
    assert s.count(OLD7) == 1, (fn, 'OLD7', s.count(OLD7)); s = s.replace(OLD7, NEW7)
    assert s.count(OLD7B) == 1, (fn, 'OLD7B', s.count(OLD7B)); s = s.replace(OLD7B, NEW7B)
    assert s.count(OLD7C) == 1, (fn, 'OLD7C', s.count(OLD7C)); s = s.replace(OLD7C, NEW7C)
    # 3) state 71
    assert s.count(OLD71) == 1, (fn, 'OLD71', s.count(OLD71)); s = s.replace(OLD71, NEW71)
    # 4) constants comment
    old_c = "# 腕心距肩 > ARM_L1+ARM_L2-ARM_REACH_MARGIN 时控制器会 GetInverseKin Fail 20031（如 60 号上挂钩原过渡点 1011mm>1000mm）\n"
    new_c = "# 腕心距肩 > ARM_L1+ARM_L2-ARM_REACH_MARGIN 时控制器会 GetInverseKin Fail 20031（如 60 号上挂钩原过渡点 1011mm>1000mm）\n# 处理方式(B, 倾转版)：夹持点(纱锭)世界坐标不动，只把过渡姿态绕夹持点倾转小角度使腕心距肩降到可达上限内；见 tilt_approach_pose\n"
    assert s.count(old_c) == 1; s = s.replace(old_c, new_c)
    ast.parse(s)
    open(p, 'w', encoding='utf-8', newline='\n').write(s)
    print(fn, 'patched, lines', s.count('\n'))

if __name__ == '__main__':
    patch('ActionSingle.py'); patch('ActionSingle_fan.py')
