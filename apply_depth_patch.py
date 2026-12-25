# -*- coding: utf-8 -*-
"""给 ActionSingle.py / ActionSingle_fan.py 增加挂钩插入深度标定与最终插入降速。"""
import io, sys, shutil, os

BASE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'extracted')
FILES = ['ActionSingle.py', 'ActionSingle_fan.py']

CONST_BLOCK = '''
# ===== 挂钩插入深度/进给速度标定（现场调挂纱插入深度只改这里）=====
# 下挂钩(slanting)：GetAllBelowVector 取 300/90 -> hook_long→hook_short 轴线长 210mm
#                  夹爪偏移 clamp_T2 342.377→312.377(x 小 30) -> 法兰名义行程 240mm，夹爪指名义进给 210mm
# 上挂钩(level)   ：GetAllAboveVector 取 255/90 -> 轴线长 165mm -> 夹爪指名义进给 165mm，法兰名义行程 195mm
# HOOK_INSERT_BIAS：沿 hook_long→hook_short 方向对最终挂点 gua_short 的修正(mm)
#                  负值=少插/停在更外侧(防撞)，正值=多插。只改最终挂点 gua_short，不改过渡点 gua_long。
HOOK_INSERT_BIAS = {
    'slanting': -20.0,   # 下挂钩(斜挂钩)进给修正 mm：原 0，现场"进入太深撞停"先退 20mm 起调
    'level':     0.0,    # 上挂钩(水平挂钩)进给修正 mm：现场未反馈问题，保持 0
}
HOOK_APPROACH_SHIFT_X = -55.0   # 过渡点 gua_long 相对挂点的 X 平移 mm（原代码 gua_long[0] -= 55）
HOOK_INSERT_SPEED = 200         # 最终插入段直线速度 mm/s（原 1000；降速减小撞击，范围 0<值<=2000）
'''

HELPER = '''
    def hook_insert_target(self, hook_long, hook_short, gua_short, hook_kind):
        """按 HOOK_INSERT_BIAS 修正最终挂点 gua_short（沿 hook_long->hook_short 方向平移）。
        只改最终进给终点，不动过渡点 gua_long 和姿态。返回 (np.ndarray, info dict)。"""
        hook_long = np.asarray(hook_long, dtype=float)
        hook_short = np.asarray(hook_short, dtype=float)
        gua_short = np.array(gua_short, dtype=float)
        bias = float(HOOK_INSERT_BIAS.get(hook_kind, 0.0))
        d = hook_short - hook_long
        axis_len = float(np.linalg.norm(d))
        if abs(bias) > 1e-9 and axis_len > 1e-6:
            gua_short = gua_short + bias * (d / axis_len)
        info = {'kind': hook_kind, 'bias': bias, 'axis_len': axis_len,
                'finger_travel': axis_len + bias}
        return gua_short, info

'''

OLD_SHIFT = '''                            # 上挂前过渡点(长端)X左移40mm（现场调整）
                            gua_long[0] -= 55
'''

NEW_SHIFT_STATE7 = '''                            # 挂钩插入深度修正：只改最终挂点 gua_short（沿 hook_long->hook_short 方向）
                            hook_kind = 'slanting' if self.bottomHooks[number_3*3+2] != 0 else 'level'
                            gua_short, insert_info = self.hook_insert_target(hook_long, hook_short, gua_short, hook_kind)
                            config.log.logger.info(
                                "挂钩插入深度[{}]: 类型={} 轴线长={:.1f}mm 修正={:+.1f}mm 夹爪指进给={:.1f}mm".format(
                                    number_3, insert_info['kind'], insert_info['axis_len'],
                                    insert_info['bias'], insert_info['finger_travel']))

                            # 上挂前过渡点(长端)X左移（现场调整，默认55mm）
                            gua_long[0] += HOOK_APPROACH_SHIFT_X
'''

NEW_SHIFT_STATE71 = '''                            # 上挂前过渡点(长端)X左移（现场调整，默认55mm；此缓存路径已不使用）
                            gua_long[0] += HOOK_APPROACH_SHIFT_X
'''

OLD_INSERT = '''                    links1 += self.setLinks.links_action4(poss,1000)
                    links1 += self.setLinks.links_action7()
                    links1 += self.setLinks.links_action3()
                    links1 += self.setLinks.links_action5(1)
'''
NEW_INSERT = '''                    links1 += self.setLinks.links_action4(poss,HOOK_INSERT_SPEED)   # 最终插入段降速(原1000)
                    links1 += self.setLinks.links_action7()
                    links1 += self.setLinks.links_action3()
                    links1 += self.setLinks.links_action5(1)
'''

def main():
    for fn in FILES:
        path = os.path.join(BASE, fn)
        raw = open(path, 'rb').read()
        assert raw[:3] != b'\xef\xbb\xbf', fn + ' has BOM'
        assert b'\r\n' not in raw, fn + ' has CRLF'
        src = raw.decode('utf-8')
        if 'HOOK_INSERT_BIAS' in src:
            print(fn, 'already patched, skip'); continue
        # 备份原始文件
        bak = os.path.join(BASE, fn + '.orig')
        if not os.path.exists(bak):
            shutil.copyfile(path, bak)
        # 1) 常量块
        anchor = 'from serialdemo import serialdemo\n'
        assert src.count(anchor) == 1, (fn, 'anchor', src.count(anchor))
        src = src.replace(anchor, anchor + CONST_BLOCK, 1)
        # 2) 辅助方法：插在 get_twice_point 之后、run 之前
        anchor2 = '\n\n\n    def run(self):\n        while not rospy.is_shutdown():\n'
        assert src.count(anchor2) == 1, (fn, 'anchor2', src.count(anchor2))
        src = src.replace(anchor2, '\n\n' + HELPER + '\n    def run(self):\n        while not rospy.is_shutdown():\n', 1)
        # 3) 过渡点平移 + 深度修正（第一处 = 状态7；第二处 = 死代码状态71）
        assert src.count(OLD_SHIFT) == 2, (fn, 'shift', src.count(OLD_SHIFT))
        src = src.replace(OLD_SHIFT, NEW_SHIFT_STATE7, 1)
        src = src.replace(OLD_SHIFT, NEW_SHIFT_STATE71, 1)
        # 4) 最终插入段降速（4 个 grab1 变体）
        assert src.count(OLD_INSERT) == 4, (fn, 'insert', src.count(OLD_INSERT))
        src = src.replace(OLD_INSERT, NEW_INSERT)
        assert 'HOOK_INSERT_BIAS' in src and 'hook_insert_target' in src
        open(path, 'wb').write(src.encode('utf-8'))
        print(fn, 'patched OK, lines:', src.count('\n'))

if __name__ == '__main__':
    main()
