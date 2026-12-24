# -*- coding: utf-8 -*-
"""下挂钩(slanting)挂纱横向补偿：仅下挂钩把过渡点+最终挂点整体沿世界 Y 平移 HOOK_HANG_OFFSET_Y['slanting'] mm（默认 -10 = Y- 1cm）。
上挂钩(level)与其它任务偏移恒为 0，不受影响。
"""
import ast, os, shutil
BASE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'extracted')

CONST_OLD = "HOOK_INSERT_SPEED = 200         # 最终插入段直线速度 mm/s（原 1000；降速减小撞击，范围 0<值<=2000）\n"
CONST_NEW = CONST_OLD + '''# ===== 下挂钩(slanting)挂纱横向补偿：世界坐标系 Y 方向偏移(mm) =====
# 现场反馈下钩插入时纱锭不居中，需在挂下挂钩时往 Y- 偏 1cm -> slanting=-10.0；上挂钩(level)固定 0 不偏移。
# 只作用于下挂钩的过渡点 gua_long 与最终挂点 gua_short(整体平移：方向/姿态/插入深度/两点间距都不变)，其它位置/任务不受影响。
HOOK_HANG_OFFSET_Y = {
    'slanting': -10.0,   # 下挂钩：世界 Y 方向偏移 mm（负 = 往 Y- 方向；1cm = -10.0）
    'level':     0.0,    # 上挂钩：不偏移
}
'''

HELPER_ANCHOR = '''        info = {'kind': hook_kind, 'bias': bias, 'axis_len': axis_len,
                'depth_from_long': axis_len + bias}   # 最终挂点距 hook_long 的沿轴距离(原=axis_len)
        return gua_short, info
'''
HELPER_NEW = HELPER_ANCHOR + '''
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
'''

OLD7 = '''                                    number_3, insert_info['kind'], insert_info['axis_len'],
                                    insert_info['bias'], insert_info['depth_from_long']))

                            # 上挂前过渡点(长端)X左移（现场调整，默认55mm）
                            gua_long[0] += HOOK_APPROACH_SHIFT_X
'''
NEW7 = '''                                    number_3, insert_info['kind'], insert_info['axis_len'],
                                    insert_info['bias'], insert_info['depth_from_long']))

                            # 下挂钩(slanting)横向补偿：仅下挂钩把过渡点与最终挂点整体沿世界 Y 平移，上挂钩不偏移
                            gua_long, gua_short, hang_offset_y = self.apply_hook_hang_offset(gua_long, gua_short, hook_kind)
                            config.log.logger.info(
                                "下挂钩横向补偿[{}]: 类型={} 世界Y偏移={:+.1f}mm -> gua_long={} gua_short={}".format(
                                    number_3, hook_kind, hang_offset_y, np.round(gua_long, 2).tolist(), np.round(gua_short, 2).tolist()))

                            # 上挂前过渡点(长端)X左移（现场调整，默认55mm）
                            gua_long[0] += HOOK_APPROACH_SHIFT_X
'''

OLD71 = '''                            # 上挂前过渡点(长端)X左移（现场调整，默认55mm；此缓存路径已不使用）
                            gua_long[0] += HOOK_APPROACH_SHIFT_X
                            # B(倾转版): 过渡点可达性处理（缓存路径，同样处理）
'''
NEW71 = '''                            # 下挂钩横向补偿（缓存路径，同样处理；此路径已不使用）
                            hook_kind_71 = 'slanting' if (len(self.bottomHooks) > number_3*2+2 and self.bottomHooks[number_3*2+2] != 0) else 'level'
                            gua_long, gua_short, hang_offset_y = self.apply_hook_hang_offset(gua_long, gua_short, hook_kind_71)
                            # 上挂前过渡点(长端)X左移（现场调整，默认55mm；此缓存路径已不使用）
                            gua_long[0] += HOOK_APPROACH_SHIFT_X
                            # B(倾转版): 过渡点可达性处理（缓存路径，同样处理）
'''

def patch(fn):
    p = os.path.join(BASE, fn)
    raw = open(p, 'rb').read()
    assert raw[:3] != b'\xef\xbb\xbf' and b'\r\n' not in raw
    s = raw.decode('utf-8')
    if 'HOOK_HANG_OFFSET_Y' in s:
        print(fn, 'already patched'); return
    assert s.count(CONST_OLD) == 1, (fn, 'const'); s = s.replace(CONST_OLD, CONST_NEW)
    assert s.count(HELPER_ANCHOR) == 1, (fn, 'helper'); s = s.replace(HELPER_ANCHOR, HELPER_NEW)
    assert s.count(OLD7) == 1, (fn, 'old7', s.count(OLD7)); s = s.replace(OLD7, NEW7)
    assert s.count(OLD71) == 1, (fn, 'old71', s.count(OLD71)); s = s.replace(OLD71, NEW71)
    ast.parse(s)
    open(p, 'w', encoding='utf-8', newline='\n').write(s)
    print(fn, 'patched, lines', s.count('\n'))

if __name__ == '__main__':
    patch('ActionSingle.py'); patch('ActionSingle_fan.py')
