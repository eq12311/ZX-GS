#!/usr/bin/env python3
# coding:utf-8
"""
2# AMR 项目运动接口验证脚本（V6 协议）

用途：
  1) 读控制器版本（PackageVersion），判断是否支持新轨迹指令集（HR6.3.3+）
  2) 对比三种走法耗时：
       - 关节 2 点（WayPoint，每点等停）
       - 关节 3 点（连续轨迹，当前->过渡->目标）
       - 关节 7 点（连续轨迹，插值加密）
  3) 现场确认 stateJ 是否 0->1->2->3、MovePathJ / MovePath 是否 OK

用法（机器人上执行）：
  python3 motion_v6_test.py            # 只打印计划和报文
  python3 motion_v6_test.py --run      # 实机执行（需输入 YES）

点位在下面 TARGET_J / MID_J 改；插值段数改 SEG1/SEG2。
"""

import argparse
import re
import sys
import time

import config
from ScaraDriver import SCARAConnect
from SetLink import SetLinks

# ============ 目标关节点（J1..J6，单位 °），按现场实际改 ============
TARGET_J = [-97.034, -38.785, 86.744, -191.987, 36.127, -170.269]
MID_J = [-60.0, -30.0, 95.0, -185.0, 33.0, -175.0]
SEG1 = 3          # 当前 -> 过渡 插值段数
SEG2 = 3          # 过渡 -> 目标 插值段数
RATIO = 1.0       # 轨迹速度比 0.01~1
# ===================================================================

TIMEOUT = 60.0


def joint_point(j):
    return {'x': float(j[0]), 'y': float(j[1]), 'z': float(j[2]),
            'u': float(j[3]), 'v': float(j[4]), 'w': float(j[5])}


def build_path(cur, via, end, n1=None, n2=None):
    n1 = SEG1 if n1 is None else n1
    n2 = SEG2 if n2 is None else n2
    pts = [list(cur)]
    for a, b, n in ((cur, via, n1), (via, end, n2)):
        n = max(1, n)
        for i in range(1, n + 1):
            t = i / float(n)
            pts.append([a[k] + (b[k] - a[k]) * t for k in range(6)])
    return pts


def path_supported(ver):
    """判断固件是否支持新轨迹指令集（HR6.3.3+）。解析失败时按不支持处理。"""
    m = re.search(r'(\d+)\.(\d+)\.(\d+)', ver or '')
    if not m:
        return False
    return (int(m.group(1)), int(m.group(2)), int(m.group(3))) >= (6, 3, 3)


def is_connected(sc):
    """SCARAConnect 没有 connected 属性，用 socket 对端信息判断是否已连上。"""
    try:
        sc.sck.getpeername()
        return True
    except Exception:
        return False


def check_health(sc):
    st = sc.readRobotStateEx()
    if not st:
        return
    if st['error']:
        raise RuntimeError("机械臂报警 errorCode={}（enable={}）".format(st['errcode'], st['enable']))
    if st['enable'] == 0:
        raise RuntimeError("机械臂掉使能")


def dispatch(link, sc):
    tid = link['typeID']
    if tid == 8:
        return sc.WayPointEx31(link)
    if tid == 9:
        if link.get('pos') is None:
            link['pos'] = config.poss_zb
        return sc.WayPointEx32(link)
    if tid == 10:
        return sc.WayPointEx33(link)
    if tid == 11:
        return sc.WayPointEx34(link)
    if tid == 12:
        return sc.WayPointEx35(link)
    if tid == 13:
        return sc.ReadRobotState1()
    if tid == 16:
        return sc.WayPointEx2(link)
    return True


def run_links(links, sc):
    for link in links:
        t0 = time.time()
        while link['State'] is True:
            check_health(sc)
            if dispatch(link, sc):
                link['State'] = False
                break
            if time.time() - t0 > TIMEOUT:
                raise RuntimeError("指令超时 typeID={}".format(link.get('typeID')))
            time.sleep(0.02)


def wait_joint(sc, target, tol=0.5, timeout=120.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if sc.GetPostion():
            cur = list(config.currentaxle)[:6]
            if max(abs(a - b) for a, b in zip(cur, list(target)[:6])) <= tol:
                return time.time() - t0
        time.sleep(0.05)
    raise RuntimeError("等待到位超时（当前 {} 目标 {}）".format(config.currentaxle, target))


def main():
    ap = argparse.ArgumentParser(description="V6 运动接口验证")
    ap.add_argument("--run", action="store_true", help="实机执行")
    ap.add_argument("--yes", action="store_true", help="跳过输入 YES")
    ap.add_argument("--ratio", type=float, default=RATIO, help="轨迹速度比 0.01~1")
    args = ap.parse_args()

    config.reparam()
    config.loginit()
    config.scaraStart()
    sc = SCARAConnect(config.ScaraHost, config.ScaraPort)
    config.scara = sc
    sl = SetLinks()
    config.setLinks = sl

    pts = build_path(TARGET_J, MID_J, TARGET_J)
    print("控制器: {}:{}".format(config.ScaraHost, config.ScaraPort))
    print("过渡关节: " + ", ".join("%.1f" % v for v in MID_J))
    print("目标关节: " + ", ".join("%.1f" % v for v in TARGET_J))
    print("useNewPath={} pathSpeedRatio={} pathRadius={}".format(
        getattr(config, 'useNewPath', True), getattr(config, 'pathSpeedRatio', 1.0),
        getattr(config, 'pathRadius', 50)))

    if not args.run:
        print("\n[dry-run] 将执行：")
        print("  1) 读 PackageVersion，确认固件")
        print("  2) 关节 2 点（WayPoint 每点等停）")
        print("  3) 关节 3 点连续轨迹（links_joint_path）")
        print("  4) 关节 7 点连续轨迹")
        print("\n轨迹报文预览：")
        for link in sl.links_joint_path(pts[:2], args.ratio, 50.0, 'drag_t1'):
            print("   typeID={} {}".format(link['typeID'], {k: v for k, v in link.items() if k != 'State'}))
        print("\n加 --run 实机执行。")
        return 0

    if not args.yes:
        print("\n确认：机械臂周围无人无遮挡。")
        if input("输入 YES 继续: ").strip() != "YES":
            return 1

    sc.start()
    t0 = time.time()
    while not is_connected(sc) and time.time() - t0 < 15:
        time.sleep(0.2)
    if not is_connected(sc):
        print("连接机械臂失败")
        return 2

    try:
        ver = sc.packageVersion()
        print("控制器版本: {}".format(ver))
        if not path_supported(ver):
            print("!! 该固件低于 HR6.3.3，不支持 InitPath/PushPathPoints/MovePathJ 新指令集，")
            print("   将自动降级为旧轨迹指令（StartPushMovePath/EndPushMovePath/MovePath）")
        if not sc.GrpEnable():
            print("GrpEnable 失败")
        sc.velocity()
        sc.velocity1()

        if not sc.GetPostion():
            print("ReadActPos 失败")
            return 4
        cur = list(config.currentaxle)
        print("当前关节: " + ", ".join("%.1f" % v for v in cur))

        # 2) 关节 2 点（每点等停）
        print("\n---- 关节 2 点（WayPoint 每点等停）----")
        t = time.time()
        run_links(sl.links_action6([joint_point(MID_J)]) + sl.links_action7(), sc)
        wait_joint(sc, MID_J)
        run_links(sl.links_action6([joint_point(TARGET_J)]) + sl.links_action7(), sc)
        wait_joint(sc, TARGET_J)
        print("  耗时 {:.3f}s".format(time.time() - t))
        print("  实测可用上限: jointSpeedMax={} linearMaxVel={}".format(
            getattr(config, 'jointSpeedMax', '-'), getattr(config, 'linearMaxVel', '-')))

        # 回到起点
        run_links(sl.links_action6([joint_point(cur)]) + sl.links_action7(), sc)
        wait_joint(sc, cur)

        # 3) 关节 3 点连续轨迹
        print("\n---- 关节 3 点连续轨迹 ----")
        three = [list(cur), list(MID_J), list(TARGET_J)]
        t = time.time()
        run_links(sl.links_joint_path(three, args.ratio, getattr(config, 'pathRadius', 50)), sc)
        wait_joint(sc, TARGET_J)
        print("  耗时 {:.3f}s".format(time.time() - t))
        run_links(sl.links_action6([joint_point(cur)]) + sl.links_action7(), sc)
        wait_joint(sc, cur)

        # 4) 点数 / 过渡半径 组合测试（7 点在 radius=100 时算不出来，逐组排查）
        groups = [
            ("5 点 radius=100", build_path(cur, MID_J, TARGET_J, 2, 2), 100.0),
            ("7 点 radius=20", build_path(cur, MID_J, TARGET_J), 20.0),
            ("7 点 radius=5", build_path(cur, MID_J, TARGET_J), 5.0),
        ]
        for tag, path_pts, rad in groups:
            print("\n---- 关节连续轨迹[{}]（{} 点）----".format(tag, len(path_pts)))
            t = time.time()
            try:
                run_links(sl.links_joint_path(path_pts, args.ratio, rad), sc)
                wait_joint(sc, TARGET_J)
                print("  耗时 {:.3f}s".format(time.time() - t))
            except RuntimeError as e:
                print("  失败: {}".format(e))
            finally:
                run_links(sl.links_action6([joint_point(cur)]) + sl.links_action7(), sc)
                wait_joint(sc, cur)

        return 0
    except RuntimeError as e:
        print("\n[错误] {}".format(e))
        return 5
    except KeyboardInterrupt:
        print("\n已中断，请在示教器上停止机械臂。")
        return 6
    finally:
        try:
            sc.threadPause()
        except Exception:
            pass


if __name__ == "__main__":
    sys.exit(main())
