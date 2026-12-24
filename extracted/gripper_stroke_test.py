#!/usr/bin/env python3
# coding:utf-8
"""
钧舵 JODELL RG 系列电动夹爪 —— 行程（位置）控制测试（USB-RS485 / Modbus-RTU 直连）

和产线的关系：
  挂纱项目 serialdemo.py 里夹爪是 FT232 USB转485 直连（115200 8N1，从站 9），
  用的是标准 Modbus-RTU 0x10 写 3 个寄存器（0x03E8 起）：
      打开：09 10 03E8 0003 06 0009 0000 FFFF ...
      关闭：09 10 03E8 0003 06 0009 FF00 FFFF ...
  位置字节写死成 0x00（全开）/0xFF（全闭），所以只能全开全关。
  本脚本保留同样的报文结构，只把位置改成可调：

      寄存器 0x03E8 = 0x0009          rACT=1 使能 + rGTO=1 执行
      寄存器 0x03E9 = pos << 8       位置：0x00=完全张开，0xFF=完全闭合（线性）
      寄存器 0x03EA = force<<8 | speed   低字节速度 0~255，高字节力 0~255

  pos = round(255 × (1 − 开口mm / 行程mm))
  RG75-300 行程 75mm；RG52-050 行程 52mm。

用法：
  python3 gripper_stroke_test.py -i                    # 交互：输入 张开/关闭 + 行程量(mm)
  python3 gripper_stroke_test.py --run --gap 60        # 夹到 60mm 开口
  python3 gripper_stroke_test.py --run --pos 51        # 直接给 0~255 位置
  python3 gripper_stroke_test.py --run --sweep 30,45,60,75
  python3 gripper_stroke_test.py --run --monitor       # 只读状态，不动作
  python3 gripper_stroke_test.py --port /dev/ttyUSB0 -i   # 手动指定串口

交互模式只需两个参数：
  动作(张开/关闭) -> 行程量(mm，两指之间的目标开口)，输入 s 看状态，q 退出

注意：
  1. 串口默认按 FT232(VID 0x0403/PID 0x6001) 自动查找，找不到时用 --port 指定。
  2. 0/255 是机械止点，实际使用建议两端留 3~5 的余量。
  3. 夹到物体想要稳定反馈"夹到"，目标开口要比物体尺寸再小约 2~3mm（255 的 2%）。
  4. 若数值变大反而张开，加 --invert。
"""

import argparse
import sys
import time

import serial
import serial.tools.list_ports

TARGET_VID = 0x0403          # FT232
TARGET_PID = 0x6001

REG_CTRL = 0x03E8            # 控制寄存器
REG_STATUS = 0x07D0          # 状态寄存器首地址（只读）

CTRL_ENABLE = 0x0001         # rACT=1, rMODE=0（参数控制模式）
CTRL_DISABLE = 0x0000
CTRL_MOVE = 0x0009           # rACT=1, rGTO=1

OBJ_TEXT = {0: "运动中", 1: "内撑到物体", 2: "外夹到物体", 3: "到位/未检测到物体"}


def crc16_modbus(data):
    """Modbus-RTU CRC16，返回 (低字节, 高字节)。"""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFF, (crc >> 8) & 0xFF


def find_target_port():
    for p in serial.tools.list_ports.comports():
        if p.vid == TARGET_VID and p.pid == TARGET_PID:
            return p.device
    return None


class Gripper(object):
    def __init__(self, port=None, slave=9, baud=115200, timeout=0.5):
        self.slave = slave
        self.port = port or find_target_port()
        if not self.port:
            ports = [p.device for p in serial.tools.list_ports.comports()]
            raise RuntimeError(
                "没找到 FT232 串口(0x0403:0x6001)，当前串口: {}；可用 --port 指定".format(ports or "无"))
        self.ser = serial.Serial(self.port, baudrate=baud, bytesize=8, parity="N",
                                 stopbits=1, timeout=timeout)
        self.ser.reset_input_buffer()
        self.read_ok = True       # 读状态是否可用（个别固件/接线只写不读）

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass

    # ---------------- Modbus 基础 ----------------
    def _txn(self, pdu, resp_len):
        frame = bytearray([self.slave]) + bytearray(pdu)
        lo, hi = crc16_modbus(frame)
        frame += bytes([lo, hi])
        self.ser.reset_input_buffer()
        self.ser.write(bytes(frame))
        self.ser.flush()
        resp = self.ser.read(resp_len)
        if len(resp) < resp_len:
            # 再等一次，兼容半包
            resp += self.ser.read(resp_len - len(resp))
        if len(resp) < 5:
            raise RuntimeError("串口无回包（{} 字节）".format(len(resp)))
        if resp[1] & 0x80:
            raise RuntimeError("Modbus 异常码 {}（功能码 0x{:02X}）".format(
                resp[2], resp[1] & 0x7F))
        return resp

    def write_regs(self, addr, values):
        n = len(values)
        pdu = [0x10, (addr >> 8) & 0xFF, addr & 0xFF, 0x00, n, n * 2]
        for v in values:
            v = int(v) & 0xFFFF
            pdu += [(v >> 8) & 0xFF, v & 0xFF]
        resp = self._txn(pdu, 8)
        if resp[1] != 0x10:
            raise RuntimeError("写寄存器回包异常: {}".format(resp.hex(" ")))

    def read_regs(self, addr, count, func=0x04):
        pdu = [func, (addr >> 8) & 0xFF, addr & 0xFF, 0x00, count]
        resp = self._txn(pdu, 5 + 2 * count)
        if resp[1] != func:
            raise RuntimeError("读寄存器回包异常: {}".format(resp.hex(" ")))
        data = resp[3:3 + resp[2]]
        return [(data[i] << 8) | data[i + 1] for i in range(0, len(data) - 1, 2)]

    # ---------------- 夹爪动作 ----------------
    def enable(self):
        self.write_regs(REG_CTRL, [CTRL_DISABLE])
        time.sleep(0.2)
        self.write_regs(REG_CTRL, [CTRL_ENABLE])
        time.sleep(0.3)

    def move(self, pos, speed=200, force=150, wait=True, timeout=6.0):
        """pos：0~255（0=最大张开，255=最大闭合）。"""
        pos = max(0, min(255, int(pos)))
        speed = max(0, min(255, int(speed)))
        force = max(0, min(255, int(force)))
        self.write_regs(REG_CTRL, [CTRL_MOVE, pos << 8, (force << 8) | speed])
        if wait:
            return self.wait_done(timeout)
        return True

    def wait_done(self, timeout=6.0):
        if not self.read_ok:
            time.sleep(0.5)
            return True
        t0 = time.time()
        while time.time() - t0 < timeout:
            try:
                st, _, _ = self.read_status_raw()
            except RuntimeError as e:
                print("   [warn] 读状态失败，之后不再等待状态: {}".format(e))
                self.read_ok = False
                return True
            if ((st >> 3) & 0x01) == 0 and ((st >> 4) & 0x03) == 3:
                return True
            time.sleep(0.05)
        return False

    # ---------------- 状态 ----------------
    def read_status_raw(self):
        vals = self.read_regs(REG_STATUS, 3, func=0x04)
        while len(vals) < 3:
            vals.append(0)
        return vals[0], vals[1], vals[2]

    def status(self):
        reg0, reg1, reg2 = self.read_status_raw()
        reg3 = 0
        try:
            reg3 = self.read_regs(REG_STATUS + 3, 1, func=0x04)[0]
        except Exception:
            pass
        temp = reg3 >> 8
        if temp > 127:
            temp -= 256
        return {
            "enabled": reg0 & 0x01,
            "drop": (reg0 >> 1) & 0x01,
            "mode": (reg0 >> 2) & 0x01,
            "gto": (reg0 >> 3) & 0x01,
            "sta": (reg0 >> 4) & 0x03,
            "obj": (reg0 >> 6) & 0x03,
            "fault": reg1 & 0xFF,
            "pos": reg1 >> 8,
            "speed": reg2 & 0xFF,
            "current": reg2 >> 8,
            "voltage": reg3 & 0xFF,
            "temp": temp,
        }

    def dump(self):
        if not self.read_ok:
            return {"pos": 0}
        try:
            s = self.status()
        except Exception as e:
            self.read_ok = False
            print("[warn] 读状态失败（之后只控制不读状态）: {}".format(e))
            return {"pos": 0}
        print("状态: 使能={enabled} 模式={mode}(0参数/1定参) 动作={gto} 行程态={sta} "
              "目标检测={obj}({objtxt})".format(objtxt=OBJ_TEXT.get(s["obj"], "?"), **s))
        print("      故障=0x{fault:02X} 位置={pos}/255 速度={speed} 电流={current} "
              "母线={voltage}V 温度={temp}℃".format(**s))
        return s


def pos_to_gap(pos, stroke):
    return stroke * (1.0 - pos / 255.0)


def gap_to_pos(gap, stroke):
    return int(round(255.0 * (1.0 - float(gap) / stroke)))


def main():
    ap = argparse.ArgumentParser(description="钧舵RG夹爪行程控制（USB-RS485 Modbus-RTU）")
    ap.add_argument("--port", default=None, help="串口，默认自动查找 FT232(0x0403:0x6001)")
    ap.add_argument("--slave", type=int, default=9, help="夹爪 Modbus 从站号（现产线为 9）")
    ap.add_argument("--stroke", type=float, default=75.0,
                    help="夹爪行程 mm（RG75-300=75，RG52-050=52）")
    ap.add_argument("--pos", type=int, default=None, help="目标位置 0~255（0=最大张开，255=最大闭合）")
    ap.add_argument("--gap", type=float, default=None, help="目标开口 mm，会和 --pos 换算")
    ap.add_argument("--speed", type=int, default=200, help="速度 0~255")
    ap.add_argument("--force", type=int, default=150, help="夹持力 0~255")
    ap.add_argument("--sweep", default=None, help="依次走多个位置，逗号分隔，例如 30,45,60,75")
    ap.add_argument("--monitor", action="store_true", help="只读状态，不动作")
    ap.add_argument("--invert", action="store_true", help="反向：按 255-pos 下发")
    ap.add_argument("--no-wait", action="store_true", help="下发后不等动作完成")
    ap.add_argument("--run", action="store_true", help="实机执行（默认只打印计划）")
    ap.add_argument("-i", "--interactive", action="store_true", help="交互模式")
    args = ap.parse_args()

    targets = []
    if args.sweep:
        targets = [int(x) for x in args.sweep.split(",") if x.strip() != ""]
    elif args.pos is not None:
        targets = [args.pos]
    elif args.gap is not None:
        targets = [gap_to_pos(args.gap, args.stroke)]

    print("夹爪: 从站={} 行程={}mm 串口={}".format(
        args.slave, args.stroke, args.port or "自动查找FT232"))
    if targets:
        for p in targets:
            p = max(0, min(255, p))
            print("  目标 pos={:3d} -> 开口约 {:.1f}mm".format(p, pos_to_gap(p, args.stroke)))

    if not args.run and not args.interactive:
        print("\n[dry-run] 未加 --run，仅打印计划。")
        print("  实际报文: 09 10 03E8 0003 06 0009 <pos><00> <force><speed> <CRC>")
        return 0

    g = None
    try:
        g = Gripper(args.port, args.slave)
        print("已连接串口 {}".format(g.port))
        g.dump()

        if args.monitor:
            while True:
                g.dump()
                time.sleep(1.0)

        if not args.interactive:
            input("确认夹爪周围无人、无异物，回车继续（Ctrl+C 取消）...")

        print("使能...")
        g.enable()
        g.dump()

        if args.interactive:
            interactive(g, args)
            return 0

        for p in targets:
            p = max(0, min(255, p))
            send = 255 - p if args.invert else p
            t0 = time.time()
            ok = g.move(send, args.speed, args.force, wait=not args.no_wait)
            el = time.time() - t0
            print("  -> pos={} 开口约 {:.1f}mm 完成={} 用时 {:.2f}s".format(
                p, pos_to_gap(p, args.stroke), ok, el))
            if g.read_ok:
                s = g.dump()
                print("     实际位置={} ({:.1f}mm)".format(
                    s["pos"], pos_to_gap(s["pos"], args.stroke)))
        return 0
    except KeyboardInterrupt:
        print("\n已中断")
        return 1
    except Exception as e:
        print("[错误] {}".format(e))
        return 2
    finally:
        if g:
            g.close()


def interactive(g, args):
    print("""
交互控制（只需两个参数）：
  动作   ：张开 / 关闭
  行程量 ：0~{:.0f} mm，指两指之间的目标开口
  示例   ：张开 70  -> 开到 70mm 开口
           关闭 60  -> 夹到 60mm 开口（夹 60mm 的纱锭）
  其它   ：输入 s 查看状态，q 退出
""".format(args.stroke))
    while True:
        try:
            act = input("动作(张开/关闭): ").strip()
        except (EOFError, KeyboardInterrupt):
            break
        if not act:
            continue
        if act.lower() in ("q", "quit", "exit"):
            break
        if act.lower() == "s":
            g.dump()
            continue
        if act in ("张开", "开", "张", "open", "o"):
            is_open = True
        elif act in ("关闭", "关", "闭合", "夹", "close", "c"):
            is_open = False
        else:
            print("请输入 张开 或 关闭")
            continue

        try:
            text = input("行程量(mm, 0~{:.0f}): ".format(args.stroke)).strip()
            val = float(text)
        except (EOFError, KeyboardInterrupt):
            break
        except ValueError:
            print("数字格式不对")
            continue
        if not (0.0 <= val <= args.stroke):
            print("行程量超出范围 0~{}mm".format(args.stroke))
            continue

        pos = gap_to_pos(val, args.stroke)
        send = 255 - pos if args.invert else pos
        try:
            t0 = time.time()
            ok = g.move(send, args.speed, args.force)
            el = time.time() - t0
            print("{} -> 目标开口 {:.1f}mm (pos={}) 完成={} 用时 {:.2f}s".format(
                "张开" if is_open else "关闭", val, pos, ok, el))
            if g.read_ok:
                s = g.dump()
                print("     实际位置={} ({:.1f}mm)".format(
                    s["pos"], pos_to_gap(s["pos"], args.stroke)))
        except Exception as e:
            print("[错误] {}".format(e))


if __name__ == "__main__":
    sys.exit(main())
