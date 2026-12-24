# 大圆机挂纱动作程序（ZX-GS）

大圆机自动挂纱机械臂控制代码与挂纱动作调整记录。

## 目录说明

- `extracted/`：程序源码与标定/参数文件（`ActionSingle.py`、`ActionSingle_fan.py`、`ScaraDriver.py`、`upperConnectVisual.py`、`robot.py`、`serialdemo.py`、`SetLink.py`、`calculation.py`、`Tmodule.py`、`params.yaml` 等）。`*.orig` 为修改前原始备份。
- `deploy/`：已同步、可直接拷到机器人现场覆盖的部署文件。
  - `ActionSingle.py`、`ActionSingle_fan.py`（两份需同时覆盖并重启；`robot.py` 实际加载 `ActionSingle_fan` 中的类）
  - `upperConnectVisual.py`（视觉通信超时撞车修复版）
  - `ScaraDriver.py`（含逆解/控制器报警保护）
  - `upperConnectROS.py`、`robot.py`（故障状态上报 RCS、锁定 Error 禁止小车前进）
- `vision/`：挂纱视觉节点程序源码（解压自现场 `src.zip`，含 `VisulGS.py`、`UpperHook*.py`、`HookGeometry.py`、`HookFailureCapture.py` 等及 13 个历史版本快照 zip；`logs/` 日志与 `__pycache__` 未入库。注意 `vision/upperConnectVisual.py` 为压缩包内附带副本，机器人通信模块请用 `deploy/upperConnectVisual.py`）。
- `挂纱动作说明.md`：挂纱动作原理与历次现场问题调整记录（第 0~29 节），调动作前先看对应章节。
- `test_ik_fault.py`：离线桩测试脚本（不连真机，验证逆解保护、过渡点倾转、插入深度、退钩下探、钩号偏移等）。
- `*.patch`：相对原始版本（`*.orig`）的累积/阶段补丁，`git apply` 可用。

## 当前部署基线（2026-12-24）

| 文件 | SHA256 前 16 位 | 说明 |
|---|---|---|
| `ActionSingle.py` | `1e6f51a40c73aa08` | 上钩退钩“下探→低位水平后退→直接回基准”（已取消抬升到 gua_long 的第4步）；含逆解/报警 MotionFault 保护 |
| `ActionSingle_fan.py` | `832d0a49a975f2c1` | 同上，含 `SingleAction2 = SingleAction` |
| `ScaraDriver.py` | `fbc6d39554a446dc` | 识别控制器报警 10017 / WayPoint 20018，记录故障供上层停机 |
| `upperConnectROS.py` | `faa56d33687e8874` | 新增 report_fault：失败时 ret_code=故障码、arm_status=2、act_status=2(未完成)、锁定 Error、发布 /robot_alarm |
| `robot.py` | `6d6a6a62e3bd5202` | platform_Yarn/Yarn_platform 返回 False 时 _abort_on_fault 上报故障并终止业务线程，不再上报完成/不清故障 |
| `upperConnectVisual.py` | `a4e2a6d81b9aed80` | 视觉通信接收超时 10s→12.5s、去掉超时后额外 1s sleep |

## 离线测试

```bash
python test_ik_fault.py
```

## 现场部署路径

机器人端目录：`/home/jyagv/jyznrobot_ws/src/amr_robot/src/`（替换文件后重启 Python 主程序）。
