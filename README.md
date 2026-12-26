# 大圆机挂纱动作程序（ZX-GS）

大圆机自动挂纱机械臂控制代码与挂纱动作调整记录。

## 目录说明

- `extracted/`：当前程序源码与标定/参数文件（`ActionSingle.py`、`ActionSingle_fan.py`、`ScaraDriver.py`、`upperConnectVisual.py`、`robot.py`、`serialdemo.py`、`SetLink.py`、`calculation.py`、`Tmodule.py`、`params.yaml` 等）。`*.orig` 为修改前原始备份（`git apply` 补丁基线）。
  - `extracted/history/`：原包里的历史版本/对照副本（`ActionSingle (14g).py`、`ActionSingle12.10.py`、`robot2.py` 等 15 个），仅供回溯，不参与当前运行。
- `deploy/`：已同步、可直接拷到机器人现场覆盖的部署文件（目录内现在只保留 6 个 `.py`）。
  - `ActionSingle.py`、`ActionSingle_fan.py`（两份需同时覆盖并重启；`robot.py` 实际加载 `ActionSingle_fan` 中的类）
  - `upperConnectVisual.py`（视觉通信超时撞车修复版）
  - `ScaraDriver.py`（含逆解/控制器报警保护）
  - `upperConnectROS.py`、`robot.py`（故障状态上报 RCS、锁定 Error 禁止小车前进）
- `vision/`：挂纱视觉节点程序源码（解压自现场 `src.zip`，含 `VisulGS.py`、`UpperHook*.py`、`HookGeometry.py`、`HookFailureCapture.py` 等当前源码；历史版本 zip、`.vscode` 已移出仓库，`logs/` 日志与 `__pycache__` 未入库。注意 `vision/upperConnectVisual.py` 为压缩包内附带副本，机器人通信模块请用 `deploy/upperConnectVisual.py`）。
- `挂纱动作说明.md`：挂纱动作原理与历次现场问题调整记录（第 0~29 节），调动作前先看对应章节。
- `test_ik_fault.py`：离线桩测试脚本（不连真机，验证逆解保护、过渡点倾转、插入深度、退钩下探、钩号偏移等）。
- `*.patch`：相对原始版本（`*.orig`）的累积/阶段补丁，`git apply` 可用。`挂纱动作说明.patch` 与 `逆解保护与上挂钩过渡点.patch` 为同一份最新累积补丁（前者偏记录名、后者偏功能名，可按需 `git apply`）；`挂钩插入深度.patch` 为历史阶段补丁。

## 本地归档（不随 Git 上传）

现场日志、失败图片包、原 `src.zip` 与整理出的历史 zip/IDE 配置已移到仓库外：`D:\DSHWJ\dyj_gs_archive\`

| 归档子目录 | 内容 |
|---|---|
| `deploy_runtime/` | `2026-12-23.log`、`2026-12-24.log`、`vis.log`、`12.23.zip`、`hook_failures.zip`、`src.zip` |
| `root_logs/` | `log_60.txt`、`log_60_condensed.txt` |
| `vision_history_zips/` | 13 个挂纱视觉历史版本 zip |
| `ide_meta/` | 原 `vision/.vscode` |

需要查现场日志或历史视觉版本时到上述目录取用；Git 历史中仍保留这些文件被移出前的提交。

## 当前部署基线（2026-12-24）

| 文件 | SHA256 前 16 位 | 说明 |
|---|---|---|
| `ActionSingle.py` | `499ef22d8dfafc73` | 下钩 bias −40；上钩退钩低位后退；逆解/报警 MotionFault 保护；robotInit 记录故障；取消可中断回零；13处等到位+20018瞬态重试；PLACE_FIXED 按现场表；下排优先顺序；**取纱看纱动作轨迹恢复原版** |
| `ActionSingle_fan.py` | `317941c3fa6c818a` | 同上，含 `SingleAction2 = SingleAction` |
| `ScaraDriver.py` | `45a00866454aa059` | 报警10017/20018识别；J5<0 腕部翻转拦截；轮询日志限流；WayPoint2 20018 等到位瞬态重试 |
| `serialdemo.py` | `d7971cfaefe47ead` | 夹爪使能 WriteHoldingRegistersk1/k2 改为清缓冲+单发+精确读8字节校验（修复回原点前约10秒刷 `recv data error` 卡顿） |
| `upperConnectROS.py` | `52ddc7064bb935df` | 新增 report_fault：失败时 ret_code=故障码、arm_status=2、act_status=2(未完成)、锁定 Error、发布 /robot_alarm |
| `robot.py` | `321440a8c483dba2` | platform_Yarn/Yarn_platform 返回 False 时 _abort_on_fault 上报故障并终止业务线程，不再上报完成/不清故障 |
| `upperConnectVisual.py` | `ae8e08a1d85966d7` | 视觉通信接收超时 10s→12.5s、去掉超时后额外 1s sleep；握手失败日志限流 |

## 离线测试

```bash
python test_ik_fault.py
```

## 现场部署路径

机器人端目录：`/home/jyagv/jyznrobot_ws/src/amr_robot/src/`（替换文件后重启 Python 主程序）。
