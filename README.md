# 大圆机挂纱项目（ZX-GS）

大圆机自动挂纱机械臂控制程序与挂纱视觉程序，以及挂纱动作历次调整记录。

仓库顶层按职责分为两个目录，与 `zx-cxqs` 的组织方式一致：

```
ZX-GS/
├── robot/    机械臂控制程序、部署文件、离线测试、补丁与调整说明
└── vision/   挂纱视觉节点程序源码
```

## robot/ —— 机械臂

- `robot/extracted/`：当前程序源码与标定/参数文件（`ActionSingle.py`、`ActionSingle_fan.py`、`ScaraDriver.py`、`upperConnectVisual.py`、`robot.py`、`serialdemo.py`、`SetLink.py`、`calculation.py`、`Tmodule.py`、`params.yaml` 等）。`*.orig` 为修改前原始备份（`git apply` 补丁基线）。
  - `robot/extracted/history/`：原包里的历史版本/对照副本（`ActionSingle (14g).py`、`ActionSingle12.10.py`、`robot2.py` 等 15 个），仅供回溯，不参与当前运行。
- `robot/deploy/`：已同步、可直接拷到机器人现场覆盖的部署文件（目录内只保留 6 个 `.py`）：
  - `ActionSingle.py`、`ActionSingle_fan.py`（两份需同时覆盖并重启；`robot.py` 实际加载 `ActionSingle_fan` 中的类）
  - `ScaraDriver.py`（含逆解/控制器报警保护）
  - `robot.py`、`upperConnectROS.py`（失败状态上报 RCS、锁定 Error 禁止小车前进）
  - `upperConnectVisual.py`（视觉通信超时 10s→12.5s 修复版）
- `robot/挂纱动作说明.md`：挂纱动作原理与历次现场问题调整记录（第 0~29 节），调动作前先看对应章节。
- `robot/test_ik_fault.py`：离线桩测试脚本（不连真机；脚本内部使用相对自身的 `extracted/` 路径，无需修改机器路径）。
- `robot/apply_*.py`：历史补丁生成脚本（相对脚本自身 `extracted/` 路径）。
- `robot/*.patch`：相对原始版本（`*.orig`）的累积/阶段补丁，`git apply` 可用。`挂纱动作说明.patch` 与 `逆解保护与上挂钩过渡点.patch` 为同一份最新累积补丁；`挂钩插入深度.patch` 为历史阶段补丁。

### 当前部署基线（2026-12-24）

| 文件 | SHA256 前 16 位 | 说明 |
|---|---|---|
| `ActionSingle.py` | `1e6f51a40c73aa08` | 上钩退钩“下探→低位水平后退→直接回基准”（已取消抬升到 gua_long 的第4步）；含逆解/报警 MotionFault 保护 |
| `ActionSingle_fan.py` | `832d0a49a975f2c1` | 同上，含 `SingleAction2 = SingleAction` |
| `ScaraDriver.py` | `fbc6d39554a446dc` | 识别控制器报警 10017 / WayPoint 20018，记录故障供上层停机 |
| `upperConnectROS.py` | `faa56d33687e8874` | `report_fault`：失败时 ret_code=故障码、arm_status=2、act_status=2(未完成)、锁定 Error、发布 /robot_alarm |
| `robot.py` | `6d6a6a62e3bd5202` | `platform_Yarn`/`Yarn_platform` 返回 False 时 `_abort_on_fault` 上报故障并终止业务线程，不再上报完成/不清故障 |
| `upperConnectVisual.py` | `a4e2a6d81b9aed80` | 视觉通信接收超时 10s→12.5s、去掉超时后额外 1s sleep |

### 离线测试

```bash
python robot/test_ik_fault.py
```

### 现场部署路径

机器人端目录：`/home/jyagv/jyznrobot_ws/src/amr_robot/src/`（把 `robot/deploy/` 下 6 个 `.py` 覆盖到该目录后重启 Python 主程序）。

## vision/ —— 挂纱视觉

- 挂纱视觉节点程序源码（解压自现场 `src.zip`）：`VisulGS.py`、`Visul.py`、`VisulRos.py`、`UpperHook*.py`、`HookGeometry.py`、`HookFailureCapture.py`、`ConfigGS.py`、`YoloOnnx.py`、`robot.py` 等当前源码。
- 历史版本 zip、`.vscode` 等已移出仓库；`logs/` 日志与 `__pycache__` 未入库。
- 注意：`vision/upperConnectVisual.py` 为原视觉压缩包内附带副本，机器人侧通信模块请用 `robot/deploy/upperConnectVisual.py`。

## 本地归档（不随 Git 上传）

现场日志、失败图片包、原 `src.zip` 与整理出的历史 zip/IDE 配置已移到仓库外：`D:\DSHWJ\dyj_gs_archive\`

| 归档子目录 | 内容 |
|---|---|
| `deploy_runtime/` | `2026-12-23.log`、`2026-12-24.log`、`vis.log`、`12.23.zip`、`hook_failures.zip`、`src.zip` |
| `root_logs/` | `log_60.txt`、`log_60_condensed.txt` |
| `vision_history_zips/` | 13 个挂纱视觉历史版本 zip |
| `ide_meta/` | 原 `vision/.vscode` |

需要查现场日志或历史视觉版本时到上述目录取用；Git 历史中仍保留这些文件被移出前的提交。
