# 挂纱AMR

---

**User**

这个是新的机械臂的代码，这个·框架我之前没有接触过，帮我分析一下代码里面`c:/Users/PC/Desktop/fabric3.23b - 副本/src(26.11.18 2#)/src/ActionSingle.py``c:/Users/PC/Desktop/fabric3.23b - 副本/src(26.11.18 2#)/src/robot.py``c:/Users/PC/Desktop/fabric3.23b - 副本/src(26.11.18 2#)/src/Sdatabase.py``c:/Users/PC/Desktop/fabric3.23b - 副本/src(26.11.18 2#)/src/SetLink.py``c:/Users/PC/Desktop/fabric3.23b - 副本/src(26.11.18 2#)/src/K45大圆机信息.txt`

**Assistant**

The user wants an analysis of the code framework. This is a research/analysis task, not an implementation task. I'm in Default mode. Let me read the files properly — note the Read results shown above appear to be truncated/empty for ActionSingle.py. Let me actually read the files.

I should read ActionSingle.py (the file they opened), robot.py (already have contents), Sdatabase.py (have), SetLink.py (have), K45 file (have partial - it's long).

The user asks to analyze the code. Let me read the key file ActionSingle.py since it wasn't shown, plus config, upperConnectROS, ScaraDriver, etc. to understand the framework.

Let me do a quick exploration of the directory structure and read ActionSingle.py.

Note: output should be in Chinese.

Let me start.

Let me read more of ActionSingle.py key parts, config.py, ScaraDriver.py, upperConnectROS.py, upperConnectVisual.py, and check the structure. ActionSingle.py is 146k bytes ~ 3000+ lines. Let me look at the structure via grep for def.

Let me gather: list of defs in ActionSingle.py, config.py content, and the main flow functions of robot.py (already read).

Let me be efficient: grep "^    def " in ActionSingle.py.

Now let me read key functions: tray_platform (274-574), platform_Yarn (574-1286), Yarn_platform (1286-1525), platform_tray (1525-1690), and a few recognition helpers. That's a lot. Let me read the main flow functions partially, plus ScaraDriver.py key structure, upperConnectROS.py, and SetLink (already read).

The user just wants an analysis of the framework. Let's read:
- ActionSingle.py lines 200-600 (robotInit + tray_platform)
- ScaraDriver.py defs
- upperConnectROS.py

Let me read in parallel.

Let me read a few more key things: ScaraDriver.py head (connection protocol), upperConnectROS.py, upperConnectVisual.py, calculation.py structure, and maybe Tmodule, barcode, serialdemo briefly. Also SetLink read already.

Let me read ScaraDriver.py first 160 lines and upperConnectROS.py.

Let me read upperConnectROS.py, upperConnectVisual.py, calculation.py, Tmodule, params.yaml, and RCS.txt (maybe key). Also K45大圆机信息.txt (partial has been read - it's about hooks with distances).

Let's read upperConnectROS.py and upperConnectVisual.py, calculation.py, params.yaml.

Now let me read calculation.py and Tmodule.py briefly, plus params.yaml and RCS.txt header, and ActionSingle key helper functions like object_empty, single_yarn, grab2, hooks_code. Also check platform_tray and Yarn_platform. And K45 file meaning (hook positions with distances).

Let me read calculation.py fully (11k) and Tmodule key defs, params.yaml.

I have enough for a solid architecture analysis. Let me also look at the Tmodule and the key ActionSingle functions (single_yarn, object_empty, grab2, hooks_code) briefly to describe the "vision call + pose calc + motion" pattern, plus platform_tray and Yarn_platform to explain the 4 task types. Also K45大圆机信息.txt meaning (hook distance table).

Let me read ActionSingle 1286-1560 (Yarn_platform and platform_tray beginning), 1880-2000 (helper proxies), 2457-2560 (grab1), 2844-2960 (grab3/monivisual).

Actually, I have limited need. Let me read a couple of strategic ranges.

I now have a good picture. Let me also check barcode.py's getHookNumber and readfile to explain K45 file usage, and understand K45大圆机信息.txt columns. Also read the remaining tail of K45 file? Not necessary.

Let me check barcode.py getHookNumber quickly.

I now have enough understanding. Let me write the analysis. The user asked: "这个是新的机械臂的代码，这个框架我之前没有接触过，帮我分析一下代码里面 [5 files]".

They want an explanation of the framework. Should be in Chinese, concise but structured. Maybe a diagram would help — the inline-visual guidance suggests using diagrams for architecture explanations. But it requires loading dynamic-ui skill. That's optional. Given it's an architecture explanation, a diagram could be valuable. However, the instruction says to use Inline Visuals proactively for educational/architecture requests. But it also says load the skill before generating. That adds overhead. I think a concise textual analysis with a small diagram would be good. Let me consider: the user is a developer wanting to understand a codebase. A diagram of the data flow (RCS → upperConnectROS → Business → SingleAction → SCARA/vision) would genuinely help.

I'll provide the textual analysis. Adding a diagram could help but is optional; it costs a lot of context. Given context is quite long already, I'll skip the widget and give a tight, well-structured text answer. Hmm, but the guidance strongly encourages it. Let me weigh: the request "帮我分析一下代码框架" — a layered architecture diagram would be genuinely useful. But risk of context bloat. I'll do a concise text answer with ASCII-free structured markdown. Actually I could do the diagram — it's valuable. But loading dynamic-ui skill adds tokens. The context is already huge. I'll skip and focus on the analysis quality.

Let me structure:

1. 整体架构（四层）
   - 入口 robot.py (main → rospy.init_node → Business 线程)
   - 通讯层：upperConnectROS（RCS 服务 2200/2201/2202/2203/5000）、upperConnectVisual（/visualCommand、/visualFeedback）
   - 动作层：ActionSingle（SingleAction 线程）+ SetLink（指令集构造）
   - 驱动层：ScaraDriver（机械臂 TCP 字符串协议）、serialdemo（夹爪串口）
   - 数学层：calculation / Tmodule / Sdatabase / barcode

2. 关键设计：指令队列（links list + State 标志）
   - SetLinks 构造 dict 列表，executionStep 轮询执行，typeID 分派，State=False 表示完成，getStep 返回第一个未完成的
   - 这是"非阻塞状态机"：所有动作都是把 links 压入，然后 while getStep()==False 推进

3. 业务动作：task 四种类型映射
   - TaskType 0 QSD 取纱锭 → tray_platform（托盘→载台）
   - 1 SS 上纱 → platform_Yarn（载台→挂钩）
   - 2 XX 下纱 → Yarn_platform（挂钩→载台）
   - 3 HSST → platform_tray（载台→托盘）

4. 坐标/视觉链路
   - links_visulIdent → ucv.vis_commuications → Mode 0x82/83/84/85/86/87 → idantResult
   - GetRealPoint：识别点 + 相机偏移 + 旋转矩阵@视觉坐标
   - GetThePinchPoint：法兰→夹爪偏移
   - GetTwiceIdentPoint2：二次识别点
   - RotationMatrix / camera_T / clamp_T 是硬编码标定值

5. Sdatabase：按物料号返回 纱锭尺寸参数 + 载台空位布局
6. K45大圆机信息.txt + barcode.DataMatrix：二维码→挂钩编号→距离（level/slanting，距离1~7），getHookNumber 求挂钩坐标
7. 线程模型与风险点
   - config 是全局变量模块，多线程共享 currentPos/currentaxle/links —— 隐式耦合，非线程安全
   - 使用 `while config.moveState != True` 循环 + busy-wait，容易挂死；无超时
   - ActionSingle 里大量魔法数字（点位、相机偏移、夹爪偏移）分散在各分支
   - 函数命名重复（object_empty / object_empty2 / object_empty3...），单函数 500~700 行
   - self.getStep()==False 的判断用于"上一步已完成"，实际上 links 里 State=False 的项会被跳过
   - 与另一个项目（FabricPackagingBusiness.py 那种 RCS 报警码体系）完全不同：这里 ret_code 传的是 errorCode（20 文件不存在等），且失败返回方式不一致（有的 return False,a,errorCode，有的不返回）
   - 关键 bug 隐患：executionStep 中 `if self.ssqq01 >= 5: link['State'] = None` 会让该条指令既不完成也不重试，getStep 里 `if link['State'] == True` 跳过 => 永久卡住 links 队列（State=None 不是 True，返回 False，但该 link 永远留在列表里，其它 action 仍可添加 … 实际上 getStep 只会选 True 的项，None 项被永久忽略，不会卡住，但会残留内存）
   - delay/hook 部分，hooks 用 txt 配置，依赖 startAddress location 文件名，路径 hardcode /home/jyagv/...

8. 与"包装线"老代码的关系/对比（可选）

9. 建议阅读顺序

Also mention ActionSingle.py 146KB 单文件，是主体。

Let me mention specific line references with file links. Use file:/// links.

Let me write concisely but complete. Also mention where 主循环 config.moveState is set True (robot.py end sets config.moveState = False... actually robot.py main sets config.moveState = False after spin). moveState is set True when moving? Let me check where moveState = True is assigned.

grep quickly.

我把这5个文件连同配套的 `config.py`、`ScaraDriver.py`、`upperConnectROS.py`、`upperConnectVisual.py`、`calculation.py`、`barcode.py` 一起看了。结论先说：**它采用的是“指令队列 + 状态机”式 SCARA 控制框架，不是传统的顺序调用**。理解了这一点，其余代码就都能理解了。

## 一、文件分层

| 层 | 文件 | 职责 |
|---|---|---|
| 入口 | [robot.py](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/robot.py) | `rospy.init_node` → 创建 `Business` 线程；主 `run()` 按 TaskType 分派四种工艺 |
| 通讯（RCS） | [upperConnectROS.py](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/upperConnectROS.py) | ROS Service `/robot_command` 收 2200、2201、2202、2203、5000，转成 `project` 塞进 `task_queue`；1Hz 发布 `/robot_status` |
| 通讯（视觉） | [upperConnectVisual.py](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/upperConnectVisual.py) | 发布 `/visualCommand`、订阅 `/visualFeedback`，同步等待 10s |
| 动作编排 | [ActionSingle.py](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/ActionSingle.py)（146KB，主体） | 4 个工艺函数 + 几十个原子动作组合 |
| 指令构造 | [SetLink.py](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/SetLink.py) | 把动作翻译成 `{'State':True,'typeID':N,...}` 字典列表 |
| 驱动 | [ScaraDriver.py](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/ScaraDriver.py) | 机械臂 TCP 字符串协议（`ReadActPos,0,;` 这种），收发线程 + 重连 |
| 数学 | [calculation.py](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/calculation.py) | 视觉坐标→实际坐标、法兰→夹取点、二次识别点 |
| 数据 | [Sdatabase.py](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/Sdatabase.py)、[K45大圆机信息.txt](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/K45大圆机信息.txt)、`barcode.py` | 按物料号给纱锭尺寸/载台布局；按大圆机给挂钩编号与间距 |

## 二、核心机制：links 指令队列

这是最容易看不懂的地方。`SingleAction` 是独立线程，`run()` 里以 10ms 周期执行：

```python
link = self.getStep()        # 取 links 中第一条 State==True 的指令
if link != False:
    self.executionStep(link) # 按 typeID 分派给 ScaraDriver
```

- `executionStep` 里每条分支执行成功后只做一件事：`link['State'] = False`（[ActionSingle.py#L94-198](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/ActionSingle.py#L94-L198)）。
- 业务函数因此写成 `if self.getStep() == False:` —— 意思是“队列已清空，上一步做完了，可以算下一段轨迹并压入新指令”。

`SetLinks` 就是指令字典的工厂，`typeID` 是动作码：0 读位置、1-4 夹爪（走串口）、5/6 使能、7-13 轨迹规划流水线、14 延时、15 世界坐标移动、16 关节移动、17/18 速度、19/20 世界转关节连贯动作、`"links_visulIdent"` 是视觉。

所以一个工艺函数本质是**一个大 `while` + 一个 `actionN` 状态变量**，比如 `tray_platform`（[L274-L571](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/ActionSingle.py#L274-L571)）：初始化 → 识别载台空位 → 算坐标 → 识别托盘满料 → 算纱锭坐标 → 逐颗二次识别 → 抓放 → 收尾。

## 三、四种任务的分派

`upperConnectROS._handle_message` 把 `act_name` 映射成 `TaskType`（[L120-L155](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/upperConnectROS.py#L120-L155)），`robot.py` 再分派：

| act_name | TaskType | ActionSingle 方法 | 物理动作 |
|---|---|---|---|
| QSD | 0 | `tray_platform` (L274) | 托盘 → 载台 |
| SS | 1 | `platform_Yarn` (L574) | 载台 → 挂钩（上纱） |
| XX | 2 | `Yarn_platform` (L1286) | 挂钩 → 载台（下纱） |
| HSST | 3 | `platform_tray` (L1525) | 载台 → 托盘（回收纱筒） |

注意 `act_parameter.endAddress[0].number` 会被 `int(x[2:])` 解析成 `buffList`（如 `"sj100"` → 100），后续用于查挂钩编号。

## 四、视觉与坐标链路

视觉调用统一走 `links_visulIdent`，`Mode` 是功能码：`0x82` 二维码、`0x83` 上下挂钩、`0x84` 全局纱锭、`0x85` 单个纱筒、`0x86` 放置位、`0x87` 二维码（另一套）。

拿回 `IdentificationResult` 后做三件事：

1. `GetRealPoint(识别点, 视觉坐标, 识别姿态, camera_T)` = 识别点 + 旋转后的相机偏移 + 旋转矩阵后的视觉偏移
2. `GetThePinchPoint(实际点, 夹爪姿态, clamp_T)` = 扣掉法兰到夹爪的偏移
3. 二次识别用 `GetTwiceIdentPoint2`，先算出一个悬停点再精定位

初始化和标定值都是**硬编码**在 `__init__` 里的：`camera_T`、`clamp_T1/T2`、`RotationMatrix`（[L48-L53](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/ActionSingle.py#L48-L53)），而且 `tray_platform` 过程中还会**被中途改写**（按象限切不同相机偏移，L377-L395）。同一个 `config.RotationMatrix` 在 `config.py` 里还有另一份值，两处不一致，改标定时要特别小心。

## 五、配置数据的两个来源

- **Sdatabase(materialID)**：按物料号返回 `{parameter1 内径, parameter2 外径, Yarn_height, type 1瘦高/2矮胖}` + 载台空位坐标表。`type` 直接决定抓取姿态和分区判断。
- **K45/K56大圆机信息.txt**：一行一个二维码，列含义是 `大圆机编码, 库位, 二维码ID, 左挂钩, 当前挂钩, 右挂钩, 挂钩类型(level/slanting), 距离1~7`。`barcode.DataMatrix.readfile` 解析，`getHookNumber` 用两个二维码的 x/y/z 求出横杠的倾斜角 v、w，再按 `targetHook` 匹配出挂钩的实际位置。
  - 走 `platform_Yarn` 时文件名是拼出来的：`/home/jyagv/jyznrobot_ws/src/amr_robot/src/` + `startAddress[0].location` + `大圆机信息.txt`（[L1373](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/ActionSingle.py#L1373)）；本地调试那行是注释掉的。

## 六、上手前必须知道的几个问题

1. **`while config.moveState != True` 实际是死循环**。全项目没有任何地方把它置 True，唯一的出口是函数内的 `return`。所以这些函数**不是可中断的循环**，RCS 的暂停/取消只在 `robot.py` 的 `run()` 层被检查，进到工艺函数内部就停不下来。
2. **`config` 是全局变量模块**，`currentPos`/`currentaxle`/`links`/`poss_gj` 被多线程共享，`ActionSingle` 里还有直接赋值 `config.currentaxle = [...]` 的硬编码关节值（如 L1985、L2888、L2917），属于典型的隐式耦合。
3. **返回值风格不统一**：`platform_Yarn` 失败返回 `(False, a, errorCode)`，`platform_tray` 只返回向量，错误码来源是 `barcode` 的 20 号之类，`robot.py` 里按 `result[0]` 判断——加新错误码很容易漏。
4. **视觉超时被当成正常返回**：`vis_commuications` 超时返回 `False, IdentificationResult()`，`executionStep` 里 `ssqq01 >= 5` 会把 `link['State']` 设成 `None`——该指令既不算完成也不会重试，永久滞留在 `links` 里（`getStep` 只挑 `True`，所以不卡流程但会堆积）。
5. **函数极度膨胀 + 命名重复**：`object_empty` / `object_empty2` / `object_empty3` / `object_empty100` / `object_empty1`，`single_yarn` 到 `single_yarn4_1`，语义差异全靠后缀，单函数 300~700 行。
6. 目录里还有 `ActionSingle (copy).py`、`ActionSingle(cs).py`、`ActionSingle(26.9.9).py` 等 10 个历史版本，`robot.py` 也有 `robot2/robot3/(cs)`，**改动前先确认线上跑的是哪一份**（导入的是 `ActionSingle`、`robot`，不带后缀）。

## 七、建议的阅读顺序

`SetLink.py`（看懂 typeID 清单）→ `ActionSingle.executionStep`（看懂 State 机制）→ `robot.py` 的 `run()`（看懂四种任务的入口和出入参）→ `tray_platform` 一条完整流程 → `calculation.py` 三个坐标函数 → `barcode.py` 挂钩匹配。

需要我针对某个具体函数（比如 `platform_Yarn` 的挂钩定位、或 `Yarn_platform` 的下纱逻辑）逐行拆解，或者画一张线程/数据流图，说一声。

---

**User**

这4个动作在哪个地方

**Assistant**

这 4 个动作分成三层定位：先根据 `act_name` 映射，再在 `robot.py` 分派，最后在 `ActionSingle.py` 定义。

**1. 名称映射（你打开的那张表）**
[upperConnectROS.py#L120-L126](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/upperConnectROS.py#L120-L126) 负责将 `act_name` 映射为 `TaskType`，随后 `project` 被 `put` 进 `task_queue`。

**2. 分派入口（真正调用方法的地方）** — [robot.py](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/robot.py) 的 `run()`，其中 [L118](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/robot.py#L118) 从队列取出任务：

| TaskType | 判断位置 | 实际调用 |
|---|---|---|
| 0 | [L124](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/robot.py#L124-L145) | `singleAction.tray_platform(...)` @ L129 |
| 1 | [L147](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/robot.py#L147-L218) | `singleAction.platform_Yarn(...)` @ L154 |
| 2 | [L220](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/robot.py#L220-L292) | `singleAction.Yarn_platform(...)` @ L225 |
| 3 | [L294](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/robot.py#L294-L312) | `singleAction.platform_tray(...)` @ L299 |

**3. 方法定义** — [ActionSingle.py](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/ActionSingle.py)

- `tray_platform` → [L274](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/ActionSingle.py#L274-L571)
- `platform_Yarn` → [L574](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/ActionSingle.py#L574-L1285)
- `Yarn_platform` → [L1286](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/ActionSingle.py#L1286-L1524)
- `platform_tray` → [L1525](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/ActionSingle.py#L1525-L1689)

顺便提醒：你正在看的 **L122-123 这两行注释写反了**。`"SS": 1` 的注释是 `上纱 → tray_platform`，而 TaskType=1 实际走的是 `platform_Yarn`；`"QSD": 0` 的注释是 `取纱锭 → platform_Yarn`，实际走的是 `tray_platform`。按方法名和 `robot.py` 的实际调用，应该是 `SS=上纱=载台→挂钩=platform_Yarn`，`QSD=取纱锭=托盘→载台=tray_platform`。注释会误导人，可以顺手改掉。

---

**User**

帮我将这4个的动作流程写一下

**Assistant**

The user wants the action flow of these 4 methods written out. I need to read the full bodies of these 4 functions to describe the flows accurately. I've read tray_platform fully (274-571). I need platform_Yarn (574-1285), Yarn_platform (1286-1524), platform_tray (1525-1689).

These are long. Let me read them in chunks. platform_Yarn is ~712 lines. Let me read 574-1286 in 2-3 reads, and 1286-1524, 1525-1689.

Total ~1100 lines. That's a lot of context but necessary for accuracy. Let me read them.

Actually context is high. But I need accuracy. Let me read them efficiently — read 620-1286 (I already have 574-620 roughly, L574-620 read earlier). Let me read 620-1000, 1000-1286, 1286-1524, 1525-1690.

Let me do parallel reads.

Now read platform_Yarn earlier part 574-620 I have. And need 1286-1690 for Yarn_platform and platform_tray. Let me read 1290-1524 and 1525-1690.

Also need tray_platform — I have full (274-571).

Let me read the two remaining.

Now I have all four flows. Let me write the action flows concisely with state-machine steps and return values.

Let me structure each:
1. tray_platform (QSD, 托盘→载台) L274-571
   Steps: action1: 0 init (Sdatabase, locations, limitH, grabs30) → 4 (托盘空/满 2 看点 object_empty2/object_full) → 5 (算纱锭粗略坐标, 分象限定姿态/camera_T) → 6 (逐颗二次识别 single_yarn/single_yarn3) → 71 (有没有识别到) → 7 (取放 grab2) → 6 循环 → 41 (载台重新看空位) → 999 结束 return (a, ccc, number_3)
   Note action1==1 exists for 载台空位识别, 2 计算空位; 8, 32 unreachable? action1==1/2 used? In action1==0 sets action1=4, so 1 and 2 not used in normal flow. Actually action1==2 sets action1=4 or 1. And action1==1 jump; but initialization goes directly to 4. So 1/2 are legacy dead code. Worth noting.
   Return: `return a, ccc, number_3` — ccc 0/1 whether grabs remain (剩余未放), number_3 放纱个数.

2. platform_Yarn (SS, 载台→挂钩) L574-1285
   action2: 0 init → 1 识别二维码 (QR_code / QR_code_ts, 最多3次重试 number_5) → 100 读大圆机信息 txt + getHookNumber → 计算上下挂钩二次识别点 → 2 识别下方斜挂钩 (hooks_code1/hooks_code, 3次重试 number_5_1, 兜底硬编码坐标) → 3 记录 bottomHook → 200/201 识别水平上挂钩 (hooks_code3/hooks_code2, 3次重试 number_5_2) → 202 计算全部挂纱坐标 GetAllAboveVector/GetAllBelowVector → 203 过渡点 → 4 识别载台空/满 (object_empty1/object_full, 3个看点, 有预识别 grabs51 分支) → 5/50 算纱锭坐标 → 6/60 逐颗识别 single_yarn → 7 上纱 grab1/grab1_ts → 6 循环 → 71/72 用预识别纱锭 grabs51 路径 → 997/996 重新识别 → 998 异常结束 / 999 正常结束
   Return: (True, a, sorted(hookList), len(grabs)-len(hookList)) → 在 robot.py 里 result[2] 是挂钩列表, result[3] 是 platformCount

   Wait robot.py: `count = len(result[2]); platformCount = result[3]`. And `pallet2['countList']=[result[2]]`. Yes.

3. Yarn_platform (XX, 挂钩→载台) L1286-1523
   action3: 0 init → 1 识别载台空位 (object_empty ×2 看点) → 2 计算空位坐标 → 3 识别二维码 QR_code → 100 读大圆机信息/getHookNumber → 计算 bottomHooks 精定位点 → 4 识别空纱抓取点 single_yarn2 → 5 抓放 discharge1 → 7 → 999
   Note flow: 4 → 5 → 7 → 5 loop; 6 未使用 (跳过). Return (True, a, sorted(hookList), len(hookList2), number_4) — 5 元素.

   Wait: in action3==5 → action3=7; action3==7 → if number_3-1 < len(vector_put)... uses `vector_put` which is undefined → NameError! Actually at L1499 `if number_3-1  < len(vector_put)` — vector_put is not defined in this function (it's in action3==5 as vector_put = locations[number_4]). Actually in action3==5, `vector_put = locations[number_4]` is a local variable so it persists in function scope. So len(vector_put) = len(locations[...]) which is 3 for a 3-length list. That's a bug-ish: compared against list length of a coordinate. Note as fragile.

   Hmm, careful. `vector_put` = locations[number_4], which is a 3-element numpy array. `len(vector_put)` = 3. So condition `number_3-1 < 3`. That's likely unintended but works for ≤3 hooks. Worth flagging briefly? The user asked for flows; I can add a short "隐患" note.

4. platform_tray (HSST, 载台→托盘) L1525-1688
   action4: 0 init (Sdatabase → locations 载台空位布局) → 1 识别载台满 (object_full ×2 看点) → 2 算抓取点 → 3 识别载台空位 object_empty3 (L1576 注释写"2个看点"但只调一次) → 4 用 8 个固定视觉占位点 location_vis_1 算放料点+姿态 → 5 逐颗二次识别 single_yarn4 → 6 抓放 grab3 → 5 循环 → 8 空载台兜底 single_yarn4_1 → 9999 结束
   Return: a (only vector), no count.
   Note: action4==7 references sc2 undefined → dead code. And 单元格 empties: locations from Sdatabase appended with 8 computed points → means locations grows.

Now write the answer. Keep it structured, with state numbers in order, the vision Mode used, and return signature. Include a summary table at the end of "state machine skeleton" pattern.

I should be careful not to be too verbose. But user asked for flows, so reasonable detail.

Use links to file lines.

Let me write in Chinese.

For each, include:
- 入口参数
- 状态迁移链
- 关键视觉 Mode
- 返回

Also note common骨架: while + getStep()==False gate.

Let me double-check platform_Yarn state 0-1 details: at L578-618 init sets action2 = 1; then 1 identifies QR code and sets action2=100. Good.

Also `platform_Yarn` initial `self.sopso,locations = Sdatabase.Sdatabase(materialID)` — locations unused mostly.

For tray_platform: init sets action1 = 4 directly (after resetting grabs etc.), so states 1/2/8/32/61/71 are legacy. Actually 71 is reachable from 6. 61 reachable from 71. 41 reachable from 6/61 when ss12124 != 0.

Return in tray_platform: `return a,ccc,number_3` at 999 (L562-571) — a={vector300,euler300}, ccc 0/1, number_3 放置数量.

In robot.py TaskType 0: `current_vector,ccc,number_3 =self.singleAction.tray_platform(...)` then stateList empty if ccc==0 else half_full. So ccc=1 means 载台还有未放的纱锭? Actually ccc computed as 1 if len(grabs)>0 else 0 at 999; meaning 托盘上还剩余纱锭没搬完 → half_full. Yes.

Now write. Also mention vision modes used per state:
- 0x84 全局纱锭 (object_full/object_empty2)
- 0x86 放置位 (object_empty)
- 0x85 单个纱筒 (single_yarn)
- 0x82/0x87 二维码 (QR_code: 0x87)
- 0x83 上下挂钩 (hooks_code*)

Let me verify hooks_code uses Mode... Let me check hooks_code1 quickly. Around L2221. I recall object_empty uses Mode 0x86. hooks_code probably 0x83. I'll check with a grep for Mode in the 2160-2280 range to be accurate.

Actually I should verify rather than assume. Let me grep lines with 'links_visulIdent' and nearby Mode in ranges 2160-2460.

Let me just grep "Mode = 0x8" with line numbers to map.

下面按状态机的 `actionN` 顺序，逐个梳理这 4 个动作的流程；括号里是视觉功能码（Mode）。所有状态迁移都套在同一个骨架里：`while config.moveState != True:` + `if self.getStep() == False:`（上一条指令执行完才进入下一状态）。

## 1. `tray_platform` — QSD 取纱锭：托盘 → 载台
[L274-L571](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/ActionSingle.py#L274-L571)

| 状态 | 动作 |
|---|---|
| 0 | 初始化：`Sdatabase(materialID)` 取纱锭尺寸+载台布局；清 `grabs50/51/52`；`limitH2 = 纱锭高+300` |
| 4 | 看托盘：第 1 点 `object_empty2` 判断空/满，第 2 点 `object_full`（0x84） |
| 5 | 把视觉 `Grab` 点用 `GetRealPoint` 转实际坐标，`GetOneList(50)` 去重；按象限分 3 组（`w=-180/0/90`）并切换对应的 `camera_T`；再按 `sopso["type"]` 定放置姿态 |
| 6 | 逐颗二次精定位：`GetTwiceIdentPoint2(..., [100/-20, 350])` → `single_yarn`(同侧) / `single_yarn3`(异侧)（0x84 vt=1） |
| 71 | 判断这次有没有识别到纱锭：有 → 7；没有 → 删掉这颗候选点转 61 |
| 61 | 换姿态重试一次 `single_yarn_12`，失败回 6/41 |
| 7 | **抓放**：算 `get_point`（夹爪偏移 `clamp_T1` 按 w 分档）+ 载台空位 `put_point` → 调 `grab2`；记录 `grabs51/52` 供后续复用 |
| 41 | 载台空位被占满或中途失败时，重新看载台空位（2 个看点），回 5 |
| 999 | 结束，`return a, ccc, number_3` |

- 返回值：`ccc` = 托盘上还有没有剩纱（1=有→RCS 上报 `half_full`），`number_3` = 成功放置颗数。对应 [robot.py#L129-L145](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/robot.py#L129-L145)。
- 状态 1/2/8/32 是历史遗留，正常流程进不去。

## 2. `platform_Yarn` — SS 上纱：载台 → 挂钩
[L574-L1285](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/ActionSingle.py#L574-L1285)，是最长的一条。

| 状态 | 动作 |
|---|---|
| 0 | 初始化：`Sdatabase(materialID)`，`limitH2 = 纱锭高+400` |
| 1 | 识别二维码 `QR_code` / `QR_code_ts`（0x87），3 个备选拍摄点轮流试（`number_5` 最大 3 次） |
| 100 | 读 `{endAddress.location}大圆机信息.txt` → `readfile` → `getHookNumber(..., buffList)` 得到 `useHook` 和上下挂钩坐标；把挂钩两两配对算方向 `v/w`，生成二次识别点（`GetTwiceIdentPoint2`，偏移 `[-70,0,370]`） |
| 2 | 识别**斜（下）挂钩**：`hooks_code1`（首颗）/ `hooks_code`（其余）（0x83 vt=1）；3 次重试（`number_5_1`）；全挂空时用一组硬编码兜底坐标 |
| 3 | 记录 `idantResult.BottomHook` 实际坐标；没识别到且重试 3 次 → 203 异常结束 |
| 200/201 | 识别**水平（上）挂钩**：`hooks_code3`（首颗）/ `hooks_code2`（0x83 vt=0），`v` 均为 3 次重试（`number_5_2`） |
| 202 | `GetAllBelowVector(code2+bottomHook, 280, 300, 90)` + `GetAllAboveVector(code2+upperHook, 205, 90)` 合成全部挂纱点 `self.bottomHooks` |
| 203 | 走一个硬编码过渡点；`ssaoao==1`（前面异常）则直接 996 |
| 4 | 看载台空/满：3 个看点 `object_empty1` / `object_full`（0x84）；若 `grabs51` 有上次预识别结果则走 `object_empty100` 分支 |
| 5/50 | 把视觉 `Grab` 转实际坐标、`GetOneList(100)` 去重，存 `grabs50`；回约定零点 |
| 6/60 | 逐颗精定位 `single_yarn`（0x84 vt=1），回挂点 |
| 7 | **上纱**：算 `grab_point`（`clamp_T1`，z 固定 122）+ 挂钩过渡点 `gua_long` / 挂点 `gua_short`（`clamp_T2` 按 `buffList[0]` 是否为 34/35 切换）→ `grab1`（26~31 型号走 `grab1_ts`）；把点位缓存进 `vector1000/1001/1002` |
| 71/72 | 走"载台已有预识别纱锭"的快捷路径，避免重新拍全局 |
| 998/999 | `return True, a, sorted(hookList), len(grabs)-len(hookList)` |

- 返回值第 2 项是挂钩列表（RCS 的 `countList`），第 3 项是载台剩余数，对应 [robot.py#L164-L206](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/robot.py#L164-L206)。

## 3. `Yarn_platform` — XX 下纱：挂钩 → 载台
[L1286-L1523](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/ActionSingle.py#L1286-L1523)

| 状态 | 动作 |
|---|---|
| 0 | 初始化 + `Sdatabase` |
| 1/2 | 看载台空位 2 个看点（`object_empty`，0x86）→ 算空位实际坐标，`GetOneList(100)` |
| 3 | 识别二维码 `QR_code`（0x87） |
| 100 | 读大圆机信息 → `getHookNumber` → 把**上+下**挂钩合并成 `bottomHooks`，两两配对算 `v/w`，生成抓纱精定位点（偏移 `[0,-50,580]`） |
| 4 | 到精定位点，`single_yarn2`（0x85）确认纱锭 |
| 5 | **抓放**：`get_point` 偏移 `clamp_T1+[250,0,0]`（过渡）和 `clamp_T1`（抓取）；载台目标位 `locations[number_4]` 按象限定 `put_euler` → `discharge1` |
| 7 | 判断是否还有下一颗，有 → 回 5（`single_yarn1`），没有 → 999 |
| 999 | `return True, a, sorted(hookList), len(hookList2), number_4` |

- 注意：状态 6 实际不可达；状态 7 的 `len(vector_put)` 里 `vector_put` 是 3 元素坐标数组（在状态 5 里赋值），`len()` 恒为 3，等于把循环上限写死了 3 颗，钩子数超过 3 时会提前结束——这是个隐患。

## 4. `platform_tray` — HSST 回收纱筒：载台 → 托盘
[L1525-L1688](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/ActionSingle.py#L1525-L1688)

| 状态 | 动作 |
|---|---|
| 0 | 初始化 + `Sdatabase`（`locations` 先装的是载台空位布局） |
| 1/2 | 看载台上的**满纱锭** 2 个看点（`object_full`，0x84）→ 转实际抓取点，`GetOneList(100)` |
| 3 | 看载台空位 `object_empty3`（0x86），把 8 个固定视觉占位点写入 `location_vis_1` |
| 4 | 8 个占位点 → `GetRealPoint` → 按象限定 `put_euler` → `GetThePinchPoint(clamp_T1)`，追加到 `locations/put_euler` |
| 5 | 取 `grabs[0]` 做二次精定位 `single_yarn4`（0x84 vt=1）；没料了 → 8 |
| 6 | **抓放**：`get_point`（`clamp_T1`，z+36）+ `put_point` → `grab3`；从 `grabs/locations` 各删一个，回 5 |
| 8 | 空载台兜底：`single_yarn4_1` 看一眼就走（0x84，相机高度 530） |
| 9999 | `return a`（**只有坐标**，没有数量/挂钩列表） |

- 因为返回值和其他三个不一致，[robot.py#L299-L312](file:///c:/Users/PC/Desktop/fabric3.23b%20-%20副本/src(26.11.18%202%23)/src/robot.py#L299-L312) 里直接把 `project['task']['count']` 原样回传。
- 状态 7 用到了未定义的 `sc2`，是永远不会走到的死代码。

## 共同点小结

1. **每次"看"都伴随一次"动"**：视觉指令（`links_visulIdent`）和运动指令（`links_action4/8/15/16`）一起压进 `self.links`，状态机只是等队列清空。
2. **视觉功能码分工**：`0x84` 全局/单个纱锭、`0x85` 纱筒、`0x86` 放置空位、`0x87` 二维码、`0x83` 上下挂钩。
3. **所有重点错靠 `number_5 / number_5_1 / number_5_2` 三个计数器做 3 次重试**，用完后要么硬编码兜底（`platform_Yarn`），要么 `return False, a, errorCode`（`platform_Yarn` 开头两处），要么静默结束（`Yarn_platform`）。
4. **失败出口不统一**：`platform_Yarn` 返回 3 元组、`Yarn_platform` 返回 5 元组、`platform_tray` 返回 1 元组、`tray_platform` 返回 3 元组。如果要加"缺料/异常上报 RCS"，这就是必须先统一的地方。

需要我把某个状态（比如 `platform_Yarn` 的 7 号上纱、或 `Yarn_platform` 的挂钩匹配）再往下拆到 `grab1/discharge1` 的指令级吗？

---

