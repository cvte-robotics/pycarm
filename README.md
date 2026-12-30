# pycarm

Python interface for cvte arm.

本包提供三层接口：

- **`Carm`** — 底层 WebSocket 内核（`carm_kernel.py`），基于属性和简单回调的轻量级接口。
- **`CArmSingleCol`** — 单臂包装类（`carm.py`），方法签名与返回值与 C++ `CArmSingleCol`（`carm_cobot.h`）完全对齐。
- **`CArmDualBot`** — 双臂包装类（`carm.py`），组合两个 `CArmSingleCol`，方法签名与 C++ `CArmDualBot`（`carm_dual.h`）完全对齐。
- **`CArmBust`** — 上半身包装类（`carm.py`），组合左右臂与腰部，对齐 C++ `CArmBust`（`carm_bust.h`）。

# Install

```
pip install carm
```

# Usage

## 快速开始 — CArmSingleCol（对齐 C++ 单臂接口）

```python
from carm import CArmSingleCol

arm = CArmSingleCol("10.42.0.101")
arm.connect()
arm.set_ready()

# 命令类方法返回 int：1 成功，<1 失败
ret = arm.move_joint([0, 0, 0, 0, 0, 0], is_sync=True)
if ret == 1:
    print("运动完成")

# 查询类方法直接返回数据
print("关节位置:", arm.get_joint_pos())
print("末端位姿:", arm.get_cart_pose())

arm.disconnect()
```

## 快速开始 — CArmDualBot（对齐 C++ 双臂接口）

```python
from carm import CArmDualBot

dual = CArmDualBot("10.42.0.101")
dual.connect()
dual.set_ready()

# 左臂运动
dual.move_left_joint([0, 0, 0, 0, 0, 0, 0])
# 右臂运动
dual.move_right_joint([0, 0, 0, 0, 0, 0, 0])

# 获取左右臂状态
print("左臂关节位置:", dual.get_left_joint_pos())
print("右臂关节位置:", dual.get_right_joint_pos())

dual.disconnect()
```

## 快速开始 — CArmBust（左右臂加腰部）

```python
from carm import CArmBust

bust = CArmBust("10.42.0.101")
bust.set_ready()

# 可单独控制每个单元
bust.set_waist_servo_enable(True)
bust.set_waist_control_mode(1)
# 按当前设备选择一条关节指令
# bust.move_waist_joint([0.35])           # 升降柱（D3_AC_C_LIFT），行程 0.35 m（示例范围 0～0.7 m）
# bust.move_waist_joint([0.0, 0.2])       # 双轴旋转腰部（D3_AC_C_BUST），单位 rad
# bust.move_waist_joint([0.35, 0.0, 0.2]) # 升降柱+双轴腰部（D3_AC_C_BUSTLIFT），单位 m, rad, rad

# 同步开始或停止左右臂、腰部的示教录制
bust.trajectory_teach(True, "upper_body_demo")

bust.disconnect()
```

# Version update to pypy

```
python3 -m build
python3 -m twine upload --repository pypi dist/*
```

# CARM Python SDK

本项目提供与 CARM 机械臂控制器通信的 Python 接口，基于 WebSocket 协议，封装了常用的控制命令和状态查询。

## 接口层级

| 类名              | 文件               | 对齐 C++ 头文件  | 说明                                                         |
| ----------------- | ------------------ | ---------------- | ------------------------------------------------------------ |
| `Carm`          | `carm_kernel.py` | —               | 底层 WebSocket 内核，供上层接口调用                          |
| `CArmSingleCol` | `carm.py`        | `carm_cobot.h` | 单臂包装类，方法签名与返回值约定与 C++ 完全对齐              |
| `CArmDualBot`   | `carm.py`        | `carm_dual.h`  | 双臂包装类，组合两个 `CArmSingleCol`，共享方法同时操作两臂 |
| `CArmBust`      | `carm.py`        | `carm_bust.h`  | 上半身包装类，组合左右臂与腰部 |

### 返回值约定

- **命令类方法**返回 `int`：`1` 表示成功，`<1` 表示失败（与 C++ 一致）。
- **查询类方法**返回对应数据类型（`list` / `float` / `dict` / `str` 等）。
- **输出参数**通过传入可变容器（`list` / `dict`）就地填充，匹配 C++ 引用语义。
- **状态回调**采用 C++ 的单回调语义：`register_joint_cbk(cbk)`、
  `register_pose_cbk(cbk)`、`register_plan_joint_cbk(cbk)`、
  `register_plan_pose_cbk(cbk)`、`register_external_force_cbk(cbk)`；对应
  `release_*_cbk()` 不接收参数。再次注册会替换此前的回调。
- **错误与完成回调**保留 `key` 参数，与 C++ 的
  `register_error_cbk(key, cbk)`、`register_completion_cbk(key, cbk)` 一致。

### CArmDualBot 命名规则

`CArmDualBot` 的单臂方法采用 `{verb}_{side}_{noun}` 命名，与 C++ 完全一致：

- 查询类：`get_left_joint_pos`、`get_right_cart_pose`、`get_left_gripper_state`
- 控制类：`move_left_joint`、`track_right_pose`、`set_left_gripper`
- 回调类：`register_left_joint_cbk`、`release_right_pose_cbk`
- 底层类：`low_left_pv_command`、`low_right_set_robot_mode`
- 运动学类：`inverse_kine_left`、`forward_kine_right_array`
- 示教类：`trajectory_teach_left`、`trajectory_recorder_right`

共享方法（如 `connect`、`set_ready`、`set_speed_level`、`register_error_cbk` 等）同时操作两个臂，全部成功才返回 1。

### CArmBust 腰部接口

`CArmBust` 继承全部双臂接口，并新增腰部接口（旋转腰关节位置/速度单位为 rad、rad/s，直线腰关节为 m、m/s）：

- 独立控制：`set_waist_servo_enable`、`set_waist_control_mode`、`set_waist_collision_config`
- 关节状态：`get_waist_config`、`get_waist_status`、`get_waist_joint_pos/vel/tau`、`get_waist_plan_joint_pos/vel/tau`、`get_waist_joint_external_tau`
- 关节运动：`track_waist_joint`、`move_waist_joint`、`move_waist_joint_traj`
- 回调与示教：`register_waist_joint_cbk`、`register_waist_plan_joint_cbk`、`trajectory_teach_waist`、`trajectory_recorder_waist`；`trajectory_teach` 同步控制左臂、右臂和腰部
- 底层关节控制：`low_waist_pv_command`、`low_waist_mit_command`、`low_waist_pf_command`、`low_waist_current_command`、`low_waist_refresh`、`low_waist_set_robot_mode`、`low_waist_set_servo_enable`、`low_waist_reset`、`low_waist_get_servo_status`

腰部不提供工具号、末端执行器、夹爪/灵巧手、协议透传、笛卡尔位姿查询/外力，也不提供解析解的正逆运动学（腰部自由度少，逆解无意义）；但 `track_waist_pose`、`move_waist_flow_pose` 等迭代式任务空间计算是提供的。
`CArmBust.check_teach` 需要依次传入左臂、右臂和腰部三个轨迹列表；所有
`trajectory_teach*` 接口均要求显式传入轨迹名称。

`CArmBust` 覆盖了双臂的 `track_joint` / `track_pose`：在双臂参数基础上新增第三参数
`waist_targets`（腰部目标关节位置 / 位姿），一次调用同时跟随左臂、右臂和腰部。

### 兼容性

`from carm import Carm` 依然可用（兼容旧代码，不推荐）；同时导出 `CArmSingleCol`、`CArmDualBot` 和 `CArmBust`。

## 安装

### 依赖

- Python 3.6+
- websocket-client

### 安装方式

**bash**

```
pip install carm
```

或直接复制 `carm.py` 到您的项目目录，并安装依赖：

**bash**

```
pip install websocket-client
```

## API 参考

### 连接管理

#### `__init__(addr="10.42.0.101", arm_index=0)`

- 描述：初始化实例，自动连接指定 IP 的控制器。
- 参数：
  - `addr` (str): 控制器 IP 地址。
  - `arm_index` (int): 机械臂索引（0 表示第一个臂）。

#### `connect(addr=None, port=None, timeout=1)`

- 描述：连接到控制器。
- 参数：
  - `addr` (str, optional): 新 IP 地址。
  - `port` (int, optional): 新端口。
  - `timeout` (float): 超时秒数。
- 返回：`bool` 是否连接成功。

**python**

```
robot.connect(addr="192.168.1.100", timeout=2)
```

#### `disconnect()`

- 描述：断开连接。

#### `is_connected()`

- 描述：返回当前连接状态。
- 返回：`bool`

**python**

```
if robot.is_connected():
    print("Connected")
```

---

### 设备配置获取

#### `get_limits()`

- 描述：获取关节限位、最大速度、加速度等参数。
- 返回：字典，包含以下配置字段（可能依控制器的不同部分存在）：
  - `limit_lower` (list): 关节下限位 (rad)
  - `limit_upper` (list): 关节上限位 (rad)
  - `limit_vel` (list): 关节最大速度 (rad/s)
  - `limit_acc` (list): 关节最大加速度 (rad/s^2)
  - `limit_jerk` (list): 关节最大加加速度 (rad/s^3)

#### `get_eeff_config()`

- 描述：获取末端执行器配置。
- 返回：包含完整末端配置特性的字典，使用时请通过以下键名解析：
  - `eeff_dof` (int): 末端执行器自由度数量
  - `eeff_lower` (list): 末端下限位
  - `eeff_upper` (list): 末端上限位
  - `eeff_vel` (list): 末端最大速度
  - `eeff_tau` (list): 末端最大力矩
  - `motor_lower` (list): 末端电机下限位
  - `motor_upper` (list): 末端电机上限位
  - `motor_vel` (list): 末端电机最大速度
  - `motor_tau` (list): 末端电机最大力矩

#### `get_eeff_mos_temperature()`

- 描述：获取末端执行器 MOS 温度。
- 返回：`list[float]`，温度（单位℃）。

#### `get_eeff_motor_temperature()`

- 描述：获取末端执行器电机温度。
- 返回：`list[float]`，温度（单位℃）。

#### `get_drag_param()`

- 描述：获取各关节拖动转矩常数（拖动模式下的转矩缩放系数）。
- 返回：`list[float]`，长度 = 自由度，各关节拖动转矩常数，取值范围 `[0, 2]`。

#### `get_fric_factor_param()`

- 描述：获取各关节摩擦力补偿系数。
- 返回：`list[float]`，长度 = 自由度，各关节摩擦力系数，取值范围 `[0, 2]`。

双臂（`CArmDualBot` / `CArmBust`）使用 `get_left_drag_param()` / `get_right_drag_param()` 与
`get_left_fric_factor_param()` / `get_right_fric_factor_param()` 分别获取左右臂对应参数。
使用 `set_left_drag_params(torque_factor, friction_compensation_factor)` /
`set_right_drag_params(torque_factor, friction_compensation_factor)` 分别设置左右臂拖动参数。

---

### 状态属性（只读）

所有属性均从最新状态帧中提取，请确保已收到至少一次状态更新。

#### 机械臂基础状态

- `arm_name`: 机械臂名称（字符串）
- `arm_dof`: 机械臂自由度（整数）
- `servo_status`: 伺服状态（1: 使能，0: 失能）
- `controller_state`: 控制器运行状态（-1-error, 0-standby, 1-running, 2-dragging）
- `fsm_mode`: 控制器模式（如 ERROR = -1, IDLE, POSITION, MIT, CURRENT, PF, TELEOPERATION）
- `speed_percentage`: 获取当前设定运行速度标幺值
- `on_debug_mode`: 是否在仿真状态（布尔值）

#### `version`

- 返回：控制器软件版本（字符串）。

**python**

```
print("Version:", robot.version)
```

#### `joint_pos` / `joint_vel` / `joint_tau`

- 返回：实际关节位置（弧度）、速度、力矩（列表，长度 = 自由度）。

**python**

```
print("Joint positions:", robot.joint_pos)
```

#### `plan_joint_pos` / `plan_joint_vel` / `plan_joint_tau`

- 返回：规划关节位置、速度、力矩。

#### `cart_pose`

- 返回：实际法兰位姿，格式 `[x, y, z, qw, qx, qy, qz]`。

#### `plan_cart_pose`

- 返回：规划法兰位姿。

#### `joint_external_tau` / `cart_external_force`

- 返回：关节外力矩、笛卡尔外力（6 维）。

#### 末端执行器属性

- `end_effector_state`: 状态（-1 未连接/无，0 未使能，1 正常）
- `end_effector_type`: 末端执行器类型
- `end_effector_name`: 末端执行器名称
- `end_effector_dof`: 末端执行器自由度
- `end_effector_pos` / `vel` / `tau`: 实际位置/速度/力矩（列表）
- `plan_end_effector_pos` / `vel` / `tau`: 规划值
- `end_effector_motor_pos` / `vel` / `tau`: 实际电机位置/速度/力矩（列表）
- `plan_end_effector_motor_pos` / `vel` / `tau`: 规划电机位置/速度/力矩（列表）
- `end_effector_mos_temperature` / `end_effector_motor_temperature`: 末端执行器 MOS 温度/电机温度（列表，单位℃）
- `gripper_state`: 夹爪状态（简化，-1/0/1）
- `gripper_pos` / `tau`: 夹爪位置和力矩（单值）
- `plan_gripper_pos` / `tau`: 规划夹爪值
- `hand_state`: 灵巧手状态
- `hand_pos` / `vel` / `tau`: 灵巧手实际位置/速度/力矩（列表）
- `plan_hand_pos` / `vel` / `tau`: 规划灵巧手值

**python**

```
print("Gripper position:", robot.gripper_pos)
```

#### `tool_index`

- 返回：当前工具号。

**python**

```
print("Current tool:", robot.tool_index)
```

---

### 控制命令

> **注：** 大部分运动控制和配置指令在执行成功且被服务端接收时，默认返回布尔值 `True`，因异常或拒绝时返回 `False`。

#### `set_ready(timeout_ms=3000)`

- 描述：将机械臂置为就绪状态（清除错误、伺服上使能、切换到位置模式）。
- 参数：
  - `timeout_ms` (int): 超时毫秒。
- 返回：`bool` 是否成功。

**python**

```
if robot.set_ready():
    print("Robot is ready")
```

#### `set_servo_enable(enable=True)`

- 描述：设置伺服使能。
- 参数：
  - `enable` (bool): True 上使能，False 下使能。

#### `set_control_mode(mode=1)`

- 描述：设置控制模式。
- 参数：
  - `mode` (int): 0-IDLE, 1-点位, 2-MIT, 3-拖动, 4-力位混合。

**python**

```
robot.set_control_mode(3)  # 进入拖动模式
```

#### `set_passthrough_data(mode, can_id, data)`

- 描述：设置透传数据（仅单臂 `Carm` / `CArmSingleCol` 可用，直接经由控制器 CAN 总线透传）。
- 限制：`CArmDualBot`（D3 人形双臂）底层通信总线为 EtherCAT，不支持该 CAN 透传接口，
  已屏蔽、不对外暴露；双臂场景请改用 `set_left_ecat_passthrough_data` /
  `set_right_ecat_passthrough_data`（见下文 `set_ecat_passthrough_data`）。
- 参数：
  - `mode` (int): 模式，0-仅发送，1-仅接收，2-发送并接收。
  - `can_id` (list[int]): 单元素列表，元素为 CAN ID。对齐 C++ `uint32_t&`：
    接收模式（`mode=1/2`）成功后就地回写响应 CAN ID 到 `can_id[0]`。
  - `data` (list/str): 透传数据（字节列表或十六进制字符串等，需底层支持）。
- 返回：`CArmSingleCol` 返回 `1/-1`，接收成功时原地更新 `can_id`（列表形式）和
  `data`；底层 `Carm` 返回 `(success, can_id, bytes_data)` 三元组。

**python**

```python
can_id = [0x01]  # 单元素 list，元素是 int
data = [0x0A, 0x0B]
ret = robot.set_passthrough_data(mode=1, can_id=can_id, data=data)
print(ret, can_id[0], data)  # 接收成功时 can_id[0] 被响应 CAN ID 覆盖
```

#### `set_ecat_passthrough_data(mode, frame, timeout_ms=100)`

- 描述：通过 EtherCAT 透传板发送或接收完整 CAN/CAN FD 帧。
- 参数：
  - `mode` (int): `0` 发送，`1` 接收，`2` 发送并等待响应。
  - `frame` (dict): 帧数据。`can_id` 为 CAN ID，`flags` 为帧标志，
    `can_fd` 区分 CAN/CAN FD，`data` 支持字节列表或十六进制字符串。
  - `timeout_ms` (int): `mode=2` 的底层响应超时，范围 `1..5000ms`。
- 返回：成功时传入的 `frame` 会被响应帧原地更新。返回码含义如下：
  - `1`：成功。
  - `-1`：SDK 通信失败，例如断连或同步请求超时。
  - `-2`：后端拒绝请求或底层透传操作失败；后端错误信息会写入日志。
  - `-3`：后端响应格式异常。
  - `-4`：Python 参数无法序列化为 JSON 或字节数据。
- 限制：CAN 数据最长 8 字节，CAN FD 数据最长 64 字节。`CArmDualBot` 使用
  `set_left_ecat_passthrough_data` 和 `set_right_ecat_passthrough_data` 分别向
  左右手对应的 EtherCAT CAN 通道下发数据。
- 参数业务规则由后端统一校验，SDK 负责参数序列化、同步通信和响应完整性检查。

帧标志：

- `ECAT_CAN_FLAG_EXTENDED`：扩展帧。
- `ECAT_CAN_FLAG_REMOTE`：远程帧，仅 CAN。
- `ECAT_CAN_FLAG_FD`：CAN FD 类型提示（也可使用 `can_fd=True`）。
- `ECAT_CAN_FLAG_BRS`：波特率切换，仅 CAN FD。
- `ECAT_CAN_FLAG_ESI`：错误状态指示，仅 CAN FD。

```python
from carm import CArmSingleCol, ECAT_CAN_FLAG_BRS

robot = CArmSingleCol("10.42.0.101")
frame = {
    "can_id": 0x123,
    "flags": ECAT_CAN_FLAG_BRS,
    "can_fd": True,
    "data": [0x01, 0x02, 0x03, 0x04],
}

ret = robot.set_ecat_passthrough_data(2, frame, timeout_ms=500)
if ret == 1:
    print(frame)
```

人形双臂需要明确指定左手或右手：

```python
from carm import CArmDualBot

robot = CArmDualBot("10.42.0.101")
left_ret = robot.set_left_ecat_passthrough_data(0, frame.copy())
right_ret = robot.set_right_ecat_passthrough_data(0, frame.copy())
```

#### `set_ecat_raw_passthrough_data(mode, data=None, timeout_ms=100)`

- 描述：通过 EtherCAT 透传板发送或接收原始字节数据。
- 参数：
  - `mode` (int): `0` 发送，`1` 接收，`2` 发送并等待响应。
  - `data` (list/str): 原始字节列表或十六进制字符串；`mode=0/2` 必填。
  - `timeout_ms` (int): `mode=2` 的底层响应超时，范围 `1..5000ms`。
- 返回：成功时传入的 `data` 列表会被响应数据原地更新。返回码含义如下：
  - `1`：成功。
  - `-1`：SDK 通信失败，例如断连或同步请求超时。
  - `-2`：后端拒绝请求或底层透传操作失败；后端错误信息会写入日志。
  - `-3`：后端响应格式异常。
  - `-4`：Python 参数无法序列化为 JSON 或字节数据。
- 限制：仅 `CArmDualBot` / `CArmBust` 使用 `set_left_ecat_raw_passthrough_data` 和
  `set_right_ecat_raw_passthrough_data` 分别向左右手对应的 EtherCAT 通道下发数据。
- 参数业务规则由后端统一校验，SDK 负责参数序列化、同步通信和响应完整性检查，响应由客户自行校验。

```python
from carm import CArmDualBot

robot = CArmDualBot("10.42.0.101")
data = [0x01, 0x02, 0x03, 0x04]

left_ret = robot.set_left_ecat_raw_passthrough_data(2, data, timeout_ms=500)
if left_ret == 1:
    print(data)  # data 已更新为响应字节
right_ret = robot.set_right_ecat_raw_passthrough_data(2, data, timeout_ms=500)
```

#### `set_end_effector(dof, pos, vel, tau, control_motor=False)`

- 描述：设置末端执行器（夹爪/灵巧手）的目标位置、速度、力矩。
- 参数：
  - `dof` (int): 自由度。
  - `pos` (float/list): 位置值或列表。
  - `vel` (float/list): 速度值或列表。
  - `tau` (float/list): 力矩值或列表。
  - `control_motor` (bool, optional): 默认为 `False`，按末端执行器坐标及
    `eeff_*` 限制控制；设为 `True` 时直接控制电机及 `motor_*` 限制控制。
- 说明：输入自动对齐到指定自由度，不足补零，超出截断。

**python**

```
# 单自由度夹爪
robot.set_end_effector(1, pos=0.02, vel=0.0, tau=5.0)
# 需要直接控制电机时传入 control_motor=True，此时按 motor_* 限制钳位
robot.set_end_effector(1, pos=-1.0, vel=0.0, tau=5.0, control_motor=True)
```

#### `set_gripper(pos, tau=10)`

- 描述：简化的夹爪控制（单自由度）。
- 参数：
  - `pos` (float): 夹爪间隔（米），范围 0~0.08。
  - `tau` (float): 夹持力矩（N·m），范围 0~100。

**python**

```
robot.set_gripper(0.03, tau=8)
```

#### `set_hand(pos, tau, vel)`

- 描述：设置灵巧手位置、力矩和速度。
- 参数：
  - `pos` (float/list): 灵巧手位置或列表。
  - `tau` (float/list): 灵巧手力矩或列表。
  - `vel` (float/list): 灵巧手速度或列表。
- 说明：输入自动对齐到指定自由度，不足补零，超出截断。

**python**

```python
# 设置 3 个自由度的灵巧手
robot.set_hand([0.1, 0.2, 0.3], tau=[5.0, 5.0, 5.0], vel=[0.1, 0.1, 0.1])
```

#### `set_tool_index(index)`

- 描述：切换当前工具号。
- 参数：
  - `index` (int): 工具索引。

**python**

```
robot.set_tool_index(1)
```

#### `get_tool_coordinate(tool)`

- 描述：获取指定工具坐标系（工具末端相对法兰的位姿）。
- 参数：
  - `tool` (int): 工具号。
- 返回：工具的笛卡尔坐标 `[x, y, z, qx, qy, qz, qw]` 列表，失败或异常返回空列表 `[]`。

#### `tool_mark_zero()`

- 描述：将当前工具关节位置标定为对外零位，并把新的运动学参数（`bias_distance`、`pos_upper`）持久化到工具配置。
- 说明：运动任务执行期间无法标定；标定失败（如新的位置上限不合法）时返回失败。
- 返回：`bool`，是否标定成功；运动任务执行期间或标定失败时返回 `False`。
- 双臂：`left_tool_mark_zero()` / `right_tool_mark_zero()`。

**python**

```python
ok = robot.tool_mark_zero()
```

#### `set_collision_config(flag=True, level=0)`

- 描述：配置碰撞检测。
- 参数：
  - `flag` (bool): 是否开启。
  - `level` (int): 灵敏度等级 0~2（0 最灵敏）。

**python**

```
robot.set_collision_config(True, level=1)
```

#### `stop(type=0)`

- 描述：通用停止。
- 参数：
  - `type` (int): 0-暂停, 1-停止, 2-禁用, 3-紧急停止。

**python**

```
robot.stop(1)  # 停止
```

#### `stop_task(at_once=False)`

- 描述：停止当前任务。
- 参数：
  - `at_once` (bool): 是否立即停止（否则完成当前段后停止）。

#### `recover()`

- 描述：退出暂停/急停状态。

#### `clean_carm_error()`

- 描述：清除控制器错误。

#### `set_speed_level(level=5.0, response_level=20)`

- 描述：设置速度等级。
- 参数：
  - `level` (float): 0~10，对应 0%~100%。
  - `response_level` (int): 过渡周期数（1~10000）。

**python**

```
robot.set_speed_level(3.0, response_level=10)
```

#### `get_arm_angle()`

- 描述：获取当前实际臂型角角度（仅拟人臂 7 自由度运动学支持）。
- 说明：`arm_angle` 为当前关节位置解算出的臂型角；其他运动学或当前关节状态未就绪时控制器返回 `Task_Reject`。
- 返回：`(bool, float)`，是否成功，以及当前实际臂型角，单位弧度（rad）。
- 高层 `CArmSingleCol` 对齐 C++：返回 `int`（`1` 成功 / `-1` 失败），结果通过
  `out_arm_angle` 单元素列表就地填充。
- 双臂：`get_left_arm_angle(out_arm_angle)` / `get_right_arm_angle(out_arm_angle)`。

**python**

```python
# 内核 Carm
ok, arm_angle = robot.get_arm_angle()

# 高层 CArmSingleCol（对齐 C++ 输出参数）
angle = []
if robot.get_arm_angle(angle) == 1:
    print(angle[0])
```

#### `set_motion_params(kp=None, kd=None)`

- 描述：设置 MIT 模式运动参数，需在非运动状态下设置。
- 参数：
  - `kp` (list, optional): 各关节刚度系数，长度 = 自由度；省略或空列表表示不修改该项。
  - `kd` (list, optional): 各关节阻尼系数，长度 = 自由度；省略或空列表表示不修改该项。
- 返回：`(bool, list, list)`，是否成功，以及设置完成后控制器当前生效的 Kp/Kd。
- 双臂：`set_left_motion_params()` / `set_right_motion_params()`（同名输出参数通过引用/容器就地填充）。

**python**

```python
ok, kp, kd = robot.set_motion_params([100] * 6, [10] * 6)
```

#### `get_motion_params()`

- 描述：获取 MIT 模式运动参数。
- 返回：`(bool, list, list)`，是否成功，以及控制器当前生效的 Kp/Kd。
- 双臂：`get_left_motion_params()` / `get_right_motion_params()`。

**python**

```python
ok, kp, kd = robot.get_motion_params()
```

---

### 运动接口

#### `track_joint(pos, end_effector=None)`

- 描述：关节空间轨迹跟踪（周期性发送目标关节位置）。
- 参数：
  - `pos` (list): 目标关节位置。
  - `end_effector` (float, optional): 夹爪目标位置（0~0.08）。

**python**

```
robot.track_joint([0.1, -0.2, 0.3, 0, 0, 0], end_effector=0.02)
```

#### `track_pose(pos, end_effector=None)`

- 描述：笛卡尔空间轨迹跟踪（周期性发送目标位姿）。

**python**

```
target_pose = [0.5, 0.0, 0.3, 0.707, 0.0, 0.707, 0.0]
robot.track_pose(target_pose, end_effector=0.02)
```

#### `move_joint(pos, speed: float=100.0, desire_time=-1, is_sync=True, tool=0)`

- 描述：关节空间点到点运动（TASK_MOVJ）。
- 参数：
  - `pos` (list): 目标关节位置。
  - `speed` (float): 速度百分比（0~100），默认 100。
  - `desire_time` (float): 期望运动时间（-1 表示自动）。
  - `is_sync` (bool): 是否阻塞等待完成。
  - `tool` (int): 工具号。

**python**

```
res = robot.move_joint([0.2, -0.3, 0.4, 0, 0, 0], is_sync=True)
```

#### `move_pose(pos, speed: float=100.0, desire_time=-1, is_sync=True, tool=0)`

- 描述：笛卡尔空间点到点运动。

#### `move_line_pose(pos, speed: float=100.0, is_sync=True, tool=0)`

- 描述：笛卡尔直线运动（TASK_MOVL）。

**python**

```
robot.move_line_pose([0.6, 0.1, 0.3, 0.707, 0, 0.707, 0], is_sync=True)
```

#### `move_line_joint(pos, speed: float=100.0, is_sync=True, tool=0)`

- 描述：关节空间直线运动。

#### `move_flow_pose(target_pos, speed: float=100.0, line_gain_threshold=0.3, accuracy=0.0001, is_sync=True, tool=0)`

- 描述：笛卡尔雅可比迭代运动（TASK_FLOW）。
- 参数：
  - `target_pos` (list): 目标位姿。
  - `line_gain_threshold` (float): 直线命令可完成度阈值（缺省 0.3，低于该值时向直扑方向放松）。
  - `accuracy` (float): 收敛精度。

**python**

```
robot.move_flow_pose([0.6, 0.1, 0.3, 0.707, 0, 0.707, 0], accuracy=0.001)
```

#### `move_toppra(targets, speed: float=100.0, tool=0, is_joint_val=True, is_sync=True)`

- 描述：基于 TOPPRA 的多点轨迹运动。
- 参数：
  - `targets` (list): 目标轨迹点列表（也可传入单个目标点），可以为关节位置序列或笛卡尔位姿序列。
  - `speed` (float): 速度百分比。
  - `tool` (int): 工具号。
  - `is_joint_val` (bool): True 表示关节空间目标，False 表示笛卡尔空间目标。
  - `is_sync` (bool): 是否阻塞等待完成。

**python**

```
robot.move_toppra([[0.1, -0.2, 0.3, 0, 0, 0], [0.2, -0.3, 0.4, 0, 0, 0]], is_joint_val=True)
```

#### `move_joint_traj(target_traj, speed: float=100.0, gripper_pos=None, stamps=None, is_sync=True)`

- 描述：关节轨迹连续运动。`stamps` 为空时使用 TOPPRA 路径规划，有值时使用 PVT 模式。
- 参数：
  - `target_traj` (list): 目标关节位置轨迹列表。
  - `gripper_pos` (list, optional): 夹爪位置列表（仅 PVT 模式生效），与路点一一对应。
  - `stamps` (list, optional): 时间戳列表（秒），None 或空时使用 TOPPRA，有值时使用 PVT。
  - `is_sync` (bool): 是否阻塞等待完成。

#### `move_pose_traj(target_traj, speed: float=100.0, gripper_pos=None, stamps=None, is_sync=True)`

- 描述：位姿轨迹连续运动。`stamps` 为空时使用 TOPPRA 路径规划，有值时使用 PVT 模式。
- 参数：
  - `target_traj` (list): 目标笛卡尔位姿轨迹列表。
  - `gripper_pos` (list, optional): 夹爪位置列表（仅 PVT 模式生效）。
  - `stamps` (list, optional): 时间戳列表（秒），None 或空时使用 TOPPRA，有值时使用 PVT。
  - `is_sync` (bool): 是否阻塞等待完成。

#### `move_pvt(target_pos, gripper_pos=None, stamps=None, is_joint_val=True, is_sync=True)`

- 描述：PVT（位置-速度-时间）模式运动，无需加入起始点，直接给目标点。
- 参数：
  - `target_pos` (list): 规划路点列表，每个路点为关节角或位姿。
  - `gripper_pos` (list, optional): 夹爪位置列表，与路点一一对应，None 或空为不运动夹爪。
  - `stamps` (list): 时间戳列表（秒），与路点一一对应，必须递增且大于0。
  - `is_joint_val` (bool): True 表示关节空间目标，False 表示笛卡尔空间目标。
  - `is_sync` (bool): 是否同步等待任务完成。

**python**

```python
waypoints = [[0.1, -0.2, 0.3, 0, 0, 0], [0.2, -0.3, 0.4, 0, 0, 0]]
stamps = [2.0, 4.0]
robot.move_pvt(waypoints, stamps=stamps, is_joint_val=True)
```

---

### 示教接口

#### `trajectory_teach(off_on, name="")`

- 描述：开始/停止示教录制。
- 参数：
  - `off_on` (bool): True 开始，False 停止。
  - `name` (str): 轨迹名称。

**python**

```
robot.trajectory_teach(True)
# ... 移动机械臂 ...
robot.trajectory_teach(False, "my_traj_001")
```

#### `trajectory_recorder(name, is_sync=True)`

- 描述：复现指定名称的轨迹。

**python**

```
robot.trajectory_recorder("my_traj_001", is_sync=True)
```

#### `check_teach()`

- 描述：获取已录制的轨迹列表。
- 返回：列表。

**python**

```
traj_list = robot.check_teach()
print("Recorded trajectories:", traj_list)
```

---

### 运动学

#### `inverse_kine(cart_pose, ref_joints, tool=0, chained=False)`

- 描述：逆运动学求解。
- 参数：
  - `cart_pose` (list 或 list of lists): 目标位姿（单个或多个）。
  - `ref_joints` (list 或 list of lists): 参考关节角。链式求解时仅需第一个点的参考。
  - `tool` (int): 工具号。
  - `chained` (bool): 是否链式求解。为 `True` 时仅传入一个参考关节角，后续点以上一点求解结果作为参考；若中间某点逆解失败，则沿用最近一次成功求解的结果作为参考。
- 返回：成功时返回解析过的关节角结果（单个一维列表或二维列表）。失败或异常返回空列表 `[]`。

**python**

```python
joints = robot.inverse_kine([0.5, 0, 0.3, 0.707, 0, 0.707, 0], [0,0,0,0,0,0])
print("Inverse joints:", joints)
```

#### `forward_kine(joint_pos, tool=0)`

- 描述：正运动学求解。
- 参数：
  - `joint_pos` (list 或 list of lists): 关节角。
  - `tool` (int): 工具号。
- 返回：成功时返回解析过的位姿结果（单个一维列表或二维列表）。失败或异常返回空列表 `[]`。

**python**

```
pose = robot.forward_kine([0.1, -0.2, 0.3, 0, 0, 0])
print("Cartesian pose:", pose)
```

---

### 工具与诊断接口

#### `ping(date=None)`

- 描述：发送 ping 请求，用于测试通讯延时及带宽。
- 参数：
  - `date` (str, optional): 携带的数据载荷。
- 返回：`dict`，包含 `Unix_resp`（接收时间戳）和 `data`（载荷）。

#### `set_debug(flag=False)`

- 描述：设置控制器进入 debug 仿真模式，该模式下不连接机械臂。
- 参数：
  - `flag` (bool): True 开启仿真模式，False 关闭。
- 返回：`bool` 执行是否成功。

---

### 底层透传接口（Low-Level）

底层透传接口提供伺服级高速控制能力。以下签名以公开包装类 `CArmSingleCol`
为准：函数返回 `1` 表示成功，返回 `-1` 表示失败；标为“输出”的 `list` 或
`dict` 由函数就地写入。`CArmDualBot` 使用对应的 `low_left_*` / `low_right_*`
接口，`CArmBust` 的腰部使用 `low_waist_*` 接口（旋转腰关节位置/速度单位为 rad、rad/s，直线腰关节为 m、m/s）。

使用前需调用 `set_low_mode(True)` 进入底层模式。双臂及上半身类的
`set_low_mode` 保持单路下发。

#### `set_low_mode(flag=True)`

- 描述：设置底层透传模式。
- 参数：
  - `flag` (bool): True 开启，False 关闭。
- 返回：`int`，1 表示成功，-1 表示失败。

#### 直连遥操（仅 `Carm` 内核）

以下三个接口为关节直连遥操（directTeleoperation）的编排入口，仅在 `Carm`
内核提供（公开包装类 `CArmSingleCol` / `CArmDualBot` 未暴露）。实时关节数据
（UDP/内存转发）由控制器完成，SDK 只负责启停与状态查询；使用前需先进入 low_mode。

##### `direct_teleoperation_start(params)`

- 描述：直连遥操启动请求（action=start），返回成功仅表示控制器已接受，握手结果需轮询 status。
- 输入：`params` (dict)，须含 `session`（16–128 字符）、`role`（"master"/"slave"）、
  `peer_ip`、`peer_arm_index`、`local_port`、`peer_port`、`frequency_hz`、
  `timeout_ms`、`Kp`、`Kd`；`Kp`/`Kd` 长度=dof，从臂 `Kp` 必须 >0。
- 返回：`(success, status)`，`success` 为 bool，`status` 为 dict；失败时
  `status["error_msg"]` 给出原因。

##### `direct_teleoperation_stop(session)`

- 描述：直连遥操停止请求（action=stop）。
- 输入：`session` (str)，会话标识。
- 返回：`(success, status)`，含义同 start。

##### `direct_teleoperation_status(session)`

- 描述：查询直连遥操状态（action=status）。
- 输入：`session` (str)，会话标识。
- 返回：`(success, status)`，`status` 含 `phase`、`running`、`transport`、`udp_open`、
  `role`、`arm_index`、`frequency_hz`、`peer_phase`、`verified`、`control_replaced`、
  `tx_packets`、`rx_sequence`、`dropped_packets`、`last_rx_age_ms`、`error_msg`。

#### 底层控制指令

以下控制指令均通过输出参数 `data` 写入本次返回的底层硬件状态。

##### `low_pv_command(pos, vel, data, is_clamp=True)`

- 描述：发送底层位置速度(PV)控制指令。
- 输入：`pos` 为目标关节位置，单位 rad 或 m；`vel` 为目标关节速度，单位
  rad/s 或 m/s。两个数组长度均为 dof。
- `is_clamp` 默认 `True`，对位置和速度限幅；`False` 时原样下发，仍校验维度和非法数值。
- 输出：`data` (dict)，本次返回的底层硬件状态。
- 返回：`int`，1 表示成功，-1 表示失败。

##### `low_mit_command(pos, vel, tau, kp, kd, data, m_force=0.0, c_force=0.0, g_force=0.0, fric_force=0.0, is_clamp=True)`

- 描述：发送底层 MIT 综合控制指令。
- 输入：`pos`、`vel`、`tau`、`kp`、`kd` 均为长度=dof的列表，单位分别为
  rad或m、rad/s或m/s、N·m或N、N·m/rad或N/m、N·m·s/rad或N·s/m。
- `is_clamp` 控制位置和速度限幅，默认 `True`；不影响前馈力矩、增益或补偿系数。
- 输出：`data` (dict)，本次返回的底层硬件状态。
- 返回：`int`，1 表示成功，-1 表示失败。

##### `low_pf_command(pos, vel, tau, data, m_force=0.0, c_force=0.0, g_force=0.0, fric_force=0.0, is_clamp=True)`

- 描述：发送底层位置力矩(PF)混合控制指令。
- 输入：`pos`、`vel`、`tau` 的单位分别为 rad或m、rad/s或m/s、N·m或N，长度=dof。
- `is_clamp` 控制位置和速度限幅，默认 `True`；不影响前馈力矩或补偿系数。
- 输出：`data` (dict)，本次返回的底层硬件状态。
- 返回：`int`，1 表示成功，-1 表示失败。

##### `low_current_command(tau, data)`

- 描述：发送底层力矩(Current)指令。
- 输入：`tau` 为目标关节力矩/力，单位 N·m 或 N，长度=dof。
- 输出：`data` (dict)，本次返回的底层硬件状态。
- 返回：`int`，1 表示成功，-1 表示失败。

##### `low_refresh(data)`

- 描述：主动刷新并获取底层硬件数据（无需下发控制指令）。
- 输出：`data` (dict)，最新底层硬件状态。
- 返回：`int`，1 表示成功，-1 表示失败。

##### `low_set_end_effector_ctr(pos, vel, tau, data)`

- 描述：底层末端执行器控制指令，固定直接控制电机发送，并使用 `motor_*`
  限制钳位位置、速度和力矩。
- 输入：`pos`、`vel`、`tau` 分别为电机目标位置、速度和力矩/力，单位为
  rad或m、rad/s或m/s、N·m或N。
- 输出：`data` (dict)，本次返回的底层硬件状态。
- 返回：`int`，1 表示成功，-1 表示失败。

#### 底层配置指令

##### `low_set_safety_params(updates, current)`

- 描述：使用一个字典设置底层安全参数，仅允许在 Low Mode 下调用。字典支持部分更新且至少包含一项。
- 输入：`updates` (dict)，支持 `low_watchdog_timeout`（ms）、
  `low_pos_gap_limit`（rad或m）、`low_vel_gap_limit`（rad/s或m/s）、
  `low_tau_limit`（N·m或N），只需传入本次需要更新的字段。
- 输出：`current` (dict)，成功时包含四项完整的当前安全参数。
- 校验：watchdog 必须为有限正数；三个数组长度必须等于目标臂 dof，元素必须为有限非负数。
- 返回：`int`，1 表示成功，-1 表示失败。

##### `low_set_robot_mode(mode)`

- 描述：设置机器人底层运行模式。
- 输入：`mode` 为模式枚举值：0-IDLE、1-PV、2-MIT、3-CURRENT、4-PF，无单位。
- 返回：`int`，1 表示成功，-1 表示失败。

##### `low_set_end_effector_mode(mode)`

- 描述：设置末端执行器底层运行模式。
- 输入：`mode` 为末端执行器定义的模式枚举值，无单位。
- 返回：`int`，1 表示成功，-1 表示失败。

##### `low_set_servo_enable(status)`

- 描述：控制底层伺服上/下使能。
- 输入：`status` (bool)，True 上使能，False 下使能，无单位。
- 返回：`int`，1 表示成功，-1 表示失败。

##### `low_reset(cnt=5)`

- 描述：进行底层错误复位操作。
- 输入：`cnt` (int)，最大尝试次数，单位次。
- 返回：`int`，1 表示成功，-1 表示失败。

#### 底层状态查询

##### `low_get_servo_status(status)`

- 描述：主动获取底层伺服级状态。
- 输出：`status` (dict)，包含控制参数、连接/使能状态、温度（°C）、母线电压（V）、
  模式和错误信息等字段。
- 返回：`int`，1 表示成功，-1 表示失败。

##### `low_get_inverse_kine(pose, refer_pos, jnt_value, tool=-1)`

- 描述：执行底层逆运动学闭式求解。
- 输入：`pose=[x,y,z,qx,qy,qz,qw]`，位置单位m、四元数无单位；`refer_pos`
  为参考关节位置，单位rad或m；`tool` 为工具编号，-1表示当前工具。
- 输出：`jnt_value` (list)，求解得到的关节位置，单位rad或m。
- 返回：`int`，1 表示成功，-1 表示失败。

##### `low_get_forward_kine(joint_pos, quat_pose, tool=-1)`

- 描述：执行底层正运动学计算。
- 输入：`joint_pos` 为关节位置，单位rad或m；`tool` 为工具编号，-1表示当前工具。
- 输出：`quat_pose=[x,y,z,qx,qy,qz,qw]`，位置单位m、四元数无单位。
- 返回：`int`，1 表示成功，-1 表示失败。

##### `low_get_dynamics(joint_pos, joint_vel, joint_acc, tool, m_force, c_force, g_force, fric_force, is_clamp=True)`

- 描述：计算惯性矩阵(M)、科里奥利力(C)、重力(G)及摩擦力分量。
- 输入：`joint_pos`、`joint_vel`、`joint_acc` 单位依次为rad或m、rad/s或m/s、
  rad/s²或m/s²。
- `is_clamp` 仅控制关节位置限幅，默认 `True`
- 输出：`tool` 为单元素工具编号列表；`m_force`、`c_force`、`g_force` 和
  `fric_force` 分别为惯性、科里奥利/离心、重力及关节摩擦力分量，单位N·m或N。
- 返回：`int`，1 表示成功，-1 表示失败。

##### `low_get_jacobian(joint_pos, tool, mat)`

- 描述：获取底层雅可比矩阵。
- 输入：`joint_pos` 为关节位置，单位rad或m。
- 输出：`tool` 为单元素工具编号列表；`mat` 直接写入二维矩阵
  `list[list[float]]`，行数为 `len(mat)`，列数为 `len(mat[0])`。
- 返回：`int`，1 表示成功，-1 表示失败。

##### `low_get_nullspace(joint_pos, tolerance, tool, mat)`

- 描述：获取底层零空间矩阵。
- 输入：`joint_pos` 为关节位置，单位rad或m；`tolerance` 为奇异值判定公差，无单位。
- 输出：`tool` 为单元素工具编号列表；`mat` 直接写入无单位二维矩阵
  `list[list[float]]`，行数为 `len(mat)`，列数为 `len(mat[0])`。
- 返回：`int`，1 表示成功，-1 表示失败。

#### 底层状态属性（@property）

以下属性属于底层 `Carm` 类。调用 `Carm.low_refresh()` 或执行底层控制指令刷新状态后，
可通过这些属性直接读取最新底层状态；公开包装类 `CArmSingleCol.low_refresh(data)` 则通过
输出参数 `data` 返回同一帧数据。

**臂状态（来自 RobotStatus）：**

- `low_error_code` / `low_error_msg`: 错误码和信息
- `low_arm_connected` / `low_arm_enable`: 连接和使能状态
- `low_arm_status` / `low_arm_mode`: 臂状态和模式

**关节状态（来自 RobotState）：**

- `low_joint_cmd_pos` / `low_joint_cmd_vel` / `low_joint_cmd_tau`: 指令值
- `low_joint_pos` / `low_joint_vel` / `low_joint_tau`: 实际值

**夹爪状态（来自 gripperStatus / gripperState）：**

- `low_gripper_connected` / `low_gripper_enable` / `low_gripper_err_code` / `low_gripper_mode`
- `low_gripper_cmd_pos` / `low_gripper_cmd_vel` / `low_gripper_cmd_tau`
- `low_gripper_pos` / `low_gripper_vel` / `low_gripper_tau`

**python**

```python
from carm import Carm

robot = Carm("10.42.0.101")
robot.set_low_mode(True)

ok, _ = robot.low_refresh()
if ok:
    print("实际关节位置:", robot.low_joint_pos)
    print("实际关节速度:", robot.low_joint_vel)
    print("实际关节力矩:", robot.low_joint_tau)
    print("机械臂连接状态:", robot.low_arm_connected)
    print("机械臂使能状态:", robot.low_arm_enable)

robot.set_low_mode(False)
```

---

### 回调注册

#### `on_error(callback)`

- 描述：注册错误处理回调。
- 参数：
  - `callback`: 函数签名 `fn(error_info)`，其中 `error_info` 是包含错误详情的字典。

**python**

```
def my_error_handler(error_info):
    print(f"Error: {error_info}")

robot.on_error(my_error_handler)
```

#### `on_task_finish(callback)`

- 描述：注册任务完成回调。
- 参数：
  - `callback`: 函数签名 `fn(task_key)`。

**python**

```
def task_done(task_key):
    print(f"Task {task_key} finished")

robot.on_task_finish(task_done)
```

#### `on_update(callback)`

- 描述：注册状态更新回调。
- 参数：
  - `callback`: 函数签名 `fn(Unix_time)`，参数为当前状态更新的 Unix 时间戳（Unix_time_stamp，double类型）。

**python**

```python
def state_updated(timestamp):
    print(f"State updated at timestamp: {timestamp}")

robot.on_update(state_updated)
```

---

## 注意事项

- 所有请求都是同步阻塞的，除非 `is_sync=False` 的运动接口。
- 状态属性（如 `joint_pos`）需在连接并收到状态更新后才能使用。
- 底层透传接口（`low_*`）使用前需先调用 `set_low_mode(True)` 进入底层模式，使用完毕后调用 `set_low_mode(False)` 退出。
- 底层控制指令（`low_pv_command` 等）会自动对输入进行非法值检查、维度校验和限幅处理。

## 许可证

[MIT License](https://license/)
