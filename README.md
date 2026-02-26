# bi-teleop

双臂机器人混合控制系统，支持**自主执行**（VLA 模型）和**遥操作接管**两种工作模式的无缝切换。

## 系统概述

本系统实现了一个灵活的双臂机器人控制架构，允许操作者在 VLA（Vision-Language-Action）模型自主执行和人工遥操作之间动态切换。系统由三个主要部分组成：

- **从臂端（Slave）**：执行机器人，运行自主执行和遥操作接收模块
- **主臂端（Master）**：遥操作输入设备，发送操作者的动作指令
- **GPU 服务器**：运行 VLA 模型推理服务

## 系统架构

```mermaid
graph TB
    subgraph MasterSide[主臂端 Master Side]
        MasterArm[主臂机器人]
        MasterScript[bi_teleop_master.py]
    end

    subgraph SlaveSide[从臂端 Slave Side]
        SlaveArm[从臂机器人]
        SlaveScript[bi_teleop_slave.py]
        AsyncScript[socket2ros_async.py]
        RunningMode[/running_mode ROS Param]
    end

    subgraph GPUServer[GPU 服务器]
        VLAServer[x2robot_infer_takeover.py<br/>VLA Model Inference]
    end

    MasterArm -->|订阅位姿| MasterScript
    MasterScript <-->|TCP Socket<br/>遥操作协议| SlaveScript
    AsyncScript <-->|TCP Socket<br/>VLA 协议| VLAServer
    
    RunningMode -.->|mode=1| AsyncScript
    RunningMode -.->|mode=2| SlaveScript
    
    SlaveScript -->|发布位姿命令| SlaveArm
    AsyncScript -->|发布位姿命令| SlaveArm
    SlaveArm -->|订阅关节状态| SlaveScript
    SlaveArm -->|订阅关节+相机| AsyncScript
```

## 工作模式

系统通过 ROS 参数 `/running_mode` 控制工作模式：

### Mode 1：自主执行（Autonomous）
- `socket2ros_async.py` 激活，连接 GPU 服务器
- VLA 模型根据相机图像和机器人状态推理动作
- 从臂执行模型预测的动作序列
- 支持 Gradio 可视化界面（可选）

### Mode 2：遥操作接管（Teleoperation）
- `bi_teleop_slave.py` 激活，等待主臂连接
- 主臂发送操作者的位姿指令
- 从臂实时跟随主臂运动
- 接管时会先同步从臂到主臂当前位置（4秒过渡期）

## 组件说明

### 1. bi_teleop_master.py（主臂端）

**功能**：遥操作主端，采集主臂位姿并发送给从臂。

**主要参数**：
- `--server-host`：从臂 IP 地址（默认：192.168.110.83）
- `--server-port`：从臂端口（默认：8765）
- `--send-rate`：发送频率 Hz（默认：100.0）
- `--pose-left-topic`：左臂位姿话题（默认：/master1_pos_back）
- `--pose-right-topic`：右臂位姿话题（默认：/master2_pos_back）
- `--joint-cmd-left-topic`：左臂关节命令话题（默认：/master_joint_control）
- `--joint-cmd-right-topic`：右臂关节命令话题（默认：/master_joint_control2）
- `--joint-left-topic`：左臂关节状态话题（默认：/joint_control）
- `--joint-right-topic`：右臂关节状态话题（默认：/joint_control2）

**工作流程**：
1. 订阅主臂双臂位姿话题
2. 连接到从臂 TCP 服务器
3. 接收从臂的模式和关节状态消息
4. 当检测到接管模式时，先将主臂移动到从臂当前位置（插值 1.5 秒）
5. 以 100Hz 频率持续发送主臂位姿给从臂

### 2. bi_teleop_slave.py（从臂端 - 遥操作模式）

**功能**：遥操作从端，接收主臂位姿并控制从臂跟随。

**主要参数**：
- `--host`：监听地址（默认：0.0.0.0）
- `--port`：监听端口（默认：8765）
- `--left-pose-cmd-topic`：左臂位姿命令话题（默认：/follow_pos_cmd_1）
- `--right-pose-cmd-topic`：右臂位姿命令话题（默认：/follow_pos_cmd_2）
- `--left-joint-topic`：左臂关节状态话题（默认：/joint_information）
- `--right-joint-topic`：右臂关节状态话题（默认：/joint_information2）
- `--send-hz`：循环频率 Hz（默认：100.0）

**工作流程**：
1. 启动时设置 `/running_mode=0`
2. 监听 TCP 端口，等待主臂连接
3. 接收主臂的模式和位姿消息
4. 当 `/running_mode` 切换到 2 时：
   - 发送当前从臂关节状态给主臂
   - 清空位姿缓存，等待主臂发送新位姿
   - 4 秒后开始发布位姿命令控制从臂
5. 包含安全检查：若未收到有效位姿则跳过控制

### 3. socket2ros_async.py（从臂端 - 自主执行模式）

**功能**：VLA 自主执行客户端，与 GPU 服务器通信获取动作并执行。

**主要参数**：
- `--server-ip`：VLA 服务器 IP（默认：192.168.110.111）
- `--server-port`：VLA 服务器端口（默认：57770）
- `--enable-gradio`：启用 Gradio 可视化界面
- `--state-history-size`：历史状态帧数（默认：0）
- `--state-future-size`：未来状态帧数（默认：0）
- `--state-step`：状态采样步长（默认：1）
- `--actions-factor`：动作插值倍数（默认：3）
- `--mask-history-slave-states`：是否屏蔽历史状态

**工作流程**：
1. 当 `/running_mode=1` 时激活，连接 VLA 服务器
2. 以 60Hz 执行动作队列中的动作
3. 以 120Hz 检测队列长度，不足时请求新动作
4. 发送观测数据（机器人状态 + 三路相机图像）给服务器
5. 接收动作序列，插值后加入执行队列
6. 可选：启动 Gradio 界面实时可视化执行效果

### 4. x2robot_infer_takeover.py（GPU 服务器）

**功能**：VLA 模型推理服务器，接收观测并返回动作预测。

**主要参数**：
- `--policy-config`：策略配置名称（默认：throw_sm2m）
- `--policy-dir`：模型检查点目录
- `--policy-mode`：策略模式（s2s/s2m/sm2m/sm2sm，可自动检测）
- `--state-history-size`：历史状态帧数（从配置读取）
- `--state-future-size`：未来状态帧数（从配置读取）
- `--state-step`：状态采样步长（从配置读取）
- `--move-steps`：返回的动作步数（默认：15）
- `--latency-step`：延迟补偿步数（默认：等于 state_future_size）
- `--only-right-arm`：仅使用右臂

**工作流程**：
1. 加载 VLA 模型和归一化统计数据
2. 监听端口 57770，等待客户端连接
3. 接收机器人状态和三路相机图像
4. 使用 VLA 模型推理动作序列
5. 返回预测的双臂动作（move_steps 步）

## 通信协议

### 遥操作协议（Master ↔ Slave）

使用自定义二进制协议（定义在 `utils.py`），基于 TCP Socket。

**帧格式**：
```
[4字节长度][头部][负载]
```

**头部格式**（10字节）：
- version (1字节)：协议版本
- msg_type (1字节)：消息类型
- seq (4字节)：序列号
- timestamp_us (8字节)：微秒时间戳

**消息类型**：

1. **MSG_MODE (1)**：运行模式消息
   - 方向：Slave → Master
   - 负载：1字节运行模式（1=自主，2=接管）

2. **MSG_POSE (2)**：位姿命令消息
   - 方向：Master → Slave
   - 负载：14个浮点数（左臂7个 + 右臂7个）
   - 格式：[x, y, z, roll, pitch, yaw, gripper]

3. **MSG_JOINT (3)**：关节状态消息
   - 方向：Slave → Master
   - 负载：关节数量 + 左臂关节 + 右臂关节

### VLA 协议（Slave ↔ GPU Server）

使用 JSON + 二进制图像的混合协议。

**请求格式**（Slave → Server）：
1. JSON 字典（4字节长度 + UTF-8 数据）：
   ```json
   {
     "follow1_pos": [[x,y,z,r,p,y,g], ...],  // 左臂历史状态
     "follow2_pos": [[x,y,z,r,p,y,g], ...]   // 右臂历史状态
   }
   ```
2. 三张 JPEG 图像（每张：4字节长度 + 图像数据）

**响应格式**（Server → Slave）：
- JSON 字典（4字节长度 + UTF-8 数据）：
  ```json
  {
    "follow1_pos": [[x,y,z,r,p,y,g], ...],  // 左臂动作序列
    "follow2_pos": [[x,y,z,r,p,y,g], ...],  // 右臂动作序列
    "head_pos": [...],                       // 可选：头部动作
    "lift": [...],                           // 可选：升降动作
    "car_pose": [...]                        // 可选：底盘动作
  }
  ```

## 运行模式切换

### 模式切换逻辑

系统通过 `/running_mode` ROS 参数控制：

```mermaid
stateDiagram-v2
    [*] --> Mode0: 初始状态
    Mode0 --> Mode1: 启动自主执行
    Mode1 --> Mode2: 人工接管
    Mode2 --> Mode1: 恢复自主
    
    state Mode1 {
        [*] --> ConnectVLA
        ConnectVLA --> ExecuteActions
        ExecuteActions --> RequestActions
        RequestActions --> ExecuteActions
    }
    
    state Mode2 {
        [*] --> WaitMaster
        WaitMaster --> SyncPosition
        SyncPosition --> FollowMaster
    }
```

### 切换时序

**Mode 1 → Mode 2（进入接管）**：

1. Slave 端：
   - `socket2ros_async.py` 检测到模式变化，断开 VLA 连接
   - `bi_teleop_slave.py` 激活，发送 MSG_MODE 给 Master
   - 发送当前从臂关节状态（MSG_JOINT）
   - 清空位姿缓存，等待 Master 位姿

2. Master 端：
   - 收到 MSG_MODE，设置 `/master_mode=2`（关节控制模式）
   - 收到 MSG_JOINT，插值移动主臂到从臂位置（1.5秒）
   - 设置 `/master_mode=1`（重力补偿模式），开始发送位姿

3. Slave 端：
   - 4秒后开始接收并执行 Master 位姿命令

**Mode 2 → Mode 1（恢复自主）**：

1. Slave 端：
   - `bi_teleop_slave.py` 检测到模式变化，发送 MSG_MODE
   - 停止发布位姿命令
   - `socket2ros_async.py` 重新连接 VLA 服务器
   - 清空动作队列，重新开始自主执行

## 使用示例

### 启动顺序

**1. 启动 GPU 服务器（VLA 推理）**

```bash
# 在 GPU 服务器上
cd /path/to/openpi
source .venv/bin/activate
uv run scripts/x2robot_infer_takeover.py --policy-config restockcoke_sm2sm --policy-dir /home/user/xyf_projects/openpi/checkpoints/restockcoke_0206_sm2sm
```

**2. 启动从臂端脚本**

```bash
# 在从臂机器人上，启动自主执行模块
source venv/bin/activate
python socket2ros_async.py \
  --state-history-size 3 \
  --state-future-size 2

# 在另一个终端，启动遥操作接收模块
python bi_teleop_slave.py 
```

**3. 启动主臂端脚本**

```bash
# 启动主臂
$PRJ_PATH/utilities/tmux_launch/can.sh;roslaunch arx_x5_controller_moving open_master_moving.launch
source ~/.bashrc;source /opt/ros/noetic/setup.bash;source $PRJ_PATH/rosWorkspace/devel/setup.bash;roslaunch communication communication_MS.launch
# 在主臂机器人上
python bi_teleop_master.py 
```

### 模式切换命令

**切换到自主执行模式**：
```bash
rosparam set /running_mode 1
```

**切换到遥操作接管模式**：
```bash
rosparam set /running_mode 2
```

**查看当前模式**：
```bash
rosparam get /running_mode
```

### 可视化界面

如果启用了 Gradio（`--enable-gradio`），可以在浏览器访问：
```
http://<从臂IP>:7860
```

实时查看双臂执行轨迹与目标轨迹的对比。

## 注意事项

### 安全机制

1. **接管位姿验证**：
   - Slave 端在接管时会清空位姿缓存
   - 4秒后才开始执行，确保 Master 已就位
   - 若未收到有效位姿（None），会跳过控制并记录警告

2. **网络断线处理**：
   - Master 端检测到断线会自动重连
   - Slave 端断线后会等待新的客户端连接

3. **模式切换保护**：
   - 切换到接管模式时，Master 会先移动到 Slave 当前位置
   - 切换回自主模式时，会清空动作队列重新开始

### 性能参数

- **遥操作频率**：100Hz（Master 发送 + Slave 接收）
- **自主执行频率**：60Hz（动作执行）+ 120Hz（队列检测）
- **VLA 推理频率**：按需触发，通常 20-30Hz
- **动作插值**：3倍插值（15步 VLA 动作 → 45步执行动作）

### 故障排查

1. **Master 无法连接 Slave**：
   - 检查网络连通性：`ping <slave_ip>`
   - 检查端口是否被占用：`netstat -an | grep 8765`
   - 确认 Slave 脚本已启动并监听

2. **Slave 无法连接 VLA 服务器**：
   - 检查 GPU 服务器是否启动
   - 确认 IP 和端口配置正确
   - 查看 VLA 服务器日志

3. **模式切换无响应**：
   - 检查 `/running_mode` 参数：`rosparam get /running_mode`
   - 查看脚本日志输出
   - 确认两个从臂端脚本都在运行

---

## 附录：Socket Refactor Plan

### Master 端重构计划

- 使用单个类管理 ROS 订阅、socket 接收线程和主循环
- 订阅两个主臂位姿话题，保持最新位姿在成员变量中
- 启动一个阻塞式 socket 接收线程解析帧并更新成员状态：
  - 收到模式消息时，更新本地模式
  - 收到关节消息时，存储最新关节负载
- 主线程运行 100Hz 循环，使用简单状态机：
  - 如果模式是接管，发送位姿数据包
  - 如果模式从接管切换到自主，停止发送位姿
  - 如果模式从自主切换到接管，应用最新的从臂关节状态，然后开始发送位姿
- 关节应用步骤可以阻塞（约3秒）；这是可接受的，因为位姿发送应该在调整完成后才开始
- 初始不需要发送锁（单一发送路径），但如果引入多个发送者可以稍后添加

### Slave 端重构计划

- 使用单个类管理 ROS 订阅、socket 接收线程和主循环
- Socket 接收线程仅解析帧并更新成员变量（不执行 ROS 操作）
- 主线程运行 100Hz 循环，读取 `/running_mode` 参数决定行为：
  - 如果模式改变，发送模式数据包给 Master
  - 如果模式切换到接管（== 2），发送一次关节数据包给 Master
  - 如果模式 == 2，发布最新位姿（来自接收线程）到机械臂命令话题
  - 如果模式 != 2，不发布位姿（停止跟随）

