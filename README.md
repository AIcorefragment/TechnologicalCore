目前还没进行测试，主要是根据前面遇到的问题进行调整，由于一直是编码器这种基础读的数据有问题加上电脑一直有些抽风，一直是代码花了很多时间迭代但是实机效果不好
（要是有一个单独的翎控电机拿来测就好了……
# 科技核心（兑换站）电控代码说明（ai写的仅供参考，不过接线部分是对的）

> RoboMaster 2027 3SE 科技核心电控代码。
> **主板**：STM32H723VGT6（480MHz，HSE 24MHz）｜**执行器**：3× 瓴控 MG8016E-i6 关节电机（CAN1）｜**上位机**：VOFA+（USART10，921600波特率）
> **用途**：三自由度机械臂的位置控制 + 实时调参/示波，供队友接手维护。

---

## 1. 硬件接线

| 外设          | 引脚                        | 参数                         | 接到什么                            | 状态       |
| ----------- | ------------------------- | -------------------------- | ------------------------------- | -------- |
| **FDCAN1**  | PD0 = RX，PD1 = TX         | 1 Mbps，Classic CAN，8 字节标准帧 | **3 台 MG8016E-i6（电机 ID 1/2/3）** | ✅ 在用     |
| FDCAN2      | PB5 = RX，PB6 = TX         | 1 Mbps                     | 预留                              | ⬜ 空闲     |
| FDCAN3      | PD12 = RX，PD13 = TX       | 1 Mbps                     | 预留                              | ⬜ 空闲     |
| **USART10** | PE2 = RX，PE3 = TX         | **921600**，8N1             | **VOFA+ 上位机**（上行示波 + 下行命令）      | ✅ 在用     |
| USART1      | PA9 = TX，PA10 = RX        | 115200，8N1                 | 调试串口（printf/备用）                 | 🟡 初始化未用 |
| UART5       | PC12 = TX，PD2 = RX        | 100000，9B/2停止/偶校验          | 模板遗留（DM 电机协议位）                  | ⬜ 未用     |
| UART7       | PE7 = RX，PE8 = TX         | 921600，8N1                 | 模板遗留                            | ⬜ 未用     |
| UART8       | PE0 = RX，PE1 = TX         | 921600，8N1                 | 模板遗留                            | ⬜ 未用     |
| UART9       | —                         | 921600，8N1                 | 模板遗留                            | ⬜ 未用     |
| SWD         | PA13 = SWDIO，PA14 = SWCLK | —                          | ST-Link V2 下载/调试                | ✅        |

> ⚠️ **波特率注意**：代码里 USART10 实际是 **921600**（`Core/Src/usart.c:279`）。
> 115200 是 **USART1**（`usart.c:234`）。若上位机按 115200 连 USART10 会乱码——要么把 VOFA 设成 921600，要么改 `usart.c:279` 为 115200 后重新编译（两边必须一致）。
>
> ⬜ 说明：CAN2/CAN3 以及 UART5/7/8/9 在 CubeMX 里初始化了，但当前业务代码没有使用，属于预留/模板残留，不影响运行。

### 电机接线

- 三台电机全部挂在 **CAN1**，ID 分别 1/2/3，减速比 **6**（`MG8016E-i6` 的 i6 = 1:6）。
- 电机 CAN 线：CANH–CANH、CANL–CANL，总线上两端各 120Ω 终端电阻（并联≈60Ω）。
- 编码器是**单圈绝对式**，代码按 0x94 单圈绝对角度解析，**不适用增量式电机**。

---

## 2. 目录结构

```
TechnologicalCore26/
├─ Core/            CubeMX 生成 + main/中断
│  ├─ Src/main.c            芯片初始化 + 外设初始化入口
│  ├─ Src/freertos.c        FreeRTOS 任务（Task_Init / Task_CAN）+ 栈溢出钩子
│  ├─ Src/fdcan.c           三路 FDCAN 初始化
│  ├─ Src/usart.c           六路串口初始化（USART10 是 VOFA）
│  ├─ Src/stm32h7xx_it.c    中断入口
│  └─ Src/dma.c / gpio.c / tim.c
├─ Motor/          电机层（硬件相关）
│  ├─ Src/Motor.c           电机对象、总调度、软停、掉线、到位
│  ├─ Src/LK_driver.c       瓴控 LK 协议（发帧/收帧/单位换算）
│  ├─ Src/Motor_Can.c       CAN 队列 + 发送任务 + 接收中断分发
│  └─ Inc/Motor.h / LK_driver.h / Motor_Can.h
├─ Control/        控制层（与硬件解耦）
│  ├─ Src/Control_Init.c    总初始化
│  ├─ Src/Control_State.c   状态机（IDLE/READY/RUNNING/STOPPED）
│  ├─ Src/Control_Cmd.c     字符串命令表 → 状态机
│  ├─ Src/Control_IK.c      运动学正解/逆解 + 工作空间窗口
│  ├─ Src/Control_Motor.c   IK→关节角→电机目标；On/Off
│  └─ Src/Control_Pose.c    目标位姿默认值/限幅/随机
├─ vofa/           上位机通信
│  ├─ Src/justfloat.c       上行：JustFloat 22 通道浮点流
│  ├─ Src/uart_receive.c    USART10 DMA + 空闲中断收包
│  └─ Src/vofa.c            下行：ASCII 命令解析
├─ BSP/            板级外设（当前主用 LK/Motor，其余为工程模板）
└─ MDK-ARM/JOINT.uvprojx    Keil 工程（输出 JOINT.hex）
```

---

## 3. 上电启动流程

### `main.c : main()`

1. `HAL_Init()` — 复位所有外设、初始化 SysTick 1ms。
2. `SystemClock_Config()` — HSE 24MHz → PLL（M=2, N=40, P=2, Q=6）→ **SYSCLK 480MHz**；FDCAN 时钟 80MHz。
3. `MX_GPIO_Init()` / `MX_DMA_Init()`。
4. `MX_FDCAN1/2/3_Init()` — 三路 FDCAN 配置为 1Mbps（预分频 1，TSeg1=59，TSeg2=20，采样点 75%）。
5. `MX_UART5/7/UART8/UART9_Init()`、`MX_USART1_UART_Init()`、`MX_USART10_UART_Init()` — 各串口+DMA。
6. `MX_TIM12_Init()` — 预留定时器。
7. `MX_FREERTOS_Init()` — 创建默认任务。
8. `osKernelStart()` — 启动调度器，**再也不会回到 main 的 while**。

> 注意：`main.c` 里只做“初始化”，所有业务都在 FreeRTOS 任务里跑。

---

## 4. FreeRTOS 任务与主循环

### `freertos.c : Task_Init()`（默认任务，优先级 Normal，栈 1024 words）

上电后第一件跑的事，按顺序：

| 步骤  | 调用                                            | 作用                                      |
| --- | --------------------------------------------- | --------------------------------------- |
| 1   | `MX_USB_DEVICE_Init()`                        | USB 虚拟串口（预留）                            |
| 2   | `JustFloat_Init(&huart10)`                    | 绑定上行串口                                  |
| 3   | `UART_Receiver_Init(&huart10)`                | 绑定下行 DMA 接收                             |
| 4   | `Vofa_Init(Vofa_Command_Handler)`             | 注册下行命令回调                                |
| 5   | `UART_Receiver_Start()`                       | 启动 USART10 DMA + 空闲中断                   |
| 6   | `Control_Init()`                              | 运动学 `Joint_Init()` + 状态机 `State_Init()` |
| 7   | `Motor_Init()`                                | 注册 3 台电机 + 挂接收分发指针（必须在 CAN 启动前）         |
| 8   | `Motor_Can_init()`                            | 创建发送队列 + 启动三路 CAN + 开 RX FIFO0 中断       |
| 9   | `xTaskCreate(Task_CAN, "TaskCAN", 256, 优先级5)` | 创建 CAN 发送任务                             |

然后进入 **1ms 主循环**：

```c
for(;;){
    rx = UART_Receiver_Read(...);           // 1) 收上行串口字节
    for each byte: Vofa_InputByte(byte);    //    喂给命令解析器
    Motor_Poll();                           // 2) 电机总调度（10ms 发请求 + 每 ms 巡检）
    State_Poll();                           // 3) 控制层：RUNNING 时 IK→驱动
    if (!JustFloat_IsBusy()){
        Pose_UpdateReal(&rp);               // 4) 读真实角度→正解→31~...
        Inverse_K(tp);                      //    用目标位姿解一次（给上行状态位）
        IK_PhiWindow / IK_ZWindow;          //    算工作空间窗口
        JustFloat_Send(ch, 22);             //    22 通道浮点上发 VOFA
    }
    osDelay(1);                             // 5) 让出 CPU 1ms
}
```

### `freertos.c : Task_CAN()`（发送任务）

```c
while(1){
    xQueueReceive(Queue_CANSend, &msg, portMAX_DELAY);  // 阻塞等发送请求
    switch(msg.CANx){
      case CANSEND_1: CANTransmit(&hfdcan1, msg.stdID, msg.Data); break;
      case CANSEND_2: ... hfdcan2 ...;
      case CANSEND_3: ... hfdcan3 ...;
    }
}
```

所有业务层都只往 `Queue_CANSend` 投递，**实际发送集中在这一个任务**，避免多任务并发写 CAN。

---

## 5. 四条并行数据线

```
        ① 接收中断线（异步，最快）
 CAN1 ──► FDCAN RX FIFO0 中断 ──► HAL_FDCAN_RxFifo0Callback()
                                  └► LK_Received_infoHandle(CANx,id,data)
                                       ├ 0x9A → LK_MotorState1_ParaHandle   (温度/电压/电流/错误)
                                       ├ 0x9C → LK_Motor_ParaHandle         (温度/电流/实时转速)
                                       └ 0x94 → LK_SingleAngle_ParaHandle   (单圈绝对角/圈数)

        ② 发送任务线（异步，串行）
 业务层 ──► xQueueSend(Queue_CANSend) ──► Task_CAN ──► HAL_FDCAN_AddMessageToTxFifoQ()

        ③ 上行示波线（1ms）
 Arm_Motor[] ──► Pose_UpdateReal()/正解 ──► ch[22] ──► JustFloat_Send() ──► USART10 DMA ──► VOFA+

        ④ 下行命令线（1ms）
 USART10 DMA+空闲中断 ──► UART_Receiver_Read() ──► Vofa_InputByte() ──► "KEY=VALUE!" ──► Cmd_Handle()
```

---

## 6. 电机层 `Motor.c`（函数级）

### `Motor_Init()`

- 调用 3 次 `MotortypeRegister()` 注册电机：
  - 电机 0：`FORWARD, MOTOR_LK_MG8016, 减速比6, ID=1, CANSEND_1`
  - 电机 1：`FORWARD, MOTOR_LK_MG8016, 减速比6, ID=2, CANSEND_1`
  - 电机 2：`FORWARD, MOTOR_LK_MG8016, 减速比6, ID=3, CANSEND_1`
- 设置 `ZeroRef = 0`（**待标定**，见 §12）。
- 对每台调用 `Motor_SetLimit(±179°)`。
- `CanReceived_infoHandle = LK_Received_infoHandle`（挂接收分发）。

### `MotortypeRegister(mot, dir, type, ratio, id, can)`

填 `motor_t` 初始值：id、CAN_ID、type、Dir、减速比、Online=OFFLINE、State=CLOSE、Enabled=0，清零反馈/软停/到位/错误字段，`LastSentRaw=0xFFFFFFFF`。

### `Motor_Poll()`（每 1ms 调一次，总调度）

```c
if (++divider >= 10){        // 每 10ms 发一轮请求
    divider = 0;
    for i in 0..2:
        LK_ReadMotorState1(&Arm_Motor[i]);   // 0x9A 状态1
        LK_ReadMotorState2(&Arm_Motor[i]);   // 0x9C 状态2（转速）
        LK_ReadSingleAngle(&Arm_Motor[i]);   // 0x94 单圈绝对角
}
for i in 0..2:               // 每 1ms 巡检
    Motor_FaultPoll(mot);    // 有故障→禁用
    Motor_Watchdog(mot);     // 500ms 没回帧→掉线
    Motor_SoftStopPoll(mot); // 缓降推进
    if (isError || !online) continue;
    Motor_AnglePoll(mot);    // 目标变化/兜底重发 0xA6
    Motor_IsArrived(mot);    // 到位判定
```

### `Motor_Watchdog(mot)`

若 `Online==ONLINE` 且 `now - LastTick > 500ms`：置 `MOTOR_ERR_COMM_LOST`、Offline、Enabled=0、发 `LK_MotorStop()`。

### `Motor_FaultPoll(mot)`

`ErrorMask` 里除“通信丢失”外有任何位且 `FaultSent==0`：发 `LK_MotorDisable()`，State=CLOSE，Enabled=0。

### `Motor_SoftStopPoll(mot)` + `Motor_Settle(mot)`（缓降停机）

- 每 ms：总超时 15000ms → 直接 `LK_MotorStop` 并置 `SoftStopFail=1`。
- `ErrorMask != 0` → 立即强停。
- 每 200ms 重发一次 `LK_SpeedControl(mot, 0, MOTOR_SOFTSTOP_IQ=300)`（0xA2，限流约 18A）。
- 归位判定：`|RealSpeed| < 10 dps` 连续 **1000ms** → `Motor_Settle()`：`LK_MotorStop`，清标志，State=CLOSE，Enabled=0。
- `Motor_Settle()` = 真正的“已停稳”收尾。

> 上电/停止后**电机会缓慢落座**，别立刻关电池，等它停稳。

### `Motor_AnglePoll(mot)`（下发目标角，每 ms）

- 条件：在线、使能、不在软停。
- `raw = LK_AngleToRaw(mot, TargetAngle)`。
- 若 `raw == LastSentRaw` → 累计重发计数，未到 200 → 返回（节流）。
- 用当前角度（`Realcirnum*360+RealAngle`）算 `cur_raw`，`diff = raw - cur_raw` 按 `span=36000*ratio` 就近折叠到 ±半圈。
- `dir = (diff>=0) ? 0x00 : 0x01`（0x00 顺时针 / 0x01 逆时针）。
- 发 `LK_SingleAngleControl_Spd(mot, dir, MOTOR_MOVE_SPEED=25, raw)`（0xA6）。

### `Motor_IsArrived(mot)`

`|TargetAngle - Motor_GetAngle(mot)| < 0.5°` 连续 5 帧 → `Arrived=1`；否则清零。

### 其他

- `Motor_SetTargetAngle()`：先按 `SoftMinAngle/SoftMaxAngle` 限幅再写 `TargetAngle`。
- `Motor_GoHome()`：目标角=0。
- `Motor_SoftStop()`：置 `SoftStopping=1`，清计数，立即发一次 0xA2 speed=0。
- `Motor_SetLimit()`：写入软限位（会自动排序 min/max）。
- `Motor_IsError()`：`ErrorMask != 0`。

---

## 7. 瓴控协议层 `LK_driver.c`

### 帧格式（LK 标准，经典 CAN）

- 命令 ID = `0x140 + 电机ID`（`LK_STDID 0x140`），标准帧、8 字节、小端。
- 电机回复 ID 相同，约 0.25ms 内返回。

### 发送函数（都只投递到 `Queue_CANSend`）

| 函数                                                  | 帧        | 作用                      |
| --------------------------------------------------- | -------- | ----------------------- |
| `LK_MotorEnable(id, can)`                           | 0x88     | 使能                      |
| `LK_MotorDisable(mot)`                              | 0x80     | 失能                      |
| `LK_MotorStop(mot)`                                 | 0x81     | 正常停机                    |
| `LK_ReadMotorState1(mot)`                           | 0x9A     | 读状态1（温度/电压/电流/错误）       |
| `LK_ReadMotorState2(mot)`                           | 0x9C     | 读状态2（温度/电流/实时转速）        |
| `LK_ReadSingleAngle(mot)`                           | **0x94** | 读单圈绝对角度（**注意：不是 0x90**） |
| `LK_SingleAngleControl_Spd(mot,dir,maxspeed,angle)` | 0xA6     | 单圈角度控制（0.01°，dir:0=顺时针） |
| `LK_SpeedControl(mot,speed,iq_limit)`               | 0xA2     | 速度控制（软停用 speed=0）       |
| `LK_iqControl(iq,id,can)`                           | 0xA1     | 力矩控制（±2048 ≈ ±33A）      |

### 接收链

`LK_Received_infoHandle(CANx, stdid, data)`：

- 处理 `stdid==0`（标准帧）或 `0x140+1..32`。
- 按 `data[0]` 分发：
  - `0x9A` → `LK_MotorState1_ParaHandle`：温度 `d[1]`、电压 `d[2..3]`、电流 `d[4..5]`、开关状态 `d[6]`、错误位 `d[7]`；置 Online=ONLINE、更新 LastTick、FrameCounter++。
  - `0x9C` → `LK_Motor_ParaHandle`：温度 `d[1]`、电流 `d[2..3]`、**实时转速 `d[4..5]`（1 dps/LSB，int16 符号扩展）**。
  - `0x94` → `LK_SingleAngle_ParaHandle`：见下。
  - 其他 → 丢弃。

### `LK_SingleAngle_ParaHandle(mot, d)`（0x94 单圈绝对角）

```c
uint32_t circle = d[4] | d[5]<<8 | d[6]<<16 | d[7]<<24;   // 小端32位，0.01°/LSB，电机侧
mot->EncoderRaw = circle;
if (!First_Frame){ First_Frame=1; RealAngle = circle/100.0f/ratio - ZeroRef/100.0f/ratio; Realcirnum=0; }
else {
    float t = circle/100.0f/ratio - ZeroRef/100.0f/ratio;
    float delta = t - RealAngle;
    if (delta > 180)  Realcirnum++;
    if (delta < -180) Realcirnum--;
    RealAngle = t;
}
```

- `circle` 是**电机侧**单圈角，范围 `0 ~ 36000×减速比`（ratio=6 → 0~216000），单位 0.01°。
- `RealAngle` 是**输出侧**单圈角 `[0,360)`，`Realcirnum` 是圈数（int16）。
- 跨 `±180°` 时调 `Realcirnum`，保证多圈连续。

### `LK_AngleToRaw(mot, angle)`（目标输出角 → 0xA6 原始值）

```c
int32_t range = 36000 * ratio;                 // 电机侧一整圈 × 减速比
int32_t zero  = ZeroRef;                       // 输出角 0° 对应的编码器值
int32_t raw   = angle*ratio*100 + zero;        // 输出角 → 0.01° 电机侧
raw = ((raw % range) + range) % range;         // 折叠到 [0, range)
return raw;
```

> 0xA6 的角度参数就是这 32 位 0.01° 值。

### `LK_ErrorState_To_MotorErrorMask(err)`

把 LK 的 8 位错误状态映射成 `MOTOR_ERR_*` 位（欠压/过压/过流/过温/通信/堵转/编码器）。

### `Motor_GetAngle(mot)`（`Motor.c`）

`RealAngle + Realcirnum*360 - ZeroRef/100/ratio` → 输出侧关节角（度，多圈连续）。

---

## 8. CAN 收发层 `Motor_Can.c`

### `Motor_Can_init()`

- `Queue_CANSend = xQueueCreate(30, sizeof(CanSend_Type))`。
- 三路 FDCAN 都配 `FilterID1/2=0`（全通），`HAL_FDCAN_Start()`，开 `RX FIFO0 NEW MESSAGE` 中断。

### `CANTransmit(hfdcan, std_id, data)`

组 `FDCAN_TxHeaderTypeDef`（标准帧、8 字节、经典 CAN、不 BRS），`HAL_FDCAN_AddMessageToTxFifoQ()` 投递。若失败**重试最多 1000 次**（不 Stop/Start，避免清空接收 FIFO）。

### `Task_CAN()`

阻塞 `xQueueReceive` → 按 `CANx` 投到 `hfdcan1/2/3`。

### `HAL_FDCAN_RxFifo0Callback()`

- 判断是哪个 `hfdcan`，映射 `CANSEND_1/2/3`。
- `while (FillLevel>0) HAL_FDCAN_GetRxMessage()` 逐帧取，交给 `CanReceived_infoHandle(CANx, id, data)`。
- **逐帧全部取空**，避免 FIFO 积压旧帧/溢出。

---

## 9. 控制层

### `Control_Init()`（`Control_Init.c`）

`Joint_Init()` + `State_Init()`。

### `Control_State.c`（状态机）

| 函数                    | 行为                                                     |
| --------------------- | ------------------------------------------------------ |
| `State_Init()`        | 目标=默认位姿，state=IDLE，level=1，`srand(HAL_GetTick())`      |
| `State_Jog(axis,val)` | 改目标某轴 → `Pose_Clamp(level)`；非 RUNNING/STOPPED 时置 READY |
| `State_Random()`      | 目标=`Pose_Random(level)`，置 READY                        |
| `State_Go()`          | 置 RUNNING，`Motor_On()`（三台使能 0x88）                      |
| `State_Stop()`        | `Motor_Off()`（三台软停），置 STOPPED                          |
| `State_Home()`        | 三关节目标 0°，置 RUNNING（**当前未接命令**）                         |
| `State_SetLevel(l)`   | 限 1~4，重算目标限幅                                           |
| `State_Poll()`        | 仅 `RUNNING` 时 `Motor_DriveTo(&target)`                 |

状态机：`IDLE → (Jog/Random) → READY → (Go) → RUNNING → (Stop) → STOPPED`，`STOPPED` 再 Jog 可回 READY。

### `Control_Cmd.c`（字符串命令表）

`Cmd_Handle(key, value)` 查表：

- 轴：`X / Y / Z / TH / PH / AL` → `State_Jog`
- 动作：`LVL`（设难度）、`RANDOM`（随机目标）、`GO`（使能+运行）、`STOP`（软停）
- 未知 key 忽略。

### `Control_IK.c`（运动学）

常量（`Control_IK.h`）：
`E_Y_J3=47.42`、`E_Z_J3=-225.42`、`Xb=-100`、`Yb=300`、`Zb=472`；
关节链：`alpha = [π/2, -π/2, π/2]`，`d = [83.5, -53.65, 79.5]`。

| 函数                          | 作用                                                                                                                                   |
| --------------------------- | ------------------------------------------------------------------------------------------------------------------------------------ |
| `Joint_Init()`              | 初始化 3 关节结构（alpha/a/d/theta/cth/sth）                                                                                                  |
| `Inverse_K(pose)`           | 由 `x/z/phi/alpha` 解析解 3 个关节角：先解 J1（`cth=(z3-CPhi*d2-Zb)/d1`，`acos` 双解按“离上次近”选）；再 J2（`sth=CPhi/sth1`）；再 J3（`atan2`）。任一越界/NaN 返回 0（失败） |
| `Forward_K(pose)`           | 由 3 关节角正解 `x/y/z/theta/phi/alpha`                                                                                                    |
| `IK_ZWindow(phi,zmin,zmax)` | 给定 phi 求可达 z 区间                                                                                                                      |
| `IK_PhiWindow(z,pmin,pmax)` | 给定 z 求可达 phi 区间（0.1° 步进扫描）                                                                                                           |
| `Wrap_PI(a)`                | 角归一化到 [-π,π]                                                                                                                         |

### `Control_Motor.c`（意图 → 电机）

| 函数                      | 作用                                                                                        |
| ----------------------- | ----------------------------------------------------------------------------------------- |
| `Motor_On()`            | 3 台 `LK_MotorEnable(0x88)`，`Enabled=1`                                                    |
| `Motor_Off()`           | 3 台 `Motor_SoftStop()`                                                                    |
| `Motor_DriveTo(pose)`   | `Inverse_K(pose)` 失败直接返回；逐关节：与上次下发差 <1° 跳过（去抖），否则 `Joint_SetAngle(i, theta*RAD2DEG)`      |
| `Joint_SetAngle(j,deg)` | `deg + Joint_Zero[j]`（当前全 0）→ `Dir==REVERSE` 取反 → 限幅 ±179 → `Motor_SetTargetAngle()`      |
| `Pose_UpdateReal(pose)` | 逐关节读 `RealAngle`（REVERSE 取反，减 Joint_Zero）→ 写 `joint[i].theta/sth/cth` → `Forward_K(pose)` |

### `Control_Pose.c`（位姿工具）

默认目标 `(x=-100, y=200, z=500, theta=0, phi=90, alpha=0)`；
`Pose_Clamp(level)` 按窗口限幅；`Pose_Random(level)` 在窗口内随机；`Pose_Set/Get` 按轴读写。
窗口（`Control_Pose.h`）：
`X[-100,0] Y[100,300] Z[500,700] TH[-90,90] PH[1,90] AL[-45,45]`。

---

## 10. VOFA+ 上行通道（22 路浮点，JustFloat 帧尾 `0x00 0x00 0x80 0x7f`）

| ch   | 内容                           | ch    | 内容                                |
| ---- | ---------------------------- | ----- | --------------------------------- |
| 0–5  | 目标位姿 `x,y,z,theta,phi,alpha` | 11    | 实解 `rp.z`                         |
| 6    | 状态机 `STATE_*` 数值             | 12–14 | 实解 `rp.theta,phi,alpha`           |
| 7    | 难度 `level`                   | 15–16 | phi 可达窗口 `pmin,pmax`              |
| 8    | 逆解是否成功 `ok`（1/0）             | 17–18 | z 可达窗口 `zmin,zmax`                |
| 9–10 | 实解 `rp.x, rp.y`              | 19–21 | 电机 0/1/2 的 `EncoderRaw`（0x94 原始值） |

> 关键调参看 ch8（IK 是否成功）、ch19–21（编码器原始值是否随电机转动、是否在 `0~36000×ratio` 内单调变化）。

---

## 11. VOFA+ 下行命令

**语法**：`键=值!`（以 `!` 结束，空格/换行忽略，键必须是字母开头）。

| 发送                             | 效果               |
| ------------------------------ | ---------------- |
| `X=-50!` / `Y=250!` / `Z=600!` | 改目标某轴            |
| `TH=0!` / `PH=90!` / `AL=0!`   | 改姿态轴             |
| `LVL=2!`                       | 设难度 1~4          |
| `RANDOM=0!`                    | 随机目标（READY）      |
| `GO=0!`                        | 使能并开始跟踪（RUNNING） |
| `STOP=0!`                      | 软停（STOPPED）      |

> 注意：动作类命令也要带 `=0!`，因为解析器要求有 `=` 才回调。

---

## 12. 编译 / 烧录 / 调试

- **Keil**：打开 `MDK-ARM/JOINT.uvprojx`，Target = `JOINT`，输出 `JOINT.hex`。
- **编译器**：ARMCLANG（Keil MDK v5）。若用 AC6 注意 `-Wno-...` 的告警。
- **下载**：ST-Link V2，SWD 模式，`Reset and Run`；SWD 速率建议 ≤ 4MHz（线长>10cm 时降到 1.8MHz 更稳）。
- **调试**：可在 `Task_Init` 的 `osDelay(1)`、`LK_SingleAngle_ParaHandle` 里下断点看 `RealAngle/Realcirnum/EncoderRaw`。
- **VOFA+**：串口选 USART10 对应 COM 口，波特率 **921600**（8N1），协议 JustFloat，22 通道。

---

## 13. 角度 / 编码器单位链（最容易错的地方）

```
0x94 回复 d[4..7] (u32, 0.01°电机侧)
   circle                              // 0~36000×ratio
   └─ /100 /ratio → 输出侧 °(0~360)     // 一次「电机侧→输出侧」换算
        └─ RealAngle(0~360), Realcirnum(圈)
             └─ Motor_GetAngle = Realcirnum*360 + RealAngle - ZeroRef/100/ratio
                  └─ Joint_SetAngle 再 +Joint_Zero、Dir
0xA6 下发 angle(0.01°电机侧)
   LK_AngleToRaw: angle*ratio*100 + ZeroRef → 折叠到 [0,36000×ratio]
```

- **减速比出现在 3 处**，每处都是“电机侧 ↔ 输出侧”的换算，别漏乘/漏除。
- `ZeroRef` 是 **编码器零点**（电机装配零位）与你想要的 **机械零点** 的差值，单位 0.01°×ratio（即 0x94 的原始计数）。
- 当前 `ZeroRef` 全部为 **0（待标定）**：上电后先让机械臂摆到定义零位，读 VOFA ch19–21 的 `EncoderRaw`，填进 `Motor.c:18-20` 再编译。

---

## 14. 已知问题 / 注意事项（接手必读）

1. **0x90→0x94（已修）**：角度请求必须用 `LK_ReadSingleAngle` 的 `0x94`；发 `0x90` 收不到解析。
2. **0x9C 已补**：`LK_ReadMotorState2` 已加入轮询；否则 `RealSpeed` 恒 0，软停会误判“已归位”。
3. **ZeroRef 待标定**：见 §13，未标定前 `Motor_GetAngle` 会差一个固定偏置。
4. **减速比硬编码 6**：`Motor_Init()` 里写死；换电机/减速比要改这里，并同步 `Reductionratio`。
5. **CAN2/CAN3、UART5/7/8/9 空闲**：模板遗留，别误以为在收数据。
6. **死代码**：`Angle_Trans`（Control_IK）和 `State_Home`（Control_State）当前无调用；`State_Home` 若要接，应是“回零命令”。
7. **`(uint32_t)Reductionratio` 截断**：`LK_AngleToRaw`/`Motor_AnglePoll` 里把 float ratio 强转 int，ratio 非整数时会算错；当前 6 是整数，无影响。
8. **停机电机会缓慢落座**：`State_Stop` 是软停（0xA2 限流缓降），不是立刻抱死；等它停稳再断电。
9. **安全**：`MOTOR_LIMIT_MIN/MAX = ±179°` 是电机侧软限位；`MOTOR_COMM_TIMEOUT_MS=500` 掉线即停；`MOTOR_SOFTSTOP_TIMEOUT=15000` 超时强停。

---

## 15. 快速上手检查清单

1. 上电 → VOFA 能收到 22 通道数据（否则查 USART10 波特率/接线）。
2. 手动转电机 → ch19–21 `EncoderRaw` 单调变化、不跳变。
3. 发 `GO=0!` → 电机使能；发 `STOP=0!` → 缓停落座。
4. 发 `X=-50!` 等 → ch0–5 目标变化、ch9–14 实解跟随、ch8=1（IK 成功）。
5. 若 ch8 经常 0：目标超出工作空间（调 `PH/AL/Z` 或看 ch15–18 窗口）。

   > > > > > > > b266fae (重构电机反馈解析：按帧类型分派数据、新增圈数跟踪；完善 README)
