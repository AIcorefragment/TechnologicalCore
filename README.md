# 科技核心（兑换站）控制器

RoboMaster 2027 重装队科技核心的 STM32H723 控制固件，通过无线串口用 VOFA+ 调参。

## 当前功能

- VOFA+ JustFloat 协议，8 个浮点通道：
  `x, y, z, theta, phi, alpha, state, level`
- 命令（`key=value!`，区分大小写）：
  `X/Y/Z/TH/PH/AL`（滑块）、`LVL`（难度）、`RANDOM`、`GO`、`STOP`
- 状态机：IDLE(0) / READY(1) / RUNNING(2) / STOPPED(3)
- 位姿限位、随机生成、难度分级

运动学解算和电机控制尚未实现，`Control/Src/Control_Motor.c` 是空接口。

## 目录

```
Core/          CubeMX 生成的启动、HAL 配置、FreeRTOS 任务
Control/       控制层
  Inc/         头文件
  Src/         源文件
vofa/          无线串口
  Inc/
  Src/
Drivers/       STM32 HAL + CMSIS
Middlewares/   FreeRTOS、USB
USB_DEVICE/    USB CDC
MDK-ARM/       Keil 工程（JOINT.uvprojx）与启动文件
JOINT.ioc      CubeMX 工程
```

## 编译

1. 安装 Keil MDK 5.x（ARM Compiler 6）；
2. 在 Pack Installer 里安装：
   - `Keil::STM32H7xx_DFP`
   - `ARM::CMSIS`
3. 打开 `MDK-ARM/JOINT.uvprojx`；
4. `Project → Build`（F7）。

## 无线串口

- USART10，921600，8N1
- VOFA+ 数据格式：JustFloat，8 通道
- 命令格式：`X=-50!`、`GO=1!`、`LVL=3!`

## 说明

- `BSP/` 是队内驱动，依赖 `Task_Can.h`、`App_Runtime.h` 等尚未包含的文件，因此没有加入编译，也不在仓库里。
- 机械臂 J1/J2/J6 由人工摆位，只有 J3/J4/J5 计划上电机。
