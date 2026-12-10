# 无人机项目代码（遥控器 + 飞控板）

基于 **STM32F103C8 + FreeRTOS + Keil MDK（ARM Compiler）** 的双板无人机工程，包含遥控器与飞控板两套固件。

## 目录结构

```
drone/
├── 遥控器/                 # 遥控器固件工程（Keil MDK）
│   ├── APP/                # 应用层
│   │   ├── BSP/            # 板级驱动：IP53505 充电管理 / LED / Si24R1 2.4G / Joystick 摇杆 / KEY 按键 / DataDeal 数据处理
│   │   ├── FreeRTOS/       # FreeRTOS 内核源码
│   │   ├── task/           # 任务：task_start / task_connect / task_ctrl_joystick / task_ctrl_key
│   │   ├── main.c          # 入口
│   │   └── stm32f1xx_it.c  # 中断向量
│   ├── Drives/             # 芯片外设与 SYSTEM 层（uart1、sys、delay、gpio…）
│   ├── frameWork/          # 通用外设封装（GPIO / SPI / ADC / DMA / TIM）
│   ├── CMSIS/              # CMSIS 与 STM32F1xx 器件头文件
│   └── Project/MDK_ARM/    # Keil 工程文件（Smart Charge.uvprojx）
└── 飞控板/                 # 飞控板固件工程（结构同上）
    └── APP/BSP/            # IP53505 / LED / Motor 电机驱动 / Si24R1 2.4G
```

两块板共用同一套 `Drives / frameWork / CMSIS / FreeRTOS` 基础，差异集中在 `APP/BSP` 与 `APP/task`。

## 版本标签（开发历程）

按开发顺序归档，每个标签都是一份**可直接编译的完整工程**：

| 标签 | 日期 | 内容 |
| --- | --- | --- |
| `v0.1-充电管理` | 2026-12-06 | IP53505 充电管理驱动（I2C 读写、电量/充电状态）+ LED 指示，任务框架搭建 |
| `v0.2-灯控任务` | 2026-12-06 | LED 驱动完善与指示灯状态管理，控制/监听任务同步更新 |
| `v0.3-电机驱动` | 2026-12-06 | 新增 `BSP/Motor` 电机驱动与 `frameWork/TIM` 定时器封装（PWM 调速） |
| `v0.4-通讯任务` | 2026-12-09 | 新增 `BSP/Si24R1` 2.4G 无线驱动 + `frameWork/SPI`，`task_connect` 统一收发 |
| `v1.0` | 2026-12-09 | 当前最新：遥控器加入摇杆（Joystick）、按键（KEY）、数据处理（DataDeal）与 ADC/DMA |
