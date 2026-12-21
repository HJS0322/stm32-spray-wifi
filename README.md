# STM32 喷雾控制器

基于 STM32F103C8 和 ESP8266 的喷雾控制固件。可通过 USB 转串口或 WiFi 调节水泵流量、喷头转速和风机输出。水泵支持开环控制和 PID 闭环控制。

## 从哪里开始读

从 [main 函数](User/main.c#L1041) 的初始化顺序开始，再跟踪主循环如何接收命令和处理传感器数据。

| 模块 | 外设与接口 | 源码 |
| --- | --- | --- |
| 水泵、喷头、风机 | TIM3 的三个通道，依次为 PA6、PA7、PB0 | [pwm.c](HARDWARE/pwm.c) |
| 流量采样 | PA0 上升沿计数，TIM2 定时采样 | [FlowSensor.c](User/FlowSensor.c) |
| 串口命令 | USART1，115200 波特率 | [Serial.c](User/Serial.c) |
| WiFi 命令 | USART2 连接 ESP8266，TCP 端口 8080 | [WIFI.c](HARDWARE/WIFI.c) |
| 闭环控制 | 根据目标流量和实测流量计算补偿量 | [pid.c](HARDWARE/pid.c) |

## 编译

```sh
git clone https://github.com/HJS0322/stm32-spray-wifi.git
cd stm32-spray-wifi
```

1. 首次克隆后，将 `HARDWARE/wifi_local.example.h` 复制为 `HARDWARE/wifi_local.h`，填写热点名称和密码。已有本地配置时保留原文件。
2. 用 Keil µVision 5 打开 `spray.uvprojx`，选择 Target 1，使用 ARM Compiler 5 重新构建。

本仓库只收录固件和学习笔记。当前版本已通过 Keil 全量编译，尚未完成实机验证。请仅在可信局域网内使用，避免将控制端口暴露到公网。

