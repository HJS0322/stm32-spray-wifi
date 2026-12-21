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

## 第一课 · main 里的两条命令通道

打开 [User/main.c](User/main.c)，搜索 `int main(void)`。先读函数开头的局部变量，再找它们在循环中的用途。

| 缓冲区 | 谁写入 | 谁处理 |
| --- | --- | --- |
| `serial_cmd` | `Serial_ReadLine` | `ProcessCommand`，来源为 SERIAL |
| `wifi_cmd` | `WIFI_ReadLine` | `ProcessCommand`，来源为 WIFI |

### 一条 HELP 指令占多少空间？

串口发来 `HELP` 并按回车后，[接收中断](User/Serial.c#L165) 遇到回车或换行，就在接收缓冲区的正文后写入一个值为零的字节 `'\0'`。

| 数组下标 | 0 | 1 | 2 | 3 | 4 |
| --- | --- | --- | --- | --- | --- |
| 内容 | `H` | `E` | `L` | `P` | `'\0'` |

正文长 4 字节，存成 C 字符串需要 5 字节。`strcmp` 比较命令时靠这个零字节判断字符串在哪里结束。回车是串口接收程序识别一行结束的信号，零字节由单片机代码补上。

在 [Serial_ReadLine](User/Serial.c#L143) 中，循环最多复制 `max_len - 1` 个字节，遇到零字节会提前退出。最后还有一道保障：

```c
line[max_len - 1] = '\0';
```

数组容量为 64 时，下标范围是 0 到 63。最长的正文占下标 0 到 62，共 63 字节，下标 63 留给结束符。若只存二进制数据并单独记录长度，64 个字节都可以存数据。

在调用处，`sizeof(serial_cmd)` 得到整个数组的字节数。传进函数后，形参若是指针，`sizeof` 得到的就是指针大小。因此调用者把容量一起传进去。

练习：把数组容量调大后，一条更长的 WiFi 命令能否完整到达 main？沿着 [WIFI.c](HARDWARE/WIFI.c) 中的 `WIFI_CMD_MAX_LEN` 继续追踪。
