# STM32 喷雾控制器

STM32F103C8 通过 TIM3 输出水泵、喷头和风机的 PWM 信号。控制命令来自 USB 串口或 ESP8266 的 TCP 服务（端口 8080）。

## 编译

1. 首次克隆后，将 `HARDWARE/wifi_local.example.h` 复制为 `HARDWARE/wifi_local.h`，填写热点名称和密码。已有本地配置时保留原文件。
2. 用 Keil µVision 5 打开 `spray.uvprojx`，选择 Target 1，使用 ARM Compiler 5 重新构建。

仓库只收录固件。电脑端工具、PCB 文件、旧工程和编译输出保留在本地。

## 第一课 · main 里的两条命令通道

打开 [User/main.c](User/main.c)，搜索 `int main(void)`。先读函数开头的局部变量，再找它们在循环中的用途。

| 缓冲区 | 谁写入 | 谁处理 |
| --- | --- | --- |
| `serial_cmd` | `Serial_ReadLine` | `ProcessCommand`，来源为 SERIAL |
| `wifi_cmd` | `WIFI_ReadLine` | `ProcessCommand`，来源为 WIFI |

两个数组各有 64 字节。C 字符串末尾的 `'\0'` 也占一字节，所以每个数组最多能容纳 63 字节正文。声明数组只分配空间，读到命令后才交给处理函数。

在调用处，`sizeof(serial_cmd)` 得到整个数组的字节数。传进函数后，形参若是指针，`sizeof` 得到的就是指针大小。因此调用者把容量一起传进去。

练习：把数组容量调大后，一条更长的 WiFi 命令能否完整到达 main？沿着 [WIFI.c](HARDWARE/WIFI.c) 中的 `WIFI_CMD_MAX_LEN` 继续追踪。
