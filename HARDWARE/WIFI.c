/**
 * WIFI.c — ESP8266 WiFi 驱动 (非阻塞收发)
 * ========================================
 * 初始化流程 (上电时执行一次):
 *   1. 硬件复位 ESP8266
 *   2. 测试 AT 通信
 *   3. 关闭回显 (ATE0)
 *   4. 设为 STA 模式 (CWMODE=1)
 *   5. 连接 WiFi 热点 (CWJAP)
 *   6. 查询 IP 地址 (CIFSR)
 *   7. 启用多连接 (CIPMUX=1)
 *   8. 设置超时 (CIPSTO=2880)
 *   9. 启动 TCP Server (CIPSERVER=1,8080)
 *
 * 运行时收发:
 *   - USART2 中断只负责把字节写入接收环形缓冲区
 *   - WIFI_ProcessRx() 按行/按 +IPD 长度解析, 不再依赖"前面必须有换行"
 *   - WIFI_ProcessTx() 用状态机分块发送, 等待 > / OK 时不阻塞主循环
 *
 * ESP8266 收到客户端数据时上报: +IPD,<link_id>,<len>:<data>
 * 发送时: AT+CIPSEND=<link_id>,<len> → 等待 ">" → 发送数据
 */

#include "WIFI.h"
#include "Delay.h"
#include "Serial.h"
#include <string.h>
#include <stdio.h>

#include "wifi_local.h"

#define WIFI_SERVER_PORT        8080

#define WIFI_RX_BUF_SIZE        2048        /* 接收环形缓冲区 */
#define WIFI_TX_BUF_SIZE        2048        /* 发送环形缓冲区 (HELP 等连续输出也不会溢出) */
#define WIFI_LINE_BUF_SIZE      256         /* 单条 +IPD 数据最大长度 */
#define WIFI_CMD_QUEUE_SIZE     16          /* 待处理命令行队列 */
#define WIFI_CMD_MAX_LEN        64          /* 单条命令最大长度 */
#define WIFI_MAX_CLIENTS        4
#define WIFI_TX_CHUNK_SIZE      128         /* 每次 CIPSEND 的数据块大小 */
#define WIFI_TX_PROMPT_TIMEOUT  1000        /* 等待 '>' 的超时 (ms) */
#define WIFI_TX_SEND_TIMEOUT    2000        /* 等待 SEND OK 的超时 (ms) */
#define WIFI_EVT_QUEUE_SIZE     16

/* ---- 接收环形缓冲区: 中断写, 主循环读 ---- */
static volatile uint8_t  g_WIFI_RxBuf[WIFI_RX_BUF_SIZE];
static volatile uint16_t g_WIFI_RxWrite = 0;
static volatile uint16_t g_WIFI_RxRead  = 0;
static uint32_t          g_WIFI_Discard = 0;    /* 待丢弃的 +IPD 字节数 */

/* ---- 发送环形缓冲区: 仅主循环访问 ---- */
static char     g_WIFI_TxBuf[WIFI_TX_BUF_SIZE];
static uint16_t g_WIFI_TxRead  = 0;
static uint16_t g_WIFI_TxWrite = 0;

/* ---- 解析出的客户端命令行队列 ---- */
static char    g_WIFI_CmdQueue[WIFI_CMD_QUEUE_SIZE][WIFI_CMD_MAX_LEN];
static uint8_t g_WIFI_CmdHead = 0;
static uint8_t g_WIFI_CmdTail = 0;

/* ---- 已连接的客户端 link ID ---- */
static int8_t  g_WIFI_Clients[WIFI_MAX_CLIENTS] = {-1, -1, -1, -1};
static uint8_t g_WIFI_ClientFails[WIFI_MAX_CLIENTS] = {0, 0, 0, 0};

/* ---- AT 响应事件队列 (解析器 -> 发送状态机) ---- */
#define WIFI_EVT_OK         1
#define WIFI_EVT_ERROR      2
#define WIFI_EVT_PROMPT     3

static uint8_t g_WIFI_EvtBuf[WIFI_EVT_QUEUE_SIZE];
static uint8_t g_WIFI_EvtHead = 0;
static uint8_t g_WIFI_EvtTail = 0;

/* ---- 发送状态机 ---- */
typedef enum
{
    WIFI_TX_IDLE = 0,
    WIFI_TX_WAIT_PROMPT,
    WIFI_TX_WAIT_OK
} WIFI_TxState_t;

static WIFI_TxState_t g_WIFI_TxState = WIFI_TX_IDLE;
static uint16_t       g_WIFI_TxChunkLen = 0;
static uint8_t        g_WIFI_TxDoneMask = 0;    /* 当前块已发完的客户端槽位 */
static uint8_t        g_WIFI_TxSlot = 0;
static uint32_t       g_WIFI_TxDeadline = 0;

/* ---- ESP8266 获取到的 IP ---- */
static char g_WIFI_LocalIP[16] = "0.0.0.0";

/* ---- 内部函数声明 ---- */
static void WIFI_SendAT(const char *cmd);
static int  WIFI_WaitResponse(const char *expected, uint32_t timeout_ms);
static void WIFI_HardwareReset(void);
static void WIFI_ParseIP(void);

static void WIFI_ProcessRx(void);
static void WIFI_ProcessTx(void);
static void WIFI_HandleLine(uint16_t len);
static void WIFI_SkipLine(void);

static uint8_t WIFI_CmdQueueFull(void);
static void    WIFI_PushCmd(const char *cmd, uint16_t len);
static uint8_t WIFI_PopCmd(char *buf, uint16_t len);

static uint16_t WIFI_RxAvail(void);
static uint8_t  WIFI_RxPeek(uint16_t offset);
static void     WIFI_RxSkip(uint16_t count);

static void WIFI_PushEvent(uint8_t evt);
static uint8_t WIFI_PopEvent(uint8_t *evt);
static void WIFI_ClearEvents(void);

static void WIFI_AddClient(int id);
static void WIFI_RemoveClient(int id);
static void WIFI_ClearClients(void);
static int  WIFI_CountClients(void);
static void WIFI_ClientFail(uint8_t slot);

static uint16_t WIFI_TxUsed(void);
static void     WIFI_UartWriteRing(uint16_t start, uint16_t len);


/**
 * WIFI_GetIP — 返回 ESP8266 获取到的 IP 地址
 */
const char* WIFI_GetIP(void)
{
    return g_WIFI_LocalIP;
}


/**
 * WIFI_Init — ESP8266 初始化 (STA 模式 + TCP Server)
 * 说明: 上电时允许阻塞; 运行时的数据收发由状态机完成.
 */
void WIFI_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;
    uint8_t i;

    /* ---- 客户端表复位 ---- */
    for (i = 0; i < WIFI_MAX_CLIENTS; i++)
    {
        g_WIFI_Clients[i] = -1;
        g_WIFI_ClientFails[i] = 0;
    }

    /* ---- 1. GPIO 时钟 ---- */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    /* PA4 → RST 控制脚 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PA2 → USART2_TX */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PA3 → USART2_RX */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* ---- 2. USART2 初始化 (ESP8266 默认 115200) ---- */
    USART_InitStructure.USART_BaudRate = 115200;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART2, &USART_InitStructure);

    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);

    /* NVIC: 优先级=2.2 */
    NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(USART2, ENABLE);

    /* ---- 3. 硬件复位 ---- */
    Serial_SendString("[WiFi] 硬件复位 ESP8266...\r\n");
    WIFI_HardwareReset();
    Delay_ms(2500);

    /* ---- 4. 测试 AT 通信 ---- */
    Serial_SendString("[WiFi] 测试 AT 通信...\r\n");
    WIFI_SendAT("AT\r\n");
    if (WIFI_WaitResponse("OK", 2000) == 0)
    {
        /* 第一次失败, 再复位重试 */
        WIFI_HardwareReset();
        Delay_ms(2500);
        WIFI_SendAT("AT\r\n");
        WIFI_WaitResponse("OK", 3000);
    }
    Serial_SendString("[WiFi] AT 通信 OK\r\n");

    /* ---- 5. 关闭回显 ---- */
    WIFI_SendAT("ATE0\r\n");
    WIFI_WaitResponse("OK", 1000);

    /* ---- 6. 设为 STA 模式 ---- */
    Serial_SendString("[WiFi] 设置 STA 模式...\r\n");
    WIFI_SendAT("AT+CWMODE=1\r\n");
    WIFI_WaitResponse("OK", 2000);

    /* ---- 7. 连接手机热点 ---- */
    {
        char cmd[128];
        snprintf(cmd, sizeof(cmd), "AT+CWJAP=\"%s\",\"%s\"\r\n",
                 WIFI_SSID, WIFI_PASSWORD);
        Serial_SendString("[WiFi] 正在连接热点: ");
        Serial_SendString(WIFI_SSID);
        Serial_SendString(" ...\r\n");
        WIFI_SendAT(cmd);

        /* CWJAP 耗时较长, 等待 "GOT IP" 或 "OK" */
        if (WIFI_WaitResponse("GOT IP", 10000))
        {
            Serial_SendString("[WiFi] WiFi 连接成功 (GOT IP)\r\n");
            WIFI_WaitResponse("OK", 2000);              /* 消费后续 OK */
        }
        else if (WIFI_WaitResponse("OK", 15000))
        {
            Serial_SendString("[WiFi] WiFi 连接成功 (OK)\r\n");
        }
        else
        {
            Serial_SendString("[WiFi] WiFi 连接失败! 请检查 SSID 和密码\r\n");
        }
    }

    /* ---- 8. 查询获取到的 IP ---- */
    Serial_SendString("[WiFi] 查询 IP 地址...\r\n");
    WIFI_SendAT("AT+CIFSR\r\n");

    /* 等待 CIFSR 响应数据积累 */
    {
        uint32_t elapsed = 0;
        uint16_t avail;
        while (elapsed < 3000)
        {
            __disable_irq();
            if (g_WIFI_RxWrite >= g_WIFI_RxRead)
                avail = (uint16_t)(g_WIFI_RxWrite - g_WIFI_RxRead);
            else
                avail = (uint16_t)(WIFI_RX_BUF_SIZE - g_WIFI_RxRead + g_WIFI_RxWrite);
            __enable_irq();

            if (avail >= 40) break;                     /* 数据够了 */
            Delay_ms(20);
            elapsed += 20;
        }
    }

    WIFI_ParseIP();                                     /* 在消费 OK 之前解析 IP */
    WIFI_WaitResponse("OK", 1000);

    {
        char msg[64];
        snprintf(msg, sizeof(msg), "[WiFi] ESP8266 IP: %s\r\n", g_WIFI_LocalIP);
        Serial_SendString(msg);
    }

    /* ---- 9. 启用多连接 ---- */
    Serial_SendString("[WiFi] 启用多连接...\r\n");
    WIFI_SendAT("AT+CIPMUX=1\r\n");
    WIFI_WaitResponse("OK", 2000);

    /* ---- 10. 设置超时 ---- */
    WIFI_SendAT("AT+CIPSTO=2880\r\n");
    WIFI_WaitResponse("OK", 1000);

    /* ---- 11. 启动 TCP Server ---- */
    {
        char cmd[32];
        snprintf(cmd, sizeof(cmd), "AT+CIPSERVER=1,%d\r\n", WIFI_SERVER_PORT);
        Serial_SendString("[WiFi] 启动 TCP Server...\r\n");
        WIFI_SendAT(cmd);
        WIFI_WaitResponse("OK", 2000);
    }

    /* ---- 清空启动阶段的 AT 响应, 进入运行时状态机 ---- */
    g_WIFI_RxRead = g_WIFI_RxWrite;
    g_WIFI_Discard = 0;
    g_WIFI_CmdHead = 0;
    g_WIFI_CmdTail = 0;

    g_WIFI_EvtHead = 0;
    g_WIFI_EvtTail = 0;

    g_WIFI_TxRead = 0;
    g_WIFI_TxWrite = 0;
    g_WIFI_TxState = WIFI_TX_IDLE;
    g_WIFI_TxChunkLen = 0;
    g_WIFI_TxDoneMask = 0;
    g_WIFI_TxSlot = 0;

    Serial_SendString("[WiFi] 初始化完成!\r\n");
}


/**
 * WIFI_Process — 推进接收解析和发送状态机
 * 说明: 主循环每 10ms 调用一次 (WIFI_ReadLine 内部也会调用).
 */
void WIFI_Process(void)
{
    WIFI_ProcessRx();
    WIFI_ProcessTx();
}


/**
 * WIFI_SendString — 非阻塞发送: 把字符串放入发送环形缓冲区
 * 说明: 队列满时丢弃整条数据, 不阻塞主循环.
 */
void WIFI_SendString(const char *str)
{
    uint16_t len;
    uint16_t free_space;
    uint16_t i;

    if (str == 0) return;

    len = (uint16_t)strlen(str);
    if (len == 0) return;

    if (len >= WIFI_TX_BUF_SIZE) return;

    free_space = (uint16_t)(WIFI_TX_BUF_SIZE - 1 - WIFI_TxUsed());
    if (free_space < len) return;               /* 队列满: 丢弃整条, 保证行完整 */

    for (i = 0; i < len; i++)
    {
        g_WIFI_TxBuf[g_WIFI_TxWrite] = str[i];
        g_WIFI_TxWrite = (uint16_t)((g_WIFI_TxWrite + 1) % WIFI_TX_BUF_SIZE);
    }
}


/**
 * WIFI_ReadLine — 读取一行客户端数据
 * 返回: 1=有新行, 0=没有
 */
uint8_t WIFI_ReadLine(char *buf, uint16_t len)
{
    WIFI_Process();                             /* 推进接收和发送 */

    if ((buf == 0) || (len == 0))
        return 0;

    return WIFI_PopCmd(buf, len);
}


/**
 * WIFI_CmdQueueFull — 命令行队列是否已满
 */
static uint8_t WIFI_CmdQueueFull(void)
{
    uint8_t next = (uint8_t)((g_WIFI_CmdHead + 1) % WIFI_CMD_QUEUE_SIZE);
    return (next == g_WIFI_CmdTail) ? 1 : 0;
}


/**
 * WIFI_PushCmd — 把一条客户端命令放入队列
 */
static void WIFI_PushCmd(const char *cmd, uint16_t len)
{
    if (cmd == 0 || len == 0) return;
    if (WIFI_CmdQueueFull()) return;

    {
        uint16_t n = (len < (WIFI_CMD_MAX_LEN - 1)) ? len : (uint16_t)(WIFI_CMD_MAX_LEN - 1);
        uint16_t i;

        for (i = 0; i < n; i++)
            g_WIFI_CmdQueue[g_WIFI_CmdHead][i] = cmd[i];
        g_WIFI_CmdQueue[g_WIFI_CmdHead][n] = '\0';
    }

    g_WIFI_CmdHead = (uint8_t)((g_WIFI_CmdHead + 1) % WIFI_CMD_QUEUE_SIZE);
}


/**
 * WIFI_PopCmd — 从队列取出一条命令
 */
static uint8_t WIFI_PopCmd(char *buf, uint16_t len)
{
    uint16_t i;

    if (g_WIFI_CmdHead == g_WIFI_CmdTail)
        return 0;

    for (i = 0; i < (uint16_t)(len - 1); i++)
    {
        buf[i] = g_WIFI_CmdQueue[g_WIFI_CmdTail][i];
        if (buf[i] == '\0') break;
    }
    buf[len - 1] = '\0';

    g_WIFI_CmdTail = (uint8_t)((g_WIFI_CmdTail + 1) % WIFI_CMD_QUEUE_SIZE);
    return 1;
}


/**
 * WIFI_SendAT — 直接发送 AT 命令字符串 (仅初始化/短命令使用)
 */
static void WIFI_SendAT(const char *cmd)
{
    while (*cmd != '\0')
    {
        USART_SendData(USART2, (uint8_t)(*cmd));
        while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET);
        cmd++;
    }
}


/**
 * WIFI_WaitResponse — 在环形缓冲区中等待指定字符串 (仅初始化使用)
 * 返回: 1=找到, 0=超时
 */
static int WIFI_WaitResponse(const char *expected, uint32_t timeout_ms)
{
    uint32_t elapsed = 0;
    uint16_t avail;
    uint16_t i, j;
    uint16_t exp_len;

    exp_len = (uint16_t)strlen(expected);
    if (exp_len == 0) return 1;

    while (elapsed < timeout_ms)
    {
        __disable_irq();
        if (g_WIFI_RxWrite >= g_WIFI_RxRead)
            avail = (uint16_t)(g_WIFI_RxWrite - g_WIFI_RxRead);
        else
            avail = (uint16_t)(WIFI_RX_BUF_SIZE - g_WIFI_RxRead + g_WIFI_RxWrite);
        __enable_irq();

        if (avail >= exp_len)
        {
            uint16_t search_start = g_WIFI_RxRead;

            for (i = 0; i <= (uint16_t)(avail - exp_len); i++)
            {
                uint16_t pos = (uint16_t)((search_start + i) % WIFI_RX_BUF_SIZE);
                int match = 1;

                for (j = 0; j < exp_len; j++)
                {
                    uint16_t p = (uint16_t)((pos + j) % WIFI_RX_BUF_SIZE);
                    if (g_WIFI_RxBuf[p] != (uint8_t)expected[j])
                    {
                        match = 0;
                        break;
                    }
                }

                if (match)
                {
                    g_WIFI_RxRead = (uint16_t)((pos + exp_len) % WIFI_RX_BUF_SIZE);
                    return 1;
                }
            }
        }

        Delay_ms(10);
        elapsed += 10;
    }

    return 0;
}


/**
 * WIFI_ParseIP — 从 CIFSR 响应中提取 IP 地址
 * 响应格式: +CIFSR:STAIP,"192.168.x.x"
 *           +CIFSR:STAMAC,"xx:xx:xx:xx:xx:xx"
 */
static void WIFI_ParseIP(void)
{
    uint16_t avail;
    uint16_t pos;
    const char pattern[] = "STAIP,\"";
    int pattern_len = (int)strlen(pattern);
    int match_idx = 0;
    int ip_idx = 0;

    __disable_irq();
    if (g_WIFI_RxWrite >= g_WIFI_RxRead)
        avail = (uint16_t)(g_WIFI_RxWrite - g_WIFI_RxRead);
    else
        avail = (uint16_t)(WIFI_RX_BUF_SIZE - g_WIFI_RxRead + g_WIFI_RxWrite);
    __enable_irq();

    pos = g_WIFI_RxRead;

    while (avail > 0)
    {
        char ch = (char)g_WIFI_RxBuf[pos];

        if (match_idx < pattern_len)
        {
            if (ch == pattern[match_idx])
                match_idx++;
            else
                match_idx = 0;
        }
        else
        {
            /* 找到 "STAIP,\"" 之后, 读取 IP 直到下一个引号 */
            if (ch == '"')
            {
                g_WIFI_LocalIP[ip_idx] = '\0';
                return;
            }
            if (ip_idx < 15)
                g_WIFI_LocalIP[ip_idx++] = ch;
        }

        pos = (uint16_t)((pos + 1) % WIFI_RX_BUF_SIZE);
        avail--;
    }

    /* 没找到, 使用默认值 */
    strncpy(g_WIFI_LocalIP, "0.0.0.0", sizeof(g_WIFI_LocalIP));
}


/**
 * WIFI_HardwareReset — ESP8266 硬件复位
 * PA4 低电平 100ms → 高电平
 */
static void WIFI_HardwareReset(void)
{
    GPIO_ResetBits(GPIOA, GPIO_Pin_4);
    Delay_ms(100);
    GPIO_SetBits(GPIOA, GPIO_Pin_4);
}


/**
 * WIFI_ProcessRx — 从接收环形缓冲区解析数据
 * 处理三类内容:
 *   1. +IPD,<id>,<len>:<data> — 客户端数据 (按长度精确取, 不依赖前面有换行)
 *   2. <id>,CONNECT / <id>,CLOSED — 连接/断开事件 (只消费到行尾)
 *   3. OK / ERROR / SEND OK / > — AT 响应, 交给发送状态机
 */
static void WIFI_ProcessRx(void)
{
    uint16_t avail;
    int guard = 32;                             /* 单次最多处理 32 个 token */

    if (WIFI_CmdQueueFull())
        return;                                 /* 命令行队列满, 先让主循环处理 */

    while (guard-- > 0)
    {
        uint8_t c;

        avail = WIFI_RxAvail();
        if (avail == 0) break;

        /* ---- 丢弃超长 +IPD 的剩余数据 ---- */
        if (g_WIFI_Discard > 0)
        {
            uint16_t n = (avail < g_WIFI_Discard) ? avail : (uint16_t)g_WIFI_Discard;
            WIFI_RxSkip(n);
            g_WIFI_Discard -= (uint32_t)n;
            continue;
        }

        c = WIFI_RxPeek(0);

        /* ---- 行首空白 / 空行 ---- */
        if ((c == '\r') || (c == '\n') || (c == ' '))
        {
            WIFI_RxSkip(1);
            continue;
        }

        /* ---- CIPSEND 提示符 '>' (没有换行结尾) ---- */
        if (c == '>')
        {
            WIFI_RxSkip(1);
            WIFI_PushEvent(WIFI_EVT_PROMPT);
            continue;
        }

        /* ---- +IPD 客户端数据 ---- */
        if ((c == '+') && (avail >= 5) &&
            (WIFI_RxPeek(1) == 'I') && (WIFI_RxPeek(2) == 'P') &&
            (WIFI_RxPeek(3) == 'D') && (WIFI_RxPeek(4) == ','))
        {
            int link_id = 0;
            int data_len = 0;
            uint16_t p = 5;
            uint16_t i;

            /* 解析 link id */
            while (p < avail)
            {
                c = WIFI_RxPeek(p);
                if ((c < '0') || (c > '9')) break;
                if (link_id < 1000)
                    link_id = link_id * 10 + (int)(c - '0');
                p++;
            }
            if (p >= avail) break;              /* 头还没收全 */
            if (WIFI_RxPeek(p) != ',')
            {
                WIFI_SkipLine();                /* 头格式错误, 跳过整行 */
                continue;
            }
            p++;

            /* 解析 data length */
            while (p < avail)
            {
                c = WIFI_RxPeek(p);
                if ((c < '0') || (c > '9')) break;
                if (data_len < 100000)
                    data_len = data_len * 10 + (int)(c - '0');
                p++;
            }
            if (p >= avail) break;              /* 头还没收全 */
            if (WIFI_RxPeek(p) != ':')
            {
                WIFI_SkipLine();
                continue;
            }
            p++;

            if (data_len == 0)
            {
                WIFI_RxSkip(p);
                continue;
            }

            /* 超过行长度的数据: 丢掉头, 再按长度丢弃 payload, 保持同步 */
            if (data_len >= WIFI_LINE_BUF_SIZE)
            {
                WIFI_RxSkip(p);
                g_WIFI_Discard = (uint32_t)data_len;
                continue;
            }

            /* 数据还没收全: 不消费, 等下一次 (避免半包解析) */
            if (avail < (uint16_t)(p + (uint16_t)data_len))
                break;

            {
                char temp[WIFI_CMD_MAX_LEN];
                uint16_t copied = 0;
                uint8_t overflow = 0;

                /* 一个 +IPD 里可能有多条用 \r\n 分隔的命令, 逐条入队 */
                for (i = 0; i < (uint16_t)data_len; i++)
                {
                    char ch = (char)WIFI_RxPeek((uint16_t)(p + i));

                    if ((ch == '\r') || (ch == '\n'))
                    {
                        if ((copied > 0) && (overflow == 0))
                        {
                            temp[copied] = '\0';
                            WIFI_PushCmd(temp, copied);
                        }
                        copied = 0;
                        overflow = 0;
                    }
                    else if (copied < (WIFI_CMD_MAX_LEN - 1))
                    {
                        temp[copied++] = ch;
                    }
                    else
                    {
                        overflow = 1;               /* 单条命令过长, 丢弃到换行 */
                    }
                }

                if ((copied > 0) && (overflow == 0))
                {
                    temp[copied] = '\0';
                    WIFI_PushCmd(temp, copied);
                }

                WIFI_RxSkip((uint16_t)(p + (uint16_t)data_len));
                continue;
            }
        }

        /* ---- 普通 AT 文本行: 找到 \n 再整行处理 ---- */
        {
            uint16_t nl = 0;
            int found = 0;
            uint16_t i;

            for (i = 0; i < avail; i++)
            {
                if (WIFI_RxPeek(i) == '\n')
                {
                    nl = i;
                    found = 1;
                    break;
                }
            }

            if (!found)
            {
                /* 没有换行: 行太长就丢掉一部分, 防止垃圾填满缓冲区 */
                if (avail > WIFI_LINE_BUF_SIZE)
                    WIFI_RxSkip((uint16_t)(avail - WIFI_LINE_BUF_SIZE));
                break;
            }

            {
                uint16_t line_len = nl;
                if ((line_len > 0) &&
                    (WIFI_RxPeek((uint16_t)(line_len - 1)) == '\r'))
                {
                    line_len--;
                }
                WIFI_HandleLine(line_len);
            }

            WIFI_RxSkip((uint16_t)(nl + 1));
        }
    }
}


/**
 * WIFI_HandleLine — 处理一整行 AT 文本
 * 说明: 调用时该行还在接收缓冲区中, 尚未消费.
 */
static void WIFI_HandleLine(uint16_t len)
{
    char line[48];
    uint16_t i;
    uint16_t k;
    int id;

    if (len == 0) return;
    if (len > (uint16_t)(sizeof(line) - 1)) return;     /* 过长, 忽略 */

    for (i = 0; i < len; i++)
        line[i] = (char)WIFI_RxPeek(i);
    line[len] = '\0';

    /* ---- AT 响应 ---- */
    if ((strcmp(line, "OK") == 0) || (strcmp(line, "SEND OK") == 0))
    {
        WIFI_PushEvent(WIFI_EVT_OK);
        return;
    }

    if ((strcmp(line, "ERROR") == 0) || (strcmp(line, "FAIL") == 0))
    {
        WIFI_PushEvent(WIFI_EVT_ERROR);
        return;
    }

    if (strcmp(line, "WIFI DISCONNECT") == 0)
    {
        WIFI_ClearClients();
        return;
    }

    /* ---- <id>,CONNECT / <id>,CLOSED ---- */
    id = 0;
    k = 0;
    while ((k < len) && (line[k] >= '0') && (line[k] <= '9'))
    {
        if (id < 1000)
            id = id * 10 + (int)(line[k] - '0');
        k++;
    }

    if ((k > 0) && (strcmp(&line[k], ",CONNECT") == 0))
    {
        WIFI_AddClient(id);
        return;
    }

    if ((k > 0) && (strcmp(&line[k], ",CLOSED") == 0))
    {
        WIFI_RemoveClient(id);
        return;
    }
}


/**
 * WIFI_SkipLine — 跳过当前行 (用于格式错误的 +IPD 头)
 */
static void WIFI_SkipLine(void)
{
    uint16_t avail = WIFI_RxAvail();
    uint16_t i;

    for (i = 0; i < avail; i++)
    {
        if (WIFI_RxPeek(i) == '\n')
        {
            WIFI_RxSkip((uint16_t)(i + 1));
            return;
        }
    }

    WIFI_RxSkip(avail);
}


/**
 * WIFI_ProcessTx — 非阻塞发送状态机
 * 说明: 数据按 WIFI_TX_CHUNK_SIZE 分块广播给所有已连接客户端;
 *       等待 '>' 和 SEND OK 时只检查事件/超时, 不阻塞主循环.
 */
static void WIFI_ProcessTx(void)
{
    int i;
    uint16_t used;
    uint8_t evt;

    /* ---------- IDLE: 有数据且有关客户端时发起一次 CIPSEND ---------- */
    if (g_WIFI_TxState == WIFI_TX_IDLE)
    {
        if (WIFI_CountClients() == 0)
        {
            /* 没有客户端: 清空发送队列, 避免旧日志堆积 */
            g_WIFI_TxRead = g_WIFI_TxWrite;
            g_WIFI_TxChunkLen = 0;
            g_WIFI_TxDoneMask = 0;
            return;
        }

        used = WIFI_TxUsed();
        if (used == 0)
        {
            g_WIFI_TxChunkLen = 0;
            g_WIFI_TxDoneMask = 0;
            return;
        }

        if (g_WIFI_TxChunkLen == 0)
        {
            g_WIFI_TxChunkLen = (used > WIFI_TX_CHUNK_SIZE) ? WIFI_TX_CHUNK_SIZE : used;
            g_WIFI_TxDoneMask = 0;
        }

        /* 找下一个还没收到当前块的客户端槽位 */
        for (i = 0; i < WIFI_MAX_CLIENTS; i++)
        {
            if ((g_WIFI_Clients[i] >= 0) &&
                ((g_WIFI_TxDoneMask & (uint8_t)(1u << i)) == 0))
            {
                break;
            }
        }

        if (i >= WIFI_MAX_CLIENTS)
        {
            /* 所有客户端都发完了, 弹出这一块 */
            g_WIFI_TxRead = (uint16_t)((g_WIFI_TxRead + g_WIFI_TxChunkLen) % WIFI_TX_BUF_SIZE);
            g_WIFI_TxChunkLen = 0;
            g_WIFI_TxDoneMask = 0;
            return;
        }

        g_WIFI_TxSlot = (uint8_t)i;
        WIFI_ClearEvents();                     /* 清掉上一条命令残留的响应 */

        {
            char cmd[32];
            snprintf(cmd, sizeof(cmd), "AT+CIPSEND=%d,%d\r\n",
                     (int)g_WIFI_Clients[i], (int)g_WIFI_TxChunkLen);
            WIFI_SendAT(cmd);
        }

        g_WIFI_TxState = WIFI_TX_WAIT_PROMPT;
        g_WIFI_TxDeadline = g_msTicks + WIFI_TX_PROMPT_TIMEOUT;
        return;
    }

    /* ---------- WAIT_PROMPT: 等 '>' ---------- */
    if (g_WIFI_TxState == WIFI_TX_WAIT_PROMPT)
    {
        if (WIFI_PopEvent(&evt))
        {
            if (evt == WIFI_EVT_PROMPT)
            {
                WIFI_UartWriteRing(g_WIFI_TxRead, g_WIFI_TxChunkLen);
                g_WIFI_TxState = WIFI_TX_WAIT_OK;
                g_WIFI_TxDeadline = g_msTicks + WIFI_TX_SEND_TIMEOUT;
            }
            else if (evt == WIFI_EVT_ERROR)
            {
                WIFI_ClientFail(g_WIFI_TxSlot);
            }
            /* 其他事件忽略 */
        }
        else if ((int32_t)(g_msTicks - g_WIFI_TxDeadline) >= 0)
        {
            WIFI_ClientFail(g_WIFI_TxSlot);
        }
        return;
    }

    /* ---------- WAIT_OK: 等 SEND OK ---------- */
    if (g_WIFI_TxState == WIFI_TX_WAIT_OK)
    {
        if (WIFI_PopEvent(&evt))
        {
            if (evt == WIFI_EVT_OK)
            {
                g_WIFI_ClientFails[g_WIFI_TxSlot] = 0;
                g_WIFI_TxDoneMask |= (uint8_t)(1u << g_WIFI_TxSlot);
                g_WIFI_TxState = WIFI_TX_IDLE;
            }
            else if (evt == WIFI_EVT_ERROR)
            {
                WIFI_ClientFail(g_WIFI_TxSlot);
            }
        }
        else if ((int32_t)(g_msTicks - g_WIFI_TxDeadline) >= 0)
        {
            WIFI_ClientFail(g_WIFI_TxSlot);
        }
    }
}


/**
 * WIFI_ClientFail — 某个客户端本块发送失败
 * 说明: 连续失败 3 次才移除该客户端, 避免网络慢时误踢.
 */
static void WIFI_ClientFail(uint8_t slot)
{
    if (slot >= WIFI_MAX_CLIENTS)
    {
        g_WIFI_TxState = WIFI_TX_IDLE;
        return;
    }

    if (g_WIFI_ClientFails[slot] < 3)
        g_WIFI_ClientFails[slot]++;

    if (g_WIFI_ClientFails[slot] >= 3)
    {
        if (g_WIFI_Clients[slot] >= 0)
        {
            Serial_Printf("[WiFi] client %d error/timeout, removed\r\n",
                          (int)g_WIFI_Clients[slot]);
            g_WIFI_Clients[slot] = -1;
            g_WIFI_ClientFails[slot] = 0;
        }
    }

    g_WIFI_TxDoneMask |= (uint8_t)(1u << slot);
    g_WIFI_TxState = WIFI_TX_IDLE;

    if (WIFI_CountClients() == 0)
    {
        g_WIFI_TxRead = g_WIFI_TxWrite;
        g_WIFI_TxChunkLen = 0;
        g_WIFI_TxDoneMask = 0;
    }
}


/**
 * WIFI_AddClient — 记录新连接的客户端
 */
static void WIFI_AddClient(int id)
{
    int i;

    if ((id < 0) || (id >= WIFI_MAX_CLIENTS)) return;

    for (i = 0; i < WIFI_MAX_CLIENTS; i++)
    {
        if (g_WIFI_Clients[i] == (int8_t)id)
            return;                             /* 已经记录过 */
    }

    for (i = 0; i < WIFI_MAX_CLIENTS; i++)
    {
        if (g_WIFI_Clients[i] < 0)
        {
            g_WIFI_Clients[i] = (int8_t)id;
            g_WIFI_ClientFails[i] = 0;
            Serial_Printf("[WiFi] client %d connected\r\n", id);
            return;
        }
    }
}


/**
 * WIFI_RemoveClient — 移除断开的客户端
 */
static void WIFI_RemoveClient(int id)
{
    int i;

    for (i = 0; i < WIFI_MAX_CLIENTS; i++)
    {
        if (g_WIFI_Clients[i] == (int8_t)id)
        {
            g_WIFI_Clients[i] = -1;
            g_WIFI_ClientFails[i] = 0;
            Serial_Printf("[WiFi] client %d closed\r\n", id);
            break;
        }
    }

    if (WIFI_CountClients() == 0)
    {
        g_WIFI_TxState = WIFI_TX_IDLE;
        g_WIFI_TxRead = g_WIFI_TxWrite;
        g_WIFI_TxChunkLen = 0;
        g_WIFI_TxDoneMask = 0;
    }
}


/**
 * WIFI_ClearClients — 清空所有客户端 (WiFi 断开时)
 */
static void WIFI_ClearClients(void)
{
    int i;

    for (i = 0; i < WIFI_MAX_CLIENTS; i++)
    {
        g_WIFI_Clients[i] = -1;
        g_WIFI_ClientFails[i] = 0;
    }

    g_WIFI_TxState = WIFI_TX_IDLE;
    g_WIFI_TxRead = g_WIFI_TxWrite;
    g_WIFI_TxChunkLen = 0;
    g_WIFI_TxDoneMask = 0;
}


/**
 * WIFI_CountClients — 当前已连接客户端数量
 */
static int WIFI_CountClients(void)
{
    int i;
    int count = 0;

    for (i = 0; i < WIFI_MAX_CLIENTS; i++)
    {
        if (g_WIFI_Clients[i] >= 0)
            count++;
    }

    return count;
}


/* ================= 环形缓冲区辅助函数 ================= */

static uint16_t WIFI_RxAvail(void)
{
    uint16_t w = g_WIFI_RxWrite;
    uint16_t r = g_WIFI_RxRead;

    if (w >= r)
        return (uint16_t)(w - r);

    return (uint16_t)(WIFI_RX_BUF_SIZE - r + w);
}


static uint8_t WIFI_RxPeek(uint16_t offset)
{
    return g_WIFI_RxBuf[(uint16_t)((g_WIFI_RxRead + offset) % WIFI_RX_BUF_SIZE)];
}


static void WIFI_RxSkip(uint16_t count)
{
    g_WIFI_RxRead = (uint16_t)((g_WIFI_RxRead + count) % WIFI_RX_BUF_SIZE);
}


static uint16_t WIFI_TxUsed(void)
{
    if (g_WIFI_TxWrite >= g_WIFI_TxRead)
        return (uint16_t)(g_WIFI_TxWrite - g_WIFI_TxRead);

    return (uint16_t)(WIFI_TX_BUF_SIZE - g_WIFI_TxRead + g_WIFI_TxWrite);
}


static void WIFI_UartWriteRing(uint16_t start, uint16_t len)
{
    uint16_t i;

    for (i = 0; i < len; i++)
    {
        while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET);
        USART_SendData(USART2,
                       (uint8_t)g_WIFI_TxBuf[(uint16_t)((start + i) % WIFI_TX_BUF_SIZE)]);
    }
}


/* ================= 事件队列 ================= */

static void WIFI_PushEvent(uint8_t evt)
{
    uint8_t next = (uint8_t)((g_WIFI_EvtHead + 1) % WIFI_EVT_QUEUE_SIZE);

    if (next != g_WIFI_EvtTail)
    {
        g_WIFI_EvtBuf[g_WIFI_EvtHead] = evt;
        g_WIFI_EvtHead = next;
    }
}


static uint8_t WIFI_PopEvent(uint8_t *evt)
{
    if (g_WIFI_EvtHead == g_WIFI_EvtTail)
        return 0;

    *evt = g_WIFI_EvtBuf[g_WIFI_EvtTail];
    g_WIFI_EvtTail = (uint8_t)((g_WIFI_EvtTail + 1) % WIFI_EVT_QUEUE_SIZE);
    return 1;
}


static void WIFI_ClearEvents(void)
{
    g_WIFI_EvtHead = 0;
    g_WIFI_EvtTail = 0;
}


/**
 * USART2_IRQHandler — USART2 接收中断 (ESP8266 数据)
 * 只把字节写入环形缓冲区; 缓冲区满时丢弃新字节, 不改读指针,
 * 保证主循环正在解析的数据不会被中断破坏.
 */
void USART2_IRQHandler(void)
{
    uint8_t res;

    if (USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)
    {
        res = (uint8_t)USART_ReceiveData(USART2);

        {
            uint16_t next = (uint16_t)((g_WIFI_RxWrite + 1) % WIFI_RX_BUF_SIZE);

            if (next != g_WIFI_RxRead)
            {
                g_WIFI_RxBuf[g_WIFI_RxWrite] = res;
                g_WIFI_RxWrite = next;
            }
            /* else: 缓冲区满, 丢弃该字节 */
        }

        USART_ClearITPendingBit(USART2, USART_IT_RXNE);
    }
}
