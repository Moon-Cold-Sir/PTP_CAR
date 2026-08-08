#ifndef _YB_PROTOCOL_H_
#define _YB_PROTOCOL_H_
#include "stdint.h"
#include "string.h"

/*
 * ============================================================================
 * 协议常量定义 (Protocol Constants)
 * ============================================================================
 * 帧格式: $<len>,<id>,<dx>#
 *
 * 字段:
 *   len  = 帧总字节数 (含 $ 和 #)
 *   id   = 功能ID: 16=追踪偏差
 *   dx   = 水平偏差(像素), 正=偏右/负=偏左, 9999=目标丢失
 *
 * 示例: "$10,16,+15#" → dx=+15, 球偏右15像素, 电机应左倾
 *       "$10,16,-3#"  → dx=-3,  球偏左3像素,  电机应右倾
 *       "$10,16,9999#" → 目标丢失, 电机停
 * ============================================================================
 */

/* ---------- 通信协议常量 ---------- */
#define PTO_HEAD                  (0x24)   // 帧头: '$'
#define PTO_TAIL                  (0x23)   // 帧尾: '#'

/* 功能 ID 定义 */
#define PTO_FUNC_ID_TRACK         (16)     // 追踪偏差功能 ID

/* ---------- 缓冲区大小 ---------- */
/* 最大帧: $ + 2(len) + , + 2(id) + , + 5(dx含符号) + # ≈ 13字节 */
#define PTO_BUF_LEN_MAX           (32)

/* 协议最大字段数 (len, id, dx 共3个) */
#define PTO_FIELD_MAX             (6)

/*
 * 字段索引定义
 */
#define PTO_FIELD_LEN       (0)   // 帧总长度
#define PTO_FIELD_ID        (1)   // 功能 ID
#define PTO_FIELD_DX        (2)   // 水平偏差 dx

/*
 * 特殊值
 */
#define PTO_DX_LOST          (9999)   // dx=9999 表示目标丢失


/*
 * ============================================================================
 * 数据结构定义
 * ============================================================================
 */

/**
 * @brief 追踪偏差数据结构体
 */
typedef struct {
    uint8_t  valid;      // 数据有效标志 (1=有效)
    int16_t  dx;         // 水平偏差 (像素), 9999=丢失
} Pto_TrackData_t;


/*
 * ============================================================================
 * 函数声明
 * ============================================================================
 */

void Pto_Data_Receive(uint8_t Rx_Temp);
void Pto_Data_Parse(uint8_t *data_buf, uint8_t num);
void Pto_Clear_CMD_Flag(void);

/** @brief 主循环调用: 解析已收完整的一帧并打印 (不能在UART2中断里调用) */
void Pto_Process(void);

/** @brief 主循环调用: 解析UART0收到的一条PID调整命令 */
void Pto_ProcessUartCmd(void);

/** @brief 由UART0接收中断调用: 收集一个字节到PID命令缓冲区 */
void Pto_Uart0_OnByte(uint8_t ch);

/** @brief 清零PID积分/历史误差(改完增益后建议调用一次) */
void Pto_PidReset(void);

/* 运行时PID参数, 可用UART0命令在线修改 */
extern int   g_pid_err_sign;
extern float g_pid_kp;
extern float g_pid_ki;
extern float g_pid_kd;
extern float g_pid_angle_max;
extern float g_pid_integral_max;
extern float g_pid_delta_clamp;
extern float g_pid_kick_min;

/** @brief 获取最新追踪偏差数据 (读取后自动清除 valid) */
Pto_TrackData_t Pto_GetTrackData(void);

/** @brief 检查是否有新数据 */
uint8_t Pto_HasNewData(void);

void Pto_Loop(void);
float ProcessData(int16_t dx);

#endif /* _YB_PROTOCOL_H_ */
