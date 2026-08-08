#include "yb_protocol.h"
#include "stdio.h"
#include "stdlib.h"
#include "string.h"
#include "usart.h"
#include "closed_loop.h"
#include "math.h"   /* fabsf */

#define STR_BUF_SIZE       64


/*
 * ============================================================================
 * 协议数据帧格式 (Protocol Frame Format)
 * ============================================================================
 * 帧: $<len>,<id>,<dx>#
 *   字段0=len, 字段1=id(16=追踪), 字段2=dx(偏差,9999=丢失)
 * 示例: "$10,16,+15#" → dx=+15, 球偏右
 * ============================================================================
 */

/* 接收缓冲区 */
uint8_t RxBuffer[PTO_BUF_LEN_MAX];
uint8_t RxIndex = 0, RxFlag = 0;
uint8_t New_CMD_flag = 0, New_CMD_length = 0;

volatile Pto_TrackData_t g_TrackData = {0};
char print_buf[STR_BUF_SIZE] = {0};

// 清除命令数据和相关标志
void Pto_Clear_CMD_Flag(void)
{
    for (uint8_t i = 0; i < PTO_BUF_LEN_MAX; i++)
    {
        RxBuffer[i] = 0;
    }
    for (uint8_t i = 0; i < STR_BUF_SIZE; i++)
    {
        print_buf[i] = 0;
    }
    New_CMD_length = 0;
    New_CMD_flag = 0;

}

// 接收数据进入协议缓存 (状态机)
void Pto_Data_Receive(uint8_t Rx_Temp)
{
    switch (RxFlag)
    {
    case 0:
        /* 等待帧头 (PTO_HEAD = '$') */
        if (Rx_Temp == PTO_HEAD)
        {
            RxBuffer[0] = PTO_HEAD;
            RxFlag = 1;
            RxIndex = 1;
        }
        break;

    case 1:
        /* 接收数据直到帧尾 */
        RxBuffer[RxIndex] = Rx_Temp;
        RxIndex++;

        if (Rx_Temp == PTO_TAIL)
        {
            /* 收到完整一帧: 只置标志, 解析放到主循环 Pto_Process() 里做,
             * 避免在UART2中断里执行耗时的printf/uart0发送而阻塞接收 */
            New_CMD_flag = 1;
            New_CMD_length = RxIndex;
            RxFlag = 0;
            RxIndex = 0;
        }
        else if (Rx_Temp == PTO_HEAD)
        {
            /* 帧中间又出现帧头: 说明之前丢过字节, 丢弃前半段重新起帧 */
            RxBuffer[0] = PTO_HEAD;
            RxIndex = 1;
        }
        else if (RxIndex >= PTO_BUF_LEN_MAX)
        {
            /* 缓冲区溢出，丢弃 */
            New_CMD_flag = 0;
            New_CMD_length = 0;
            RxFlag = 0;
            RxIndex = 0;
            Pto_Clear_CMD_Flag();
        }
        break;

    default:
        RxFlag = 0;
        break;
    }
}


// 将字符串数字转成数字。示例："12"->12
int Pto_Char_To_Int(char* data)
{
    if (data == NULL) return 0;
    return atoi(data);
}


void Pto_Data_Parse(uint8_t *data_buf, uint8_t num)
{
    if (!(data_buf[0] == PTO_HEAD && data_buf[num - 1] == PTO_TAIL)) return;

    uint8_t fi[PTO_FIELD_MAX] = {0}, d = 1, i;
    fi[0] = 0;
    for (i = 1; i < num - 1; i++)
        if (data_buf[i] == ',') { data_buf[i] = 0; fi[d++] = i; }

    if (d != 3) return;

    int v[3];
    for (i = 0; i < 3; i++) v[i] = Pto_Char_To_Int((char*)data_buf + fi[i] + 1);

    if ((uint8_t)v[0] != num) return;
    if ((uint8_t)v[1] != PTO_FUNC_ID_TRACK) return;

    g_TrackData.dx    = (int16_t)v[2];
    g_TrackData.valid = 1;

    if (v[2] == PTO_DX_LOST)
        sprintf(print_buf, "TRACK: LOST\n");
    else
        sprintf(print_buf, "TRACK: dx=%+d\n", v[2]);
    uart0_send_string(print_buf);
}

/* 主循环调用: 解析收到的一整帧并打印调试信息。
 * 必须在主循环(而非UART2中断)里调用, 因为里面用了sprintf和阻塞式UART0发送。 */
void Pto_Process(void)
{
    uint8_t buf[PTO_BUF_LEN_MAX];
    uint8_t len;
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();
    if (New_CMD_flag != 0U)
    {
        len = New_CMD_length;
        memcpy(buf, RxBuffer, len);
        Pto_Clear_CMD_Flag();
        if (primask == 0U) __enable_irq();

        Pto_Data_Parse(buf, len);
    }
    else
    {
        if (primask == 0U) __enable_irq();
    }
}

Pto_TrackData_t Pto_GetTrackData(void)
{
    Pto_TrackData_t d;
    memcpy(&d, (void*)&g_TrackData, sizeof(d));
    g_TrackData.valid = 0;
    return d;
}
uint8_t Pto_HasNewData(void) { return g_TrackData.valid; }
void Pto_Loop(void) {}

/* ============================================================================
 * UART0 PID 在线调整命令 (通过串口0发送, 结尾回车, 运行时可调参, 无需重编译)
 * ============================================================================
 *   PID <Kp> <Ki> <Kd>        设置PID增益, 例: PID 1.0 0.1 0.05
 *   PID                       查询当前全部参数
 *   LIMIT <角度> <积分> <Δdx>   设置限幅, 例: LIMIT 12 30 100
 *   SIGN <1 或 -1>            误差方向(球越跑越远就翻转)
 *   T                         清零积分/历史误差(改完增益建议发一次)
 *   H 或 ?                    打印本帮助
 * ============================================================================
 */
#define PTO_CMD_BUF_LEN 48

static char s_cmd_buf[PTO_CMD_BUF_LEN];
static uint8_t s_cmd_len;
static volatile uint8_t s_cmd_ready;

/* 由UART0接收中断调用: 逐字节收集命令行, 回车/换行表示一条命令完成 */
void Pto_Uart0_OnByte(uint8_t ch)
{
    if (s_cmd_ready != 0U) return;   /* 上一条命令还没被主循环取走, 先忽略 */

    if (ch == '\r' || ch == '\n') {
        if (s_cmd_len != 0U) {
            s_cmd_buf[s_cmd_len] = '\0';
            s_cmd_ready = 1U;        /* 长度保留在 s_cmd_len */
        }
    } else if (s_cmd_len < PTO_CMD_BUF_LEN - 1U) {
        s_cmd_buf[s_cmd_len++] = (char)ch;
    } else {
        s_cmd_len = 0U;              /* 超长丢弃 */
    }
}

/* 打印命令帮助 */
static void Pto_PrintPidHelp(void)
{
    printf("\r\n===== PID 在线调整 (UART0 115200-8-N-1) =====\r\n");
    printf("  PID <Kp> <Ki> <Kd>        设置PID增益, 例: PID 1.0 0.1 0.05\r\n");
    printf("  PID                       查询当前参数\r\n");
    printf("  LIMIT <角度> <积分> <Δdx>   设置限幅, 例: LIMIT 12 30 100\r\n");
    printf("  SIGN <1 或 -1>            误差方向(球越跑越远就翻转)\r\n");
    printf("  T                         清零积分/历史误差\r\n");
    printf("  H 或 ?                    本帮助\r\n");
    printf("  F                         query motor closed-loop status\r\n");
    printf("  C                         clear motor closed-loop fault\r\n");
    printf("  KICK <deg>                 stiction-breaking min tilt, 0=off\r\n");
    printf("===============================================\r\n");
}

/* 打印当前全部PID参数 */
static void Pto_PrintPidParams(void)
{
    printf("Kp=%.3f Ki=%.4f Kd=%.4f | 角度上限=%.1f 积分上限=%.1f Δdx钳制=%.0f 误差方向=%d\r\n",
        g_pid_kp, g_pid_ki, g_pid_kd,
        g_pid_angle_max, g_pid_integral_max, g_pid_delta_clamp,
        g_pid_err_sign);
}

/* 解析并执行一条完整命令(主循环里调用, 可安全使用printf) */
static void Pto_ExecuteCommand(char *line)
{
    char *p;
    int n, ival;
    float a, b, c;

    /* 转大写, 命令不区分大小写 */
    for (p = line; *p != '\0'; p++) {
        if (*p >= 'a' && *p <= 'z') *p = (char)(*p - 'a' + 'A');
    }

    if (strcmp(line, "PID") == 0) {
        Pto_PrintPidParams();
    } else if ((n = sscanf(line, "PID %f %f %f", &a, &b, &c)) >= 1) {
        if (a < 0.0f) a = 0.0f;
        g_pid_kp = a;
        if (n >= 2) { if (b < 0.0f) b = 0.0f; g_pid_ki = b; }
        if (n >= 3) { if (c < 0.0f) c = 0.0f; g_pid_kd = c; }
        Pto_PidReset();
        printf("PID已更新: ");
        Pto_PrintPidParams();
    } else if (sscanf(line, "LIMIT %f %f %f", &a, &b, &c) == 3) {
        if (a > 0.0f) g_pid_angle_max = a;
        if (b > 0.0f) g_pid_integral_max = b;
        if (c > 0.0f) g_pid_delta_clamp = c;
        printf("限幅已更新: ");
        Pto_PrintPidParams();
    } else if (sscanf(line, "SIGN %d", &ival) == 1) {
        if (ival == 1 || ival == -1) {
            g_pid_err_sign = ival;
            Pto_PidReset();
            printf("误差方向已设为 %d\r\n", g_pid_err_sign);
        } else {
            printf("SIGN 只能取 1 或 -1\r\n");
        }
    } else if (strcmp(line, "T") == 0) {
        Pto_PidReset();
        printf("积分/历史误差已清零\r\n");
    } else if (sscanf(line, "KICK %f", &a) == 1) {
        if (a >= 0.0f && a <= 30.0f) {
            g_pid_kick_min = a;
            printf("Kick updated: %.1f\r\n", g_pid_kick_min);
        } else {
            printf("Kick range: 0..30\r\n");
        }
    } else if (strcmp(line, "F") == 0) {
        CL_Snapshot_t snap;
        CL_GetSnapshot(MOTOR_AXIS_X, &snap);
        printf("Fault=%d active=%d reached=%d target=%.2f cur=%.2f err=%ld\r\n",
               (int)snap.fault, snap.active, snap.reached,
               (double)snap.target_angle_deg, (double)snap.current_angle_deg,
               (long)snap.error_count);
    } else if (strcmp(line, "C") == 0) {
        CL_ClearFault(MOTOR_AXIS_X);
        printf("Fault cleared: %d\r\n", (int)CL_GetFault(MOTOR_AXIS_X));
    } else if (strcmp(line, "H") == 0 || strcmp(line, "?") == 0) {
        Pto_PrintPidHelp();
    } else if (line[0] != '\0') {
        printf("未知指令: %s (发 H 查看帮助)\r\n", line);
    }
}

/* 主循环调用: 若UART0收到一条完整命令, 取走并解析执行 */
void Pto_ProcessUartCmd(void)
{
    char line[PTO_CMD_BUF_LEN];
    uint8_t ready, len;
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();
    ready = s_cmd_ready;
    if (ready != 0U) {
        len = s_cmd_len;
        memcpy(line, s_cmd_buf, (size_t)len + 1U);
        s_cmd_ready = 0U;
        s_cmd_len = 0U;
    }
    if (primask == 0U) __enable_irq();

    if (ready != 0U) {
        Pto_ExecuteCommand(line);
    }
}

/* ============================================================================
 * ProcessData() —— 小球定位 PID 控制器 (分段式 PID)
 * ============================================================================
 * 输入:  dx = K230 返回的小球水平偏差(像素), 实际范围约 ±1000
 *        dx > 0 : 球在目标点右侧;  dx < 0 : 在左侧
 * 输出:  轨道倾角(度), 可直接作为 CL_SetTargetAngle() 的目标角度
 *
 * 分段设计(针对实际调试中的两个问题):
 *   [分段1] 大跳变防护: K230 偶发一帧 dx 跳变 500 甚至更高,
 *           微分项会被 1/dt≈28 倍放大导致输出猛甩。这里把帧间
 *           变化 Δdx 钳制在 PTO_DELTA_CLAMP 内再算微分。
 *   [分段2] 稳定区"提前停": |dx| 小 且 |Δdx| 小 → 球已经快到位、
 *           速度很低。此时输出按 |dx| 平滑收小, 电机温和停住,
 *           不再反复微调; |dx| 极小(≤STOP)时直接输出0。
 *           注意: 球若正高速冲过目标(Δdx大)不会进本区, 仍由 D 刹车。
 *   [正常区] 标准位置式 PID:
 *            error    = PTO_ERR_SIGN × dx
 *            integral = Σ(error × dt)   (限幅)
 *            deriv    = Δdx钳制 / dt
 *            output   = Kp·error + Ki·integral + Kd·deriv   (限幅)
 * ============================================================================
 */

/* ----------------------------- PID 参数(调试重点) --------------------------- */

/* 误差符号: 决定"球偏右时轨道往哪边倾"。运行时可用 SIGN -1 翻转。 */
int g_pid_err_sign = 1;

/* Kp: 1 像素误差 → Kp 度倾角。
 * 实测球卡在 |dx|≈50 回不来, 说明 0.01 输出(~0.5°)太弱, 提为 0.06:
 * |dx|=50 时约 3.3°, 足够拉动小球; 若过头再通过串口 PID 命令下调。 */
float g_pid_kp = 0.100f;

/* Ki: 积分, 消除稳态误差。 */
float g_pid_ki = 0.080f;

/* Kd: 微分阻尼。0.06 的Kp引发过冲振荡, 降Kp同时把Kd加倍到 0.012 压振荡。 */
float g_pid_kd = 0.200f;

/* 采样周期(秒): K230 约 28~29 帧/秒 → 0.035s。改帧率就改这里(1/帧率)。 */
#define PTO_PID_DT_S           0.035f

/* 输出限幅(度): 轨道最大倾角, 必须小于机械行程(铰链+电机)。 */
float g_pid_angle_max = 18.0f;

/* 积分限幅: 抗积分饱和, 防止"卡死恢复"时冲过头。 */
float g_pid_integral_max = 25.0f;

/* ===================== 分段1: 大跳变防护 ===================== */
/* 帧间 |Δdx| 超过此值按此值算(只影响微分项)。
 * K230 偶发一帧跳变 500+, 若不钳制, D 项会放大 ~28 倍后猛甩电机。
 * 取值: 正常球速帧间变化一般 <50, 100 足够应对正常运动, 又压住异常跳变。 */
float g_pid_delta_clamp = 60.0f;

/* min tilt to break static friction when the ball is stuck (0 = off, KICK cmd) */
float g_pid_kick_min = 10.0f;

/* ===================== 分段2: 稳定区"提前停" ===================== */
/* 进入稳定区条件: |dx| < SETTLE_PX 且 |Δdx| < SETTLE_DELTA
 * (误差小 + 速度低 = 快到位)。 */
#define PTO_SETTLE_PX          20.0f   /* 位置阈值(像素) */
#define PTO_SETTLE_DELTA       6.0f    /* 速度阈值(像素/帧) */
#define PTO_SETTLE_GAIN        0.3f    /* 稳定区输出最小比例(0~1) */
#define PTO_SETTLE_STOP_PX     3.0f    /* |dx|≤此值 → 输出0, 电机完全停住 */

/* ============================================================================
 * 调参步骤(务必按顺序):
 *   1. 先 Ki=0, 只留 P: Kp=0.01 起步, 确认方向(PTO_ERR_SIGN)。
 *      - 球被拉回 → 方向对; 球越跑越远 → 改符号。
 *   2. 逐步加 Kp 直到球有明显响应, 再逐步加 Kd 压振荡。
 *   3. 最后加 Ki: 只有球"稳住但停偏"时才需要, 从 0.0005 起。
 *   4. 常见现象:
 *      - 球越跑越远          → PTO_ERR_SIGN 反了
 *      - 发散/等幅振荡        → Kp 过大 或 Kd 过小
 *      - 响应迟钝追不动       → Kp 过小, 或 Kd 过大"压死"
 *      - 停偏(静差)          → 加 Ki
 *      - 大跳变时电机猛甩     → 减小 PTO_DELTA_CLAMP
 *      - 目标附近还反复微调   → 加大 PTO_SETTLE_PX / PTO_SETTLE_STOP_PX
 *      - 球停在目标附近不归位 → 减小 PTO_SETTLE_GAIN 或加 Ki
 * ============================================================================
 */
/* PID积分/微分历史状态(由ProcessData维护, 可用Pto_PidReset清零) */
static float s_pid_integral   = 0.0f;   /* 积分累计(已限幅)      */
static float s_pid_prev_error = 0.0f;   /* 上一帧误差(算微分/判稳定) */
static uint8_t s_pid_first    = 1U;
static uint8_t s_pid_stuck_cnt = 0U;   /* stationary frame counter for stiction kick */     /* 首帧标志               */

/* 清零积分与历史误差(切换增益后建议调用, 防止输出跳变) */
void Pto_PidReset(void)
{
    s_pid_integral   = 0.0f;
    s_pid_prev_error = 0.0f;
    s_pid_first      = 1U;
    s_pid_stuck_cnt  = 0U;
}

float ProcessData(int16_t dx)
{
    float error, delta, prev_error, p_term, i_term, d_raw, d_term, out;
    float abs_error, abs_delta, t;
    float kp, ki, kd, out_cap, drive_cap;

    error = g_pid_err_sign * (float)dx;
    abs_error = fabsf(error);
    prev_error = s_pid_prev_error;

    if (s_pid_first != 0U) {
        delta = 0.0f;
        s_pid_first = 0U;
    } else {
        delta = error - prev_error;
    }
    s_pid_prev_error = error;
    abs_delta = fabsf(delta);

    if (delta >  g_pid_delta_clamp) delta =  g_pid_delta_clamp;
    if (delta < -g_pid_delta_clamp) delta = -g_pid_delta_clamp;
    d_raw = delta / PTO_PID_DT_S;

    kp = g_pid_kp;
    ki = g_pid_ki;
    kd = g_pid_kd;

    out_cap   = g_pid_angle_max;
    drive_cap = out_cap;

    /* Big disturbance: pull softer, keep strong damping, cap total tilt lower. */
    if (abs_error >= 100.0f || abs_delta >= 100.0f) {
        t = (abs_error > abs_delta) ? (abs_error - 100.0f) : (abs_delta - 100.0f);
        t /= 200.0f;
        if (t > 1.0f) t = 1.0f;
        if (t < 0.0f) t = 0.0f;
        kp *= 1.0f - 0.25f * t;
        kd *= 1.05f + 0.35f * t;
        out_cap   = g_pid_angle_max * 0.85f;
        drive_cap = out_cap * (0.55f + 0.10f * t);
    } else if (abs_error < 30.0f) {
        /* Near target: tighten tilt range so the motor stops banging. */
        out_cap   = g_pid_angle_max * 0.60f;
        drive_cap = out_cap;
        if (abs_error < 18.0f && abs_delta <= 6.0f) {
            kp *= 1.20f;   /* gentle extra pull only when slow */
        }
    }

    p_term = kp * error;

    /* Reset stale integral only on a fast zero crossing; slow creep keeps the
       integral so the ball is held at the target instead of drifting back. */
    if (prev_error * error < 0.0f && abs_delta > 6.0f) {
        s_pid_integral = 0.0f;
    }
    if (abs_delta > 120.0f) {
        s_pid_integral = 0.0f;
    }
    if (abs_error < 60.0f && abs_delta < 25.0f) {
        s_pid_integral += error * PTO_PID_DT_S;
        if (s_pid_integral >  g_pid_integral_max) s_pid_integral =  g_pid_integral_max;
        if (s_pid_integral < -g_pid_integral_max) s_pid_integral = -g_pid_integral_max;
    }
    i_term = ki * s_pid_integral;

    /* Drive (P+I) is capped lower than brake (D), so a fast return is braked
       instead of launched through the center. */
    out = p_term + i_term;

    /* Small-error minimum pull: 4..60px always keeps enough drive toward the
       target, independent of the stuck counter, so noisy dx cannot park the
       ball at +20/-60 and never trigger the kick. */
    if (abs_error >= 4.0f && abs_error < 60.0f) {
        float min_pull = (abs_error >= 20.0f) ? 10.0f : 6.0f;
        if (out > -min_pull && out < min_pull) {
            out = (error >= 0.0f) ? min_pull : -min_pull;
        }
    }
    if (out >  drive_cap) out =  drive_cap;
    if (out < -drive_cap) out = -drive_cap;

    /* Asymmetric D: full damping while moving away. While approaching, D fades
       in between 220 and 80 px so the ball is still quick on the long run, but
       it has plenty of room to slow down before it reaches the target. */
    if (error * delta > 0.0f) {
        d_term = kd * d_raw;
        if (d_term >  out_cap) d_term =  out_cap;
        if (d_term < -out_cap) d_term = -out_cap;
    } else {
        if (abs_error >= 220.0f) {
            d_term = 0.0f;
        } else if (abs_error <= 80.0f) {
            d_term = kd * d_raw;
            if (d_term >  out_cap) d_term =  out_cap;
            if (d_term < -out_cap) d_term = -out_cap;
        } else {
            d_term = kd * d_raw * ((220.0f - abs_error) / 140.0f);
            if (d_term >  out_cap) d_term =  out_cap;
            if (d_term < -out_cap) d_term = -out_cap;
        }
    }

    out += d_term;
    if (out >  out_cap) out =  out_cap;
    if (out < -out_cap) out = -out_cap;

    /* keep integral and current output in the settle zone so the holding tilt is not lost */
    if ((abs_error <= PTO_SETTLE_STOP_PX) && (abs_delta <= 2.0f)) {
        return out;
    }

    /* Stuck detection: stationary for several frames at a moderate offset. */
    if (abs_delta <= 2.0f) {
        if (s_pid_stuck_cnt < 250U) s_pid_stuck_cnt++;
    } else {
        s_pid_stuck_cnt = 0U;
    }

    /* Break static friction from 10px up so a noisy -10..-15 park cannot hide. */
    if (g_pid_kick_min > 0.0f &&
        abs_error >= 10.0f &&
        abs_error < 100.0f &&
        s_pid_stuck_cnt >= 12U) {
        if (out > -g_pid_kick_min && out < g_pid_kick_min) {
            out = (error >= 0.0f) ? g_pid_kick_min : -g_pid_kick_min;
        }
    }

    return out;
}
