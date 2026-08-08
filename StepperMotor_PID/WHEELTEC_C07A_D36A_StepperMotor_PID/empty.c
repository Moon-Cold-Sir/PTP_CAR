
#include "board.h"
#include "app_demo.h"
#include "encoder.h"
#include "motor.h"

#include "ti_msp_dl_config.h"
#include "stdio.h"
#include "usart.h"
#include "yb_protocol.h"

#include "closed_loop.h"

uint8_t mode = 1;
float TA = 0;
#define MODE_2             22222

int main(void)
{
  SYSCFG_DL_init();
  Motor_Init();
  Encoder_Init();
  Demo_Init();

  NVIC_ClearPendingIRQ(TIMER_0_INST_INT_IRQN);
  NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);

  uart0_init();
  uart2_init();

  // uart0_send_string("ok????");

  while(1)
  {
    /* 处理UART0收到的PID调整命令(在线调参) */
    Pto_ProcessUartCmd();

    /* 解析UART2收到的一整帧(含sprintf/uart0打印), 放主循环避免阻塞UART2接收中断 */
    Pto_Process();

    /* 检查是否有新的追踪偏差数据到达 */
    if (Pto_HasNewData())
    {
      Pto_TrackData_t data = Pto_GetTrackData();
      if (data.dx == PTO_DX_LOST)
      {
        //丢失时不进行任何操作，极有可能是识别错了
      }
      else
      {
        TA = ProcessData(data.dx);
        CL_SetTargetAngle(MOTOR_AXIS_X, TA);// TA means TARGET_ANGEL
      }
    }
  }
}

void TIMER_0_INST_IRQHandler(void)
{
    if (DL_TimerG_getPendingInterrupt(TIMER_0_INST) == DL_TIMER_IIDX_ZERO) {
        Demo_Tick5ms();
    }
}
