#include "stm32f10x.h"
#include "Serial.h"
#include "Motor.h"
#include "stdbool.h"

/* EMM V5.0 motor protocol command helpers. */

void DIR_Init(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);			

	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3 | GPIO_Pin_4;		
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOC, &GPIO_InitStructure);
}

void EN_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_13;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	GPIO_SetBits(GPIOB, GPIO_Pin_6);						 	
	GPIO_SetBits(GPIOB, GPIO_Pin_13);						 	
}

/**
  * @brief    将当前位置清零
  * @param    addr  ：电机地址
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Reset_CurPos_To_Zero(uint8_t addr)
{
  uint8_t cmd[16] = {0};
  

  cmd[0] =  addr;
  cmd[1] =  0x0A;
  cmd[2] =  0x6D;
  cmd[3] =  0x6B;
  

  U1_Serial_SendArray(cmd, 4);
}
/**
  * @brief    解除堵转保护
  * @param    addr  ：电机地址
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Reset_Clog_Pro(uint8_t addr)
{
  uint8_t cmd[16] = {0};
  

  cmd[0] =  addr;
  cmd[1] =  0x0E;
  cmd[2] =  0x52;
  cmd[3] =  0x6B;
  

  U1_Serial_SendArray(cmd, 4);
}

/**
  * @brief    读取系统参数
  * @param    addr  ：电机地址
  * @param    s     ：系统参数类型
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Read_Sys_Params(uint8_t addr, SysParams_t s)
{
  uint8_t i = 0;
  uint8_t cmd[16] = {0};
  

  cmd[i] = addr; ++i;

  switch(s)
  {
    case S_VER  : cmd[i] = 0x1F; ++i; break;
    case S_RL   : cmd[i] = 0x20; ++i; break;
    case S_PID  : cmd[i] = 0x21; ++i; break;
    case S_VBUS : cmd[i] = 0x24; ++i; break;
    case S_CPHA : cmd[i] = 0x27; ++i; break;
    case S_ENCL : cmd[i] = 0x31; ++i; break;
    case S_TPOS : cmd[i] = 0x33; ++i; break;
    case S_VEL  : cmd[i] = 0x35; ++i; break;
    case S_CPOS : cmd[i] = 0x36; ++i; break;
    case S_PERR : cmd[i] = 0x37; ++i; break;
    case S_FLAG : cmd[i] = 0x3A; ++i; break;
    case S_ORG  : cmd[i] = 0x3B; ++i; break;
    case S_Conf : cmd[i] = 0x42; ++i; cmd[i] = 0x6C; ++i; break;
    case S_State: cmd[i] = 0x43; ++i; cmd[i] = 0x7A; ++i; break;
    default: break;
  }

  cmd[i] = 0x6B; ++i;
  

  U1_Serial_SendArray(cmd, i);
}

/**
  * @brief    修改开环/闭环控制模式
  * @param    addr     ：电机地址
  * @param    svF      ：是否存储标志，false为不存储，true为存储
  * @param    ctrl_mode：控制模式（对应屏幕上的P_Pul菜单），0是关闭脉冲输入引脚，1是开环模式，2是闭环模式，3是让En端口复用为多圈限位开关输入引脚，Dir端口复用为到位输出高电平功能
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */

void Emm_V5_Modify_Ctrl_Mode(uint8_t addr, bool svF, uint8_t ctrl_mode)
{
  uint8_t cmd[16] = {0};
  

  cmd[0] =  addr;
  cmd[1] =  0x46;
  cmd[2] =  0x69;
  cmd[3] =  svF;
  cmd[4] =  ctrl_mode;
  cmd[5] =  0x6B;
  

  U1_Serial_SendArray(cmd, 6);
}
/**
  * @brief    使能信号控制
  * @param    addr  ：电机地址
  * @param    state ：使能状态     ，true为使能电机，false为关闭电机
  * @param    snF   ：多机同步标志 ，false为不启用，true为启用
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */

void Emm_V5_En_Control(uint8_t addr, bool state, bool snF)
{
  uint8_t cmd[16] = {0};
  

  cmd[0] =  addr;
  cmd[1] =  0xF3;
  cmd[2] =  0xAB;
  cmd[3] =  (uint8_t)state;
  cmd[4] =  snF;
  cmd[5] =  0x6B;
  

  U1_Serial_SendArray(cmd, 6);
}

/**
  * @brief    速度模式
  * @param    addr：电机地址
  * @param    dir ：方向       ，0为CW，其余值为CCW
  * @param    vel ：速度       ，范围0 - 5000RPM
  * @param    acc ：加速度     ，范围0 - 255，注意：0是直接启动
  * @param    snF ：多机同步标志，false为不启用，true为启用
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */

void Emm_V5_Vel_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, bool snF)
{
  uint8_t cmd[16] = {0};


  cmd[0] =  addr;
  cmd[1] =  0xF6;
  cmd[2] =  dir;
  cmd[3] =  (uint8_t)(vel >> 8);
  cmd[4] =  (uint8_t)(vel >> 0);
  cmd[5] =  acc;
  cmd[6] =  snF;
  cmd[7] =  0x6B;
  

  U1_Serial_SendArray(cmd, 8);
}

/**
  * @brief    位置模式
  * @param    addr：电机地址
  * @param    dir ：方向        ，0为CW，其余值为CCW
  * @param    vel ：速度(RPM)   ，范围0 - 5000RPM
  * @param    acc ：加速度      ，范围0 - 255，注意：0是直接启动
  * @param    clk ：脉冲数      ，范围0- (2^32 - 1)个
  * @param    raF ：相位/绝对标志，false为相对运动，true为绝对值运动
  * @param    snF ：多机同步标志 ，false为不启用，true为启用
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Pos_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, uint32_t clk, bool raF, bool snF)
{
  uint8_t cmd[16] = {0};


  cmd[0]  =  addr;
  cmd[1]  =  0xFD;
  cmd[2]  =  dir;
  cmd[3]  =  (uint8_t)(vel >> 8);
  cmd[4]  =  (uint8_t)(vel >> 0);
  cmd[5]  =  acc;
  cmd[6]  =  (uint8_t)(clk >> 24);
  cmd[7]  =  (uint8_t)(clk >> 16);
  cmd[8]  =  (uint8_t)(clk >> 8);
  cmd[9]  =  (uint8_t)(clk >> 0);
  cmd[10] =  raF;
  cmd[11] =  snF;
  cmd[12] =  0x6B;
  

  U1_Serial_SendArray(cmd, 13);
}

/**
  * @brief    立即停止（所有控制模式都通用）
  * @param    addr  ：电机地址
  * @param    snF   ：多机同步标志，false为不启用，true为启用
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Stop_Now(uint8_t addr, bool snF)
{
  uint8_t cmd[16] = {0};
  

  cmd[0] =  addr;
  cmd[1] =  0xFE;
  cmd[2] =  0x98;
  cmd[3] =  snF;
  cmd[4] =  0x6B;
  

  U1_Serial_SendArray(cmd, 5);
}

/**
  * @brief    多机同步运动
  * @param    addr  ：电机地址
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Synchronous_motion(uint8_t addr)
{
  uint8_t cmd[16] = {0};
  

  cmd[0] =  addr;
  cmd[1] =  0xFF;
  cmd[2] =  0x66;
  cmd[3] =  0x6B;
  

  U1_Serial_SendArray(cmd, 4);
}

/**
  * @brief    设置单圈回零的零点位置
  * @param    addr  ：电机地址
  * @param    svF   ：是否存储标志，false为不存储，true为存储
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Origin_Set_O(uint8_t addr, bool svF)
{
  uint8_t cmd[16] = {0};
  

  cmd[0] =  addr;
  cmd[1] =  0x93;
  cmd[2] =  0x88;
  cmd[3] =  svF;
  cmd[4] =  0x6B;
  

  U1_Serial_SendArray(cmd, 5);
}

/**
  * @brief    修改回零参数
  * @param    addr  ：电机地址
  * @param    svF   ：是否存储标志，false为不存储，true为存储
  * @param    o_mode ：回零模式，0为单圈就近回零，1为单圈方向回零，2为多圈无限位碰撞回零，3为多圈有限位开关回零
  * @param    o_dir  ：回零方向，0为CW，其余值为CCW
  * @param    o_vel  ：回零速度，单位：RPM（转/分钟）
  * @param    o_tm   ：回零超时时间，单位：毫秒
  * @param    sl_vel ：无限位碰撞回零检测转速，单位：RPM（转/分钟）
  * @param    sl_ma  ：无限位碰撞回零检测电流，单位：Ma（毫安）
  * @param    sl_ms  ：无限位碰撞回零检测时间，单位：Ms（毫秒）
  * @param    potF   ：上电自动触发回零，false为不使能，true为使能
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Origin_Modify_Params(uint8_t addr, bool svF, uint8_t o_mode, uint8_t o_dir, uint16_t o_vel, uint32_t o_tm, uint16_t sl_vel, uint16_t sl_ma, uint16_t sl_ms, bool potF)
{
  uint8_t cmd[32] = {0};
  

  cmd[0] =  addr;
  cmd[1] =  0x4C;
  cmd[2] =  0xAE;
  cmd[3] =  svF;
  cmd[4] =  o_mode;
  cmd[5] =  o_dir;
  cmd[6]  =  (uint8_t)(o_vel >> 8);
  cmd[7]  =  (uint8_t)(o_vel >> 0);
  cmd[8]  =  (uint8_t)(o_tm >> 24);
  cmd[9]  =  (uint8_t)(o_tm >> 16);
  cmd[10] =  (uint8_t)(o_tm >> 8);
  cmd[11] =  (uint8_t)(o_tm >> 0);
  cmd[12] =  (uint8_t)(sl_vel >> 8);
  cmd[13] =  (uint8_t)(sl_vel >> 0);
  cmd[14] =  (uint8_t)(sl_ma >> 8);
  cmd[15] =  (uint8_t)(sl_ma >> 0);
  cmd[16] =  (uint8_t)(sl_ms >> 8);
  cmd[17] =  (uint8_t)(sl_ms >> 0);
  cmd[18] =  potF;
  cmd[19] =  0x6B;
  

  U1_Serial_SendArray(cmd, 20);
}

/**
  * @brief    触发回零
  * @param    addr   ：电机地址
  * @param    o_mode ：回零模式，0为单圈就近回零，1为单圈方向回零，2为多圈无限位碰撞回零，3为多圈有限位开关回零
  * @param    snF   ：多机同步标志，false为不启用，true为启用
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Origin_Trigger_Return(uint8_t addr, uint8_t o_mode, bool snF)
{
  uint8_t cmd[16] = {0};
  

  cmd[0] =  addr;
  cmd[1] =  0x9A;
  cmd[2] =  o_mode;
  cmd[3] =  snF;
  cmd[4] =  0x6B;
  

  U1_Serial_SendArray(cmd, 5);
}

/**
  * @brief    强制中断并退出回零
  * @param    addr  ：电机地址
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Origin_Interrupt(uint8_t addr)
{
  uint8_t cmd[16] = {0};
  

  cmd[0] =  addr;
  cmd[1] =  0x9C;
  cmd[2] =  0x48;
  cmd[3] =  0x6B;
  

  U1_Serial_SendArray(cmd, 4);
}

#define EMM_V5_POS_FRAME_LEN      8
#define EMM_V5_ERR_FRAME_LEN      4
#define EMM_V5_POS_SCALE          65536LL
#define EMM_V5_ANGLE10_PER_REV    3600LL

static volatile int32_t Emm_V5_CurPos[2] = {0};
static volatile uint8_t Emm_V5_CurPosFlag[2] = {0};

static int8_t Emm_V5_Get_CurPosIndex(uint8_t addr)
{
  if(addr == MotorA)
  {
    return 0;
  }
  if(addr == MotorB)
  {
    return 1;
  }
  return -1;
}

static void Emm_V5_Save_CurPos(uint8_t addr, int32_t pos)
{
  int8_t index = Emm_V5_Get_CurPosIndex(addr);

  if(index >= 0)
  {
    Emm_V5_CurPos[index] = pos;
    Emm_V5_CurPosFlag[index] = 1;
  }
}

void Emm_V5_ReceiveByte(uint8_t rxData)
{
  static uint8_t rxFrame[EMM_V5_POS_FRAME_LEN] = {0};
  static uint8_t rxIndex = 0;
  static uint8_t rxLen = 0;

  rxFrame[rxIndex++] = rxData;

  if(rxIndex == 2)
  {
    if(rxFrame[1] == 0x36)
    {
      rxLen = EMM_V5_POS_FRAME_LEN;
    }
    else if(rxFrame[1] == 0x00)
    {
      rxLen = EMM_V5_ERR_FRAME_LEN;
    }
    else
    {
      rxIndex = 0;
      rxLen = 0;
    }
  }

  if((rxLen > 0) && (rxIndex >= rxLen))
  {
    if(rxFrame[rxLen - 1] == 0x6B)
    {
      if((rxLen == EMM_V5_POS_FRAME_LEN) &&
         (rxFrame[1] == 0x36) &&
         ((rxFrame[2] == 0x00) || (rxFrame[2] == 0x01)))
      {
        uint32_t pos = ((uint32_t)rxFrame[3] << 24) |
                       ((uint32_t)rxFrame[4] << 16) |
                       ((uint32_t)rxFrame[5] << 8)  |
                       ((uint32_t)rxFrame[6]);
        int32_t signedPos = (int32_t)pos;

        if(rxFrame[2] == 0x01)
        {
          signedPos = -signedPos;
        }
        Emm_V5_Save_CurPos(rxFrame[0], signedPos);
      }
    }

    rxIndex = 0;
    rxLen = 0;
  }

  if(rxIndex >= EMM_V5_POS_FRAME_LEN)
  {
    rxIndex = 0;
    rxLen = 0;
  }
}

uint8_t Emm_V5_Get_CurPos(uint8_t addr, int32_t *pos)
{
  int8_t index = Emm_V5_Get_CurPosIndex(addr);

  if((index < 0) || (pos == 0) || (Emm_V5_CurPosFlag[index] == 0))
  {
    return 0;
  }

  *pos = Emm_V5_CurPos[index];
  Emm_V5_CurPosFlag[index] = 0;
  return 1;
}

int32_t Emm_V5_Pos_To_Angle10(int32_t pos)
{
  int64_t value = pos;
  int64_t angle10;

  if(value < 0)
  {
    value = -value;
    angle10 = (value * EMM_V5_ANGLE10_PER_REV + (EMM_V5_POS_SCALE / 2)) / EMM_V5_POS_SCALE;
    return -(int32_t)angle10;
  }

  angle10 = (value * EMM_V5_ANGLE10_PER_REV + (EMM_V5_POS_SCALE / 2)) / EMM_V5_POS_SCALE;
  return (int32_t)angle10;
}
