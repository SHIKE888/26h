/**
 * @file    step_motor.c
 * @brief   张大头 Emm_V4.2 步进电机驱动 — 角度模式实现 (USART6)
 * @author  shike888
 * @date    2026-07-31
 *
 * @note    参考 CSDN 文章: STM32步进闭环控制、速度控制（张大头Emm_V4.2驱动器）
 *          协议依据 ZDT_X42S Emm 固件 TTL 串口协议与命令格式
 */

#include "step_motor.h"
#include "usart.h"
#include <string.h>
#include <stdlib.h>

/* ========================================================================== *
 *  全局电机实例
 * ========================================================================== */

StepMotor g_step_motor;

/* ========================================================================== *
 *  静态辅助函数
 * ========================================================================== */

/**
 * @brief 计算校验并填入帧尾
 *        STEP_MOTOR_CHK_XOR=1: XOR 逐字节异或
 *        STEP_MOTOR_CHK_XOR=0: 固定 0x6B
 * @param data 帧缓冲区, data[len-1] 将被填入校验值
 * @param len  帧总长度
 */
static void StepMotor_CalcXOR(uint8_t *data, uint8_t len)
{
#if STEP_MOTOR_CHK_XOR
    uint8_t chk = 0;
    for (uint8_t i = 0; i < len - 1; i++)
        chk ^= data[i];
    data[len - 1] = chk;
#else
    data[len - 1] = STEP_MOTOR_CHK_DEFAULT;
#endif
}

/**
 * @brief 通过 USART6 发送位置模式指令帧 (13 字节, DMA 非阻塞)
 * @note  tx_buf 需保持有效到 DMA 完成（StepMotor 结构体成员，持久有效）
 */
/**
 * @brief 通过 USART6 发送位置指令 (DMA, 非等待)
 * @note  若 DMA 忙则跳过（调用方应保留 dirty 标志等待重试）
 * @retval 1=发送成功, 0=DMA忙未发送
 */
static uint8_t StepMotor_SendPositionCmd(StepMotor *motor)
{
    if (huart6.gState != HAL_UART_STATE_READY)
        return 0;
    StepMotor_CalcXOR(motor->tx_buf, 13);
    return HAL_UART_Transmit_DMA(&huart6, motor->tx_buf, 13) == HAL_OK;
}

/**
 * @brief 通过 USART6 发送通用短指令 (阻塞模式, 栈缓冲区安全)
 */
static void StepMotor_SendCmd(uint8_t *data, uint8_t len)
{
    uint32_t start = HAL_GetTick();
    while (huart6.gState != HAL_UART_STATE_READY && HAL_GetTick() - start < 5) {}
    StepMotor_CalcXOR(data, len);
    HAL_UART_Transmit(&huart6, data, len, 100);
}

/* ========================================================================== *
 *  API 实现
 * ========================================================================== */

/**
 * @brief 步进电机初始化
 */
void StepMotor_Init(StepMotor *motor, uint8_t addr, uint16_t speed, uint8_t acc)
{
    memset(motor, 0, sizeof(StepMotor));
    motor->addr = addr;
    motor->speed = speed;
    motor->acc = acc;

    /* 构建默认 FD 帧 (13字节, 脉冲=0, 相对模式, 立即执行)
     * [0]=Addr [1]=FD [2]=Dir [3:4]=Speed [5]=Acc [6:9]=Pulse [10]=PosMode [11]=Sync [12]=Chk */
    motor->tx_buf[0] = addr;
    motor->tx_buf[1] = 0xFD;
    motor->tx_buf[2] = 0x00; /* Dir=CW */
    motor->tx_buf[3] = (speed >> 8) & 0xFF;
    motor->tx_buf[4] = speed & 0xFF;
    motor->tx_buf[5] = acc;
    motor->tx_buf[6] = 0x00;
    motor->tx_buf[7] = 0x00;
    motor->tx_buf[8] = 0x00;
    motor->tx_buf[9] = 0x00;  /* Pulse=0 */
    motor->tx_buf[10] = 0x01; /* absolute */
    motor->tx_buf[11] = 0x00; /* Sync=立即 */
    motor->tx_buf[12] = STEP_MOTOR_CHK_DEFAULT;

    motor->now_angle = 0.0f;
}

/**
 * @brief 设置目标绝对角度
 * @return 1 only when the DMA accepted the absolute position frame.
 */
uint8_t StepMotor_SetAngle(StepMotor *motor, float angle)
{
    if (huart6.gState != HAL_UART_STATE_READY) return 0;
    float ticks = angle * (STEP_MOTOR_PULSE_PER_CIRCLE / 360.0f);
    int32_t pulse = (int32_t)(ticks + (ticks >= 0 ? 0.5f : -0.5f));

    /* 方向: Dir=00 CW, Dir=01 CCW (协议文档) */
    uint8_t dir = (pulse > 0) ? 0x00 : 0x01;
    uint32_t abs_pulse = (pulse > 0) ? (uint32_t)pulse : (uint32_t)(-pulse);

    /* FD 帧 13 字节:
     * [0]=Addr  [1]=FD   [2]=Dir   [3:4]=Speed(u16 Big-Endian)
     * [5]=Acc   [6:9]=Pulse(u32 Big-Endian)
     * [10]=PosMode(01=绝对)  [11]=Sync(00=立即)  [12]=Chk */
    motor->tx_buf[0] = motor->addr;
    motor->tx_buf[1] = 0xFD;
    motor->tx_buf[2] = dir;
    motor->tx_buf[3] = (motor->speed >> 8) & 0xFF;
    motor->tx_buf[4] = motor->speed & 0xFF;
    motor->tx_buf[5] = motor->acc;
    motor->tx_buf[6] = (abs_pulse >> 24) & 0xFF;
    motor->tx_buf[7] = (abs_pulse >> 16) & 0xFF;
    motor->tx_buf[8] = (abs_pulse >> 8) & 0xFF;
    motor->tx_buf[9] = abs_pulse & 0xFF;
    motor->tx_buf[10] = 0x01; /* absolute, including zero */
    motor->tx_buf[11] = 0x00; /* 立即执行 */
    /* Chk 由 StepMotor_SendPositionCmd 填入 */

    if (!StepMotor_SendPositionCmd(motor)) return 0;
    motor->now_angle = pulse * (360.0f / STEP_MOTOR_PULSE_PER_CIRCLE);
    return 1;
}

/**
 * @brief 电机使能/失能
 * @note  帧格式: [Addr] [F3] [AB] [Enable] [Sync] [Chk]
 */
void StepMotor_Enable(StepMotor *motor, uint8_t enable)
{
    uint8_t cmd[6];
    cmd[0] = motor->addr;
    cmd[1] = 0xF3;
    cmd[2] = 0xAB;
    cmd[3] = enable ? 0x01 : 0x00;
    cmd[4] = 0x00; /* 立即执行 */
    cmd[5] = STEP_MOTOR_CHK_DEFAULT;

    StepMotor_SendCmd(cmd, 6);
}

/**
 * @brief 立即停止电机
 * @note  帧格式: [Addr] [FE] [98] [Sync] [Chk]
 */
void StepMotor_Stop(StepMotor *motor)
{
    uint8_t cmd[5];
    cmd[0] = motor->addr;
    cmd[1] = 0xFE;
    cmd[2] = 0x98;
    cmd[3] = 0x00; /* 立即执行 */
    cmd[4] = STEP_MOTOR_CHK_DEFAULT;

    StepMotor_SendCmd(cmd, 5);
}

/**
 * @brief 设置电机转速
 */
void StepMotor_SetSpeed(StepMotor *motor, uint16_t speed)
{
    motor->speed = speed;
}

/**
 * @brief 设置电机加速度
 */
void StepMotor_SetAcc(StepMotor *motor, uint8_t acc)
{
    motor->acc = acc;
}

/**
 * @brief 当前位置清零 (硬件归零)
 * @note  帧格式: [Addr] [0A] [6D] [Chk]
 */
void StepMotor_ZeroPosition(StepMotor *motor)
{
    uint8_t cmd[4];
    cmd[0] = motor->addr;
    cmd[1] = 0x0A;
    cmd[2] = 0x6D;
    cmd[3] = STEP_MOTOR_CHK_DEFAULT;

    StepMotor_SendCmd(cmd, 4);

    /* 软件角度同步归零 */
    motor->now_angle = 0.0f;
}

/**
 * @brief 触发回零 — 回到绝对坐标零点
 * @note  帧格式: [Addr] [9A] [HomeMode=04] [Sync=00] [Chk]
 *        HomeMode=04 表示回到绝对坐标零点
 *        回零过程中电机会旋转, 完成后自动停止在零点
 */
void StepMotor_Home(StepMotor *motor)
{
    uint8_t cmd[5];
    cmd[0] = motor->addr;
    cmd[1] = 0x9A;
    cmd[2] = 0x04; /* 回到绝对坐标零点 */
    cmd[3] = 0x00; /* 立即执行 */
    cmd[4] = STEP_MOTOR_CHK_DEFAULT;

    StepMotor_SendCmd(cmd, 5);

    /* 软件角度同步归零 */
    motor->now_angle = 0.0f;
}

/* ========================================================================== *
 *  软件闭环: 读取编码器真实位置 + 闭环使能
 * ========================================================================== */

/**
 * @brief 确保驱动器处于闭环模式 (掉电保存, 只需初始化时调用一次)
 * @note  命令: [Addr] [46] [69] [Store=01] [Mode=01闭环/00开环] [Chk]
 */
void StepMotor_EnableClosedLoop(StepMotor *motor)
{
    uint8_t cmd[6];
    cmd[0] = motor->addr;
    cmd[1] = 0x46;
    cmd[2] = 0x69;
    cmd[3] = 0x01; /* Store: 掉电保存 */
    cmd[4] = 0x01; /* Mode: 01=闭环 */
    cmd[5] = STEP_MOTOR_CHK_DEFAULT;
    StepMotor_CalcXOR(cmd, 6);
    HAL_UART_Transmit(&huart6, cmd, 6, 100);
}

/**
 * @brief 读取驱动器编码器真实位置 (命令 0x36, 阻塞 ~1ms@115200)
 * @note  不要在中断中调用!
 * @return 实际角度 (°), 读取失败返回软件记录值
 */
float StepMotor_ReadPosition(StepMotor *motor)
{
    for (int attempt = 0; attempt < 3; ++attempt) {
        uint32_t to = 1000;
        while (huart6.gState != HAL_UART_STATE_READY && --to)
            ;
        if (huart6.gState != HAL_UART_STATE_READY)
            continue;
        __HAL_UART_CLEAR_OREFLAG(&huart6);
        __HAL_UART_FLUSH_DRREGISTER(&huart6);

        /* 发送读取命令: [Addr] [36] [Chk] */
        uint8_t tx[3] = {motor->addr, 0x36, STEP_MOTOR_CHK_DEFAULT};
        StepMotor_CalcXOR(tx, 3);
        if (HAL_UART_Transmit(&huart6, tx, 3, 10) != HAL_OK)
            continue;

        /* 接收应答: [Addr] [36] [Sign] [Pos_B3…B0] [Chk] = 8字节 */
        uint8_t rx[8];
        if (HAL_UART_Receive(&huart6, rx, 8, 25) != HAL_OK)
            continue;
        if (rx[0] != motor->addr || rx[1] != 0x36 || rx[2] > 1 ||
            rx[3] != 0 || rx[7] != STEP_MOTOR_CHK_DEFAULT)
            continue;
        int32_t raw = ((int32_t)rx[4] << 16) | ((int32_t)rx[5] << 8) | (int32_t)rx[6];
        if (raw > 16384) /* reject corrupt replies (outside +-90 deg) */
            continue;

        /* Sign=01 表示负角度, 即 CW 编码值递减时为负 */
        float angle = (float)raw * 360.0f / 65536.0f;
        if (rx[2] == 0x01)
            angle = -angle;
        motor->now_angle = angle;
        return angle;
    }
    return motor->now_angle;
}

/* Foreground only, balance paused. A DMA launch is not an enable ACK. */
uint8_t StepMotor_EnsureEnabled(StepMotor *motor)
{
    uint8_t query[3]={motor->addr,0x3a,0}, reply[4];
    StepMotor_CalcXOR(query,3);
    for (unsigned i=0;i<3;i++) {
        HAL_Delay(12);
        if (huart6.gState!=HAL_UART_STATE_READY) continue;
        __HAL_UART_CLEAR_OREFLAG(&huart6);
        if (HAL_UART_Transmit(&huart6,query,3,10)!=HAL_OK ||
            HAL_UART_Receive(&huart6,reply,4,15)!=HAL_OK ||
            reply[0]!=motor->addr || reply[1]!=0x3a) continue;
        uint8_t check=reply[3];
        StepMotor_CalcXOR(reply,4);
        if (check!=reply[3]) continue;
        if (reply[2]&0x0c) return 0; /* never clear protection here */
        if (reply[2]&1) return 1;
        if (i<2) StepMotor_Enable(motor,1);
    }
    return 0;
}
