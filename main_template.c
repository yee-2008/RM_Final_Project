/* The C1 board serializes receive and control interrupts at equal priority. */
#include "main.h"
#include "main_template.h"

#include "wheel.h"
#include "drive.h"
#include "remote.h"
#include "remote_frame.h"
#include "c1_settings.h"

#if C1_ENABLE_LINE
#include "orient.h"
static uint8_t in_auto;
#endif
#if C1_ENABLE_ARM
#include "arm.h"
#endif
static uint32_t last_control_ms;

void App_Init(uint32_t remote_timeout_ms)
{
    Remote_Init(remote_timeout_ms);
    RemoteFrame_Reset();
#if C1_ENABLE_LINE
    in_auto = 0U;
#endif
    last_control_ms = HAL_GetTick();
    Motor_Stop();
}

/* Drain one receive event on the dedicated Bluetooth UART. */
void App_PollBluetooth(UART_HandleTypeDef *bluetooth)
{
    static int discard_line;
    uint32_t status = bluetooth->Instance->SR;
    if (status & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) {
        /* STM32F4 clears receive errors with an SR read followed by a DR read. */
        (void)bluetooth->Instance->DR;
        RemoteFrame_Reset();
        discard_line = 1;
    } else if (status & USART_SR_RXNE) {
        uint8_t byte = (uint8_t)bluetooth->Instance->DR;
        if (discard_line) {
            if (byte == '\n') discard_line = 0;
        } else {
            RemoteFrame_Byte(byte, HAL_GetTick());
        }
    }

}

/* SysTick 调用此入口，每 10 ms 更新一次控制。 */
void App_Loop(void)
{
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - last_control_ms) < 10U) {
        return;
    }
    last_control_ms = now;

    DriveCommand command = {0};
#if C1_ENABLE_ARM
    ArmAction arm_action;
    int live = Remote_ReadWithArm(now, &command, &arm_action);
#else
    int live = Remote_Read(now, &command);
#endif
#if C1_ENABLE_LINE
    if (live && command.mode == AUTO) {
        if (!in_auto) OrientInit();
        in_auto = 1U;
        /* Keep AUTO latched at END/LOSE until the operator leaves AUTO. */
        if (orient_state != END && orient_state != LOSE) {
            autoControl();
        }
        if (orient_state == END || orient_state == LOSE) Motor_Stop();
        else Motor_ApplyWheelTargets();
        return;
    }
    in_auto = 0U;
#endif
    if (!live || command.mode != MANUAL) {
        Motor_Stop();
        return;
    }

#if C1_ENABLE_ARM
    Arm_Tick(arm_action);
#endif
    Robot_To_Wheel(command.vx_mm_s, command.vy_mm_s, command.yaw_deg_s);
    Motor_ApplyWheelTargets();
}
