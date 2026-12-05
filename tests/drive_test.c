#include "drive.h"
#include "main_template.h"
#include "wheel.h"
#include <assert.h>
#include <math.h>

static uint32_t now;
static int32_t duty[DRIVE_WHEEL_COUNT];
static USART_TypeDef uart_regs;
static UART_HandleTypeDef uart = { &uart_regs };
static int fail_channel = -1;
static unsigned stopped_channels;

uint32_t HAL_GetTick(void) { return now; }

HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *timer, uint32_t channel)
{
    (void)timer;
    stopped_channels |= 1U << channel;
    return HAL_OK;
}

HAL_StatusTypeDef MotorDriver_Start(const MotorDriver *motor)
{
    return (int)motor->channel == fail_channel ? HAL_ERROR : HAL_OK;
}

void MotorDriver_SetDuty(const MotorDriver *motor, int32_t value)
{
    duty[motor->channel] = value;
}

static void Send(const char *frame)
{
    while (*frame) {
        uart_regs.SR = USART_SR_RXNE;
        uart_regs.DR = (uint8_t)*frame++;
        App_PollBluetooth(&uart);
    }
}

static void TickAfter(uint32_t delay_ms)
{
    now += delay_ms;
    App_Loop();
}

static void ExpectDuty(int32_t fl, int32_t fr, int32_t rl, int32_t rr)
{
    assert(duty[0] == fl && duty[1] == fr && duty[2] == rl && duty[3] == rr);
}

int main(void)
{
    GPIO_TypeDef gpio = {0};
    TIM_HandleTypeDef timer = {0};
    MotorDriver motors[DRIVE_WHEEL_COUNT];
    for (unsigned i = 0; i < DRIVE_WHEEL_COUNT; ++i) {
        motors[i] = (MotorDriver){&timer, i, &gpio, 1, &gpio, 2};
    }
    assert(Motor_Init(motors, 2.5f, 300, 0) == HAL_ERROR);
    fail_channel = 2;
    assert(Motor_Init(motors, 2.5f, 300, 500) == HAL_ERROR && stopped_channels == 3U);
    fail_channel = -1;
    assert(Motor_Init(motors, 2.5f, 300, 500) == HAL_OK);
    Wheel_Data = (Wheel_DataTypedef){190, 202, 40, 1};
    App_Init(250);

    Send("M,100,0,0,-");
    TickAfter(10);
    ExpectDuty(0, 0, 0, 0);
    Send("\n");
    TickAfter(10);
    ExpectDuty(300, 300, 300, 300);

    Send("M,100,50,0,-\n");
    TickAfter(10);
    ExpectDuty(300, 100, 100, 300);

    /* A left strafe would reverse two wheels. Hold the whole chassis off first. */
    Send("M,0,100,0,-\n");
    TickAfter(10);
    ExpectDuty(0, 0, 0, 0);
    for (unsigned i = 0; i < 4; ++i) {
        Send("M,0,100,0,-\n");
        TickAfter(100);
        ExpectDuty(0, 0, 0, 0);
    }
    Send("M,0,100,0,-\n");
    TickAfter(100);
    ExpectDuty(300, -300, -300, 300);

    TickAfter(150); /* The last frame is now 250 ms old. */
    ExpectDuty(0, 0, 0, 0);
    Send("M,0,100,0,-\n");
    TickAfter(10);
    ExpectDuty(300, -300, -300, 300);
    Send("S\n");
    TickAfter(10);
    ExpectDuty(0, 0, 0, 0);

    Send("A\n"); /* The standard firmware has line tracking disabled. */
    TickAfter(10);
    ExpectDuty(0, 0, 0, 0);

    FL_AngleVelDes = NAN;
    Motor_ApplyWheelTargets();
    ExpectDuty(0, 0, 0, 0);
    return 0;
}
