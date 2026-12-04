#include <assert.h>
#include "actuators.h"

static uint32_t starts;
static uint32_t direction_writes;
static TIM_TypeDef registers;

uint32_t HAL_GetTick(void) { return 0U; }
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{
    (void)timer;
    (void)channel;
    ++starts;
    return HAL_OK;
}
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    return (port->ODR & pin) ? GPIO_PIN_SET : GPIO_PIN_RESET;
}
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState value)
{
    assert(registers.CCR1 == 0U); /* EN must be physically low before IN1/IN2 changes. */
    ++direction_writes;
    if (value == GPIO_PIN_SET) port->ODR |= pin;
    else port->ODR &= ~pin;
}

int main(void)
{
    GPIO_TypeDef in1 = {0}, in2 = {0};
    registers.ARR = 1000;
    TIM_HandleTypeDef timer_handle = {&registers};
    MotorDriver motor = {&timer_handle, TIM_CHANNEL_1, &in1, 1, &in2, 2};

    assert(MotorDriver_Start(&motor) == HAL_OK);
    assert(starts == 1U && registers.CCR1 == 0U);
    assert((registers.CCMR1 & TIM_CCMR1_OC1PE) == 0U);

    MotorDriver_SetDuty(&motor, 500);
    assert(registers.CCR1 == 500U);
    uint32_t writes = direction_writes;
    MotorDriver_SetDuty(&motor, 300);
    assert(registers.CCR1 == 300U && direction_writes == writes);

    MotorDriver_SetDuty(&motor, -500);
    assert(registers.CCR1 == 500U);
    assert((in1.ODR & 1U) == 0U && (in2.ODR & 2U) != 0U);
    MotorDriver_SetDuty(&motor, 0);
    assert(registers.CCR1 == 0U);
    assert((in1.ODR & 1U) == 0U && (in2.ODR & 2U) == 0U);
    return 0;
}
