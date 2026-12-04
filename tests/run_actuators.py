"""Check motor EN/direction ordering with a small register-level HAL stub."""
import subprocess
import tempfile
from pathlib import Path

with tempfile.TemporaryDirectory() as tmp:
    path = Path(tmp)
    (path / "stm32f4xx_hal.h").write_text("""
#include <stdint.h>
typedef struct { uint32_t ARR, CCR1, CCR2, CCR3, CCR4, CCMR1, CCMR2; } TIM_TypeDef;
typedef struct { TIM_TypeDef *Instance; } TIM_HandleTypeDef;
typedef struct { uint32_t ODR; } GPIO_TypeDef;
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
#define TIM_CHANNEL_1 0U
#define TIM_CHANNEL_2 4U
#define TIM_CHANNEL_3 8U
#define TIM_CHANNEL_4 12U
#define TIM_CCMR1_OC1PE (1U << 3)
#define TIM_CCMR1_OC2PE (1U << 11)
#define TIM_CCMR2_OC3PE (1U << 3)
#define TIM_CCMR2_OC4PE (1U << 11)
#define __HAL_TIM_DISABLE_OCxPRELOAD(t, c) do { \\
  if ((c) == TIM_CHANNEL_1) (t)->Instance->CCMR1 &= ~TIM_CCMR1_OC1PE; \\
  else if ((c) == TIM_CHANNEL_2) (t)->Instance->CCMR1 &= ~TIM_CCMR1_OC2PE; \\
  else if ((c) == TIM_CHANNEL_3) (t)->Instance->CCMR2 &= ~TIM_CCMR2_OC3PE; \\
  else (t)->Instance->CCMR2 &= ~TIM_CCMR2_OC4PE; \\
} while (0)
#define __HAL_TIM_SET_COMPARE(t, c, v) do { \\
  if ((c) == TIM_CHANNEL_1) (t)->Instance->CCR1 = (v); \\
  else if ((c) == TIM_CHANNEL_2) (t)->Instance->CCR2 = (v); \\
  else if ((c) == TIM_CHANNEL_3) (t)->Instance->CCR3 = (v); \\
  else (t)->Instance->CCR4 = (v); \\
} while (0)
#define __HAL_TIM_GET_AUTORELOAD(t) ((t)->Instance->ARR)
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *, uint32_t);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *, uint16_t);
void HAL_GPIO_WritePin(GPIO_TypeDef *, uint16_t, GPIO_PinState);
""")
    exe = path / "actuators_test.exe"
    subprocess.run(["gcc", "-std=c99", "-Wall", "-Wextra", "-Werror",
                    "-I", str(path), "-I.", "actuators.c", "tests/actuators_test.c",
                    "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
