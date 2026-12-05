"""Verify UART-to-PWM manual driving without encoders."""
import subprocess
import tempfile
from pathlib import Path

with tempfile.TemporaryDirectory() as tmp:
    path = Path(tmp)
    (path / "stm32f4xx_hal.h").write_text("""
#pragma once
#include <stdint.h>
#include <stddef.h>
typedef struct { int unused; } TIM_HandleTypeDef;
typedef struct { int unused; } GPIO_TypeDef;
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
typedef struct { uint32_t SR, DR; } USART_TypeDef;
typedef struct { USART_TypeDef *Instance; } UART_HandleTypeDef;
#define USART_SR_PE 1
#define USART_SR_FE 2
#define USART_SR_NE 4
#define USART_SR_ORE 8
#define USART_SR_RXNE 32
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *, uint32_t);
""")
    (path / "main.h").write_text('#include "stm32f4xx_hal.h"\n')
    (path / "c1_settings.h").write_text("#define C1_ENABLE_ARM 0\n#define C1_ENABLE_LINE 0\n")
    exe = path / "drive_test.exe"
    subprocess.run(["gcc", "-std=c99", "-Wall", "-Wextra", "-Werror",
                    "-I.", "-I" + tmp, "drive.c", "Mecanum.c", "main_template.c",
                    "remote.c", "remote_frame.c", "tests/drive_test.c",
                    "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
