"""Fault-inject the actual FatFs SD_write driver with a host HAL/BSP."""
import subprocess
import tempfile
from pathlib import Path

root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory() as tmp:
    path = Path(tmp)
    (path / "stm32f4xx_hal.h").write_text("""
#ifndef MOCK_STM32F4XX_HAL_H
#define MOCK_STM32F4XX_HAL_H
#include <stdint.h>
typedef struct { int unused; } GPIO_TypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
typedef struct { uint32_t LogBlockNbr, LogBlockSize; } HAL_SD_CardInfoTypeDef;
uint32_t HAL_GetTick(void);
#endif
""")
    (path / "main.h").write_text("""
#include "stm32f4xx_hal.h"
#define SD_DETECT_Pin GPIO_PIN_6
#define SD_DETECT_GPIO_Port GPIOE
extern GPIO_TypeDef *GPIOE;
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *, uint16_t);
""")
    (path / "ff_gen_drv.h").write_text("""
#include <stdint.h>
typedef uint8_t BYTE, DSTATUS;
typedef uint32_t UINT, DWORD;
typedef enum { RES_OK, RES_ERROR, RES_WRPRT, RES_NOTRDY, RES_PARERR } DRESULT;
#define _USE_WRITE 1
#define _USE_IOCTL 0
#define STA_NOINIT 1U
typedef struct {
    DSTATUS (*initialize)(BYTE);
    DSTATUS (*status)(BYTE);
    DRESULT (*read)(BYTE, BYTE *, DWORD, UINT);
    DRESULT (*write)(BYTE, const BYTE *, DWORD, UINT);
} Diskio_drvTypeDef;
""")
    exe = path / "sd_write_test.exe"
    source = root / "firmware/cubemx/FATFS/Target/sd_diskio.c"
    subprocess.run([
        "gcc", "-std=c99", "-Wall", "-Wextra", "-Werror",
        "-Wno-unused-parameter", "-I" + str(path),
        "-I" + str(root / "firmware/cubemx/FATFS/Target"),
        str(source), str(root / "tests/sd_write_test.c"), "-o", str(exe),
    ], check=True)
    subprocess.run([str(exe)], check=True)
print("SD_write fault-injection cases passed.")
