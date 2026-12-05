"""Build the audio recovery test against small FatFs and I2S fakes."""
import subprocess
import tempfile
from pathlib import Path

with tempfile.TemporaryDirectory() as temp:
    path = Path(temp)
    (path / "stm32f4xx_hal.h").write_text("""
#include <stdint.h>
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
uint32_t HAL_GetTick(void);
#define __DMB() ((void)0)
""")
    (path / "fatfs.h").write_text("""
#ifndef MOCK_FATFS_H
#define MOCK_FATFS_H
#include <stdint.h>
typedef uint8_t BYTE; typedef uint32_t UINT; typedef uint32_t DWORD;
typedef enum { FR_OK, FR_DISK_ERR } FRESULT;
typedef struct { DWORD offset; } FIL; typedef struct { int unused; } FATFS;
extern FATFS SDFatFS; extern char SDPath[]; extern int retSD;
#define FA_READ 1
FRESULT f_mount(FATFS *, const char *, BYTE); FRESULT f_open(FIL *, const char *, BYTE);
FRESULT f_close(FIL *); FRESULT f_read(FIL *, void *, UINT, UINT *);
DWORD f_tell(FIL *); DWORD f_size(FIL *); FRESULT f_lseek(FIL *, DWORD);
#endif
""")
    (path / "i2s.h").write_text("""
#include "stm32f4xx_hal.h"
typedef struct { void *Instance; } I2S_HandleTypeDef; extern I2S_HandleTypeDef hi2s2;
extern char spi2;
#define SPI2 (&spi2)
HAL_StatusTypeDef HAL_I2S_Transmit_DMA(I2S_HandleTypeDef *, uint16_t *, uint16_t);
HAL_StatusTypeDef HAL_I2S_DMAPause(I2S_HandleTypeDef *);
HAL_StatusTypeDef HAL_I2S_DMAResume(I2S_HandleTypeDef *);
HAL_StatusTypeDef HAL_I2S_DMAStop(I2S_HandleTypeDef *);
void HAL_I2S_ErrorCallback(I2S_HandleTypeDef *);
""")
    (path / "sd_diskio.h").write_text("""
#ifndef MOCK_SD_DISKIO_H
#define MOCK_SD_DISKIO_H
#include "fatfs.h"
typedef BYTE DSTATUS;
typedef struct { DSTATUS (*disk_initialize)(BYTE); } Diskio_drvTypeDef;
extern const Diskio_drvTypeDef SD_Driver;
#define STA_NOINIT 1
#endif
""")
    (path / "fakes.c").write_text("""
#include "fatfs.h"
#include "i2s.h"
#include "sd_diskio.h"
FATFS SDFatFS; char SDPath[] = "0:"; int retSD;
char spi2; I2S_HandleTypeDef hi2s2 = {&spi2};
unsigned sd_init_count;
static DSTATUS initialize(BYTE lun) { (void)lun; ++sd_init_count; return 0; }
const Diskio_drvTypeDef SD_Driver = {initialize};
""")
    exe = path / "audio_test.exe"
    subprocess.run(["gcc", "-std=c99", "-Wall", "-Wextra", "-Werror",
                    "-I" + temp, "-I.", "audio.c", "remote.c", "remote_frame.c", "tests/audio_test.c",
                    str(path / "fakes.c"), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
