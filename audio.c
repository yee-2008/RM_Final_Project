#include "audio.h"
#include "fatfs.h"
#include "i2s.h"
#include "sd_diskio.h"
#include <string.h>

#define HALF_SAMPLES (AUDIO_BUFFER_SIZE / 2)
#define HALF_BYTES (HALF_SAMPLES * sizeof(int16_t))

enum { SLOT_FREE, SLOT_FILLING, SLOT_READY };

static FIL file;
static DWORD audio_end;
static int16_t audio_buffer[AUDIO_BUFFER_SIZE];
static int16_t queued[2][HALF_SAMPLES];
static volatile uint8_t slot_state[2];
static uint8_t write_slot;
static uint8_t read_slot;
static volatile uint8_t audio_ready;
static volatile uint8_t dma_fault;
static uint8_t dma_started;
static uint8_t dma_paused;
static uint8_t file_open;

static uint32_t ReadLE32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* 循环播放时回到 44 字节 WAV 头之后，继续填满同一半缓冲。 */
static int ReadAudio(int16_t *buffer)
{
    UINT done = 0;
    while (done < HALF_BYTES) {
        UINT count = 0;
        UINT request = HALF_BYTES - done;
        DWORD remaining = audio_end - f_tell(&file);
        if (remaining == 0) {
            if (f_lseek(&file, 44) != FR_OK) return 0;
            remaining = audio_end - 44;
        }
        if (request > remaining) request = (UINT)remaining;
        if (f_read(&file, (uint8_t *)buffer + done, request, &count) != FR_OK || count != request) return 0;
        done += count;
    }
    return 1;
}

static void reset_audio(void)
{
    dma_fault = 0U;
    if (dma_started) (void)HAL_I2S_DMAStop(&hi2s2);
    dma_started = 0U;
    dma_paused = 0U;
    audio_ready = 0U;
    if (file_open) {
        (void)f_close(&file);
        file_open = 0U;
    }
    slot_state[0] = SLOT_FREE;
    slot_state[1] = SLOT_FREE;
    write_slot = 0U;
    read_slot = 0U;
    memset(audio_buffer, 0, sizeof audio_buffer);
    memset(queued, 0, sizeof queued);
}

static int load_audio(void)
{
    /* TF 卡根目录的 a.wav 使用标准 44 字节头、44.1 kHz/16 位双声道 PCM。 */
    uint8_t header[44];
    UINT count;
    DWORD data_size;
    /* FatFs caches a successful disk_initialize, so force card detection on retry. */
    if (retSD != 0 || (SD_Driver.disk_initialize(0) & STA_NOINIT) ||
        f_mount(&SDFatFS, SDPath, 1) != FR_OK ||
        f_open(&file, "0:/a.wav", FA_READ) != FR_OK) goto failed;
    file_open = 1U;
    if (f_read(&file, header, sizeof header, &count) != FR_OK || count != sizeof header ||
        memcmp(header, "RIFF", 4) || memcmp(header + 8, "WAVEfmt ", 8) ||
        ReadLE32(header + 16) != 16 || header[20] != 1 || header[21] != 0 ||
        header[22] != 2 || header[23] != 0 || ReadLE32(header + 24) != 44100 ||
        header[34] != 16 || header[35] != 0 || memcmp(header + 36, "data", 4)) goto failed;
    data_size = ReadLE32(header + 40);
    DWORD file_size = f_size(&file);
    if (file_size < 44 || data_size == 0 || data_size % 4 != 0 ||
        data_size > file_size - 44) goto failed;
    audio_end = 44 + data_size;
    if (!ReadAudio(audio_buffer) ||
        !ReadAudio(audio_buffer + HALF_SAMPLES)) goto failed;
    audio_ready = 1;
    return 1;

failed:
    reset_audio();
    return 0;
}

void AudioInit(void)
{
    reset_audio();
    (void)load_audio();
}

/* 主循环读 TF 卡并填队列，DMA 中断只从队列拷贝。 */
void Audio_Service(void)
{
    if (dma_fault) reset_audio();
    if (!audio_ready) return;
    uint8_t slot = write_slot;
    if (slot_state[slot] != SLOT_FREE) return;
    slot_state[slot] = SLOT_FILLING;
    if (!ReadAudio(queued[slot])) {
        reset_audio();
        return;
    }
    /* 先写完整的采样数据，再通知 DMA 回调这里有新数据。 */
    __DMB();
    slot_state[slot] = SLOT_READY;
    write_slot ^= 1;
}

void StartPlay(void)
{
    if (dma_fault) reset_audio();
    if (!audio_ready && !load_audio()) return;
    if (!dma_started) {
        if (HAL_I2S_Transmit_DMA(&hi2s2, (uint16_t *)audio_buffer,
                                 AUDIO_BUFFER_SIZE) == HAL_OK) dma_started = 1U;
        else reset_audio();
    } else if (dma_paused) {
        if (HAL_I2S_DMAResume(&hi2s2) == HAL_OK) dma_paused = 0U;
        else reset_audio();
    }
}

void EndPlay(void)
{
    if (dma_fault) reset_audio();
    if (dma_started && !dma_paused) {
        if (HAL_I2S_DMAPause(&hi2s2) == HAL_OK) dma_paused = 1U;
        else reset_audio();
    }
}

static void FillReleasedHalf(int16_t *buffer)
{
    uint8_t slot = read_slot;
    if (slot_state[slot] == SLOT_READY) {
        __DMB();
        memcpy(buffer, queued[slot], HALF_BYTES);
        slot_state[slot] = SLOT_FREE;
        read_slot ^= 1;
    } else {
        /* 读卡来不及供数时补静音，避免重复播放旧样本。 */
        memset(buffer, 0, HALF_BYTES);
    }
}

void HAL_I2S_TxHalfCpltCallback(I2S_HandleTypeDef *hi2s)
{
    if (hi2s->Instance == SPI2) FillReleasedHalf(audio_buffer);
}

void HAL_I2S_TxCpltCallback(I2S_HandleTypeDef *hi2s)
{
    if (hi2s->Instance == SPI2) FillReleasedHalf(audio_buffer + HALF_SAMPLES);
}

void HAL_I2S_ErrorCallback(I2S_HandleTypeDef *hi2s)
{
    /* File and DMA recovery belongs to the foreground. */
    if (hi2s->Instance == SPI2) dma_fault = 1U;
}
