#include "audio.h"
#include "fatfs.h"
#include "i2s.h"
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
static uint8_t dma_started;
static uint8_t dma_paused;

static uint32_t ReadLE32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* Only the standard 44-byte PCM WAV header is supported. */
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

void AudioInit(void)
{
    uint8_t header[44];
    UINT count;
    DWORD data_size;
    if (retSD != 0 || f_mount(&SDFatFS, SDPath, 1) != FR_OK ||
        f_open(&file, "0:/a.wav", FA_READ) != FR_OK) return;
    if (f_read(&file, header, sizeof header, &count) != FR_OK || count != sizeof header ||
        memcmp(header, "RIFF", 4) || memcmp(header + 8, "WAVEfmt ", 8) ||
        ReadLE32(header + 16) != 16 || header[20] != 1 || header[21] != 0 ||
        header[22] != 2 || header[23] != 0 || ReadLE32(header + 24) != 44100 ||
        header[34] != 16 || header[35] != 0 || memcmp(header + 36, "data", 4)) {
        f_close(&file);
        return;
    }
    data_size = ReadLE32(header + 40);
    if (data_size == 0 || data_size % 4 != 0 || data_size > f_size(&file) - 44) {
        f_close(&file);
        return;
    }
    audio_end = 44 + data_size;
    if (!ReadAudio(audio_buffer) ||
        !ReadAudio(audio_buffer + HALF_SAMPLES)) {
        f_close(&file);
        return;
    }
    audio_ready = 1;
}

/* Call only from the foreground, never from an interrupt. */
void Audio_Service(void)
{
    uint8_t slot = write_slot;
    if (!audio_ready || slot_state[slot] != SLOT_FREE) return;
    slot_state[slot] = SLOT_FILLING;
    if (!ReadAudio(queued[slot])) {
        audio_ready = 0;
        slot_state[slot] = SLOT_FREE;
        return;
    }
    __DMB();
    slot_state[slot] = SLOT_READY;
    write_slot ^= 1;
}

void StartPlay(void)
{
    if (!audio_ready) return;
    if (!dma_started) {
        if (HAL_I2S_Transmit_DMA(&hi2s2, (uint16_t *)audio_buffer,
                                 AUDIO_BUFFER_SIZE) == HAL_OK) dma_started = 1;
    } else if (dma_paused && HAL_I2S_DMAResume(&hi2s2) == HAL_OK) {
        dma_paused = 0;
    }
}

void EndPlay(void)
{
    if (dma_started && !dma_paused && HAL_I2S_DMAPause(&hi2s2) == HAL_OK)
        dma_paused = 1;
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
