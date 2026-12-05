#include "audio.h"
#include "fatfs.h"
#include "i2s.h"
#include "remote_frame.h"

#include <assert.h>
#include <string.h>

static uint32_t now_ms;
static unsigned open_count;
static unsigned close_count;
static unsigned read_count;
static unsigned fail_read_at;
static int fail_open;
static unsigned start_count;
static unsigned pause_count;
static unsigned resume_count;
static unsigned stop_count;
extern unsigned sd_init_count;
static FIL mock_file;
static uint8_t wav[44 + 32768];
static uint32_t last_audio_request;

static void send_audio_play(void)
{
    RemoteFrame_Byte('P', 100U);
    RemoteFrame_Byte('\n', 100U);
    uint32_t request = RemoteFrame_AudioRequestSequence();
    if (request != last_audio_request) {
        last_audio_request = request;
        if (RemoteFrame_AudioPlayingRequested()) StartPlay();
    }
}

uint32_t HAL_GetTick(void) { return now_ms; }
FRESULT f_mount(FATFS *fs, const char *path, BYTE opt) { (void)fs; (void)path; (void)opt; return FR_OK; }
FRESULT f_open(FIL *file, const char *path, BYTE mode) { (void)path; (void)mode; ++open_count; if (fail_open) return FR_DISK_ERR; *file = mock_file; return FR_OK; }
FRESULT f_close(FIL *file) { (void)file; ++close_count; return FR_OK; }
FRESULT f_read(FIL *file, void *buffer, UINT bytes, UINT *read) {
    (void)file;
    ++read_count;
    if (read_count == fail_read_at) { *read = 0; return FR_DISK_ERR; }
    DWORD offset = file->offset;
    if (offset + bytes > sizeof wav) bytes = sizeof wav - offset;
    memcpy(buffer, wav + offset, bytes);
    file->offset += bytes;
    *read = bytes;
    return FR_OK;
}
DWORD f_tell(FIL *file) { return file->offset; }
DWORD f_size(FIL *file) { (void)file; return sizeof wav; }
FRESULT f_lseek(FIL *file, DWORD offset) { file->offset = offset; return FR_OK; }
HAL_StatusTypeDef HAL_I2S_Transmit_DMA(I2S_HandleTypeDef *i2s, uint16_t *data, uint16_t size) {
    (void)i2s; (void)data; (void)size; ++start_count; return HAL_OK;
}
HAL_StatusTypeDef HAL_I2S_DMAPause(I2S_HandleTypeDef *i2s) { (void)i2s; ++pause_count; return HAL_OK; }
HAL_StatusTypeDef HAL_I2S_DMAResume(I2S_HandleTypeDef *i2s) { (void)i2s; ++resume_count; return HAL_OK; }
HAL_StatusTypeDef HAL_I2S_DMAStop(I2S_HandleTypeDef *i2s) { (void)i2s; ++stop_count; return HAL_OK; }

int main(void) {
    memcpy(wav, "RIFF", 4);
    memcpy(wav + 8, "WAVEfmt ", 8);
    wav[16] = 16; wav[20] = 1; wav[22] = 2;
    wav[24] = 0x44; wav[25] = 0xac;
    wav[34] = 16; memcpy(wav + 36, "data", 4);
    wav[40] = 0; wav[41] = 0x80;
    mock_file.offset = 0;
    last_audio_request = RemoteFrame_AudioRequestSequence();

    fail_open = 1;
    AudioInit();
    assert(open_count == 1 && sd_init_count == 1);
    send_audio_play();
    assert(open_count == 2 && sd_init_count == 2 && start_count == 0);
    Audio_Service(); Audio_Service(); Audio_Service();
    assert(open_count == 2 && sd_init_count == 2);
    fail_open = 0;
    send_audio_play();
    assert(open_count == 3 && sd_init_count == 3 && start_count == 1);
    EndPlay();
    StartPlay();
    assert(pause_count == 1 && resume_count == 1 && start_count == 1);

    fail_read_at = read_count + 1;
    Audio_Service();
    assert(stop_count == 1);
    assert(close_count == 1);
    unsigned opens_after_failure = open_count;
    unsigned inits_after_failure = sd_init_count;
    Audio_Service(); Audio_Service(); Audio_Service();
    assert(open_count == opens_after_failure && sd_init_count == inits_after_failure);

    send_audio_play();
    assert(open_count == opens_after_failure + 1 && sd_init_count == inits_after_failure + 1);
    assert(start_count == 2);
    EndPlay();
    assert(pause_count == 2);
    StartPlay();
    assert(resume_count == 2 && start_count == 2);

    HAL_I2S_ErrorCallback(&hi2s2);
    Audio_Service();
    assert(stop_count == 2 && close_count == 2);
    send_audio_play();
    assert(start_count == 3);
    HAL_I2S_ErrorCallback(&hi2s2);
    send_audio_play();
    assert(stop_count == 3 && start_count == 4);

    return 0;
}
