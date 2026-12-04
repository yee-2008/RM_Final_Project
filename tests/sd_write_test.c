#include <assert.h>
#include "ff_gen_drv.h"
#include "bsp_driver_sd.h"

extern DRESULT SD_write(BYTE lun, const BYTE *buff, DWORD sector, UINT count);

enum { READY, BUSY_THEN_READY, STUCK_BUSY };

static uint32_t tick;
static uint32_t state_calls;
static uint32_t write_timeout;
static int state_mode;

uint32_t HAL_GetTick(void)
{
    return tick++;
}

uint8_t BSP_SD_Init(void) { return MSD_OK; }
uint8_t BSP_SD_ReadBlocks(uint32_t *pData, uint32_t addr, uint32_t count, uint32_t timeout)
{
    (void)pData; (void)addr; (void)count; (void)timeout;
    return MSD_OK;
}
uint8_t BSP_SD_WriteBlocks(uint32_t *pData, uint32_t addr, uint32_t count, uint32_t timeout)
{
    (void)pData; (void)addr; (void)count;
    write_timeout = timeout;
    return MSD_OK;
}
uint8_t BSP_SD_GetCardState(void)
{
    ++state_calls;
    if (state_mode == READY) return SD_TRANSFER_OK;
    if (state_mode == BUSY_THEN_READY && state_calls > 3) return SD_TRANSFER_OK;
    return SD_TRANSFER_BUSY;
}

static void reset(int mode, uint32_t start_tick)
{
    tick = start_tick;
    state_calls = 0;
    write_timeout = 0;
    state_mode = mode;
}

int main(void)
{
    const BYTE data[512] = {0};

    reset(STUCK_BUSY, 0);
    assert(SD_write(0, data, 12, 1) == RES_ERROR);
    assert(write_timeout == 1000U && state_calls == 1000U && tick == 1001U);

    reset(STUCK_BUSY, UINT32_MAX - 2U);
    assert(SD_write(0, data, 12, 1) == RES_ERROR);
    assert(write_timeout == 1000U && state_calls == 1000U);
    assert(tick == 998U); /* Unsigned elapsed ticks still time out across wrap. */

    reset(BUSY_THEN_READY, 0);
    assert(SD_write(0, data, 12, 1) == RES_OK);
    assert(write_timeout == 1000U && state_calls == 4U && tick == 4U);
    return 0;
}
