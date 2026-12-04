/* For CPU1_RAM, define SD_CARD_TEST in the C2000 compiler options. */
#if defined(SD_CARD_TEST)

#include "device.h"
#include "board.h"
#include "src/drivers/ff.h"

enum {
    SD_TEST_RUNNING = 0,
    SD_TEST_PASSED = 6,
    SD_TEST_MOUNT_FAILED = 0xE1,
    SD_TEST_OPEN_FAILED,
    SD_TEST_SEEK_FAILED,
    SD_TEST_WRITE_FAILED,
    SD_TEST_SYNC_FAILED,
    SD_TEST_CLOSE_FAILED
};

volatile unsigned int g_fsStatus = SD_TEST_RUNNING;
volatile FRESULT g_fsResult = FR_OK;
volatile UINT g_bytesWritten = 0;

static FATFS fs;
static FIL file;

static unsigned int SD_testAppend(void)
{
    static const char message[] = "hola desde C2000\r\n";
    const UINT length = sizeof(message) - 1U;
    UINT written = 0;

    g_fsResult = f_mount(&fs, "0:", 1);
    if (g_fsResult != FR_OK) {
        return SD_TEST_MOUNT_FAILED;
    }

    g_fsResult = f_open(&file, "0:/test.txt", FA_OPEN_ALWAYS | FA_WRITE);
    if (g_fsResult != FR_OK) {
        return SD_TEST_OPEN_FAILED;
    }

    g_fsResult = f_lseek(&file, f_size(&file));
    if (g_fsResult != FR_OK) {
        f_close(&file);
        return SD_TEST_SEEK_FAILED;
    }

    g_fsResult = f_write(&file, message, length, &written);
    g_bytesWritten = written;
    if (g_fsResult != FR_OK || written != length) {
        f_close(&file);
        return SD_TEST_WRITE_FAILED;
    }

    g_fsResult = f_sync(&file);
    if (g_fsResult != FR_OK) {
        f_close(&file);
        return SD_TEST_SYNC_FAILED;
    }

    g_fsResult = f_close(&file);
    return g_fsResult == FR_OK ? SD_TEST_PASSED : SD_TEST_CLOSE_FAILED;
}

int main(void)
{
    Device_init();
    Device_initGPIO();
    Interrupt_initModule();
    Interrupt_initVectorTable();
    Board_init();

    g_fsStatus = SD_testAppend();
    for (;;) {
        __asm(" NOP");
    }
}

#endif /* SD_CARD_TEST */
