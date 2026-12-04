#if !defined(SD_CARD_TEST)

/*
 * bq_test.c
 *
 * BQ79600 / BQ79616 driver test.
 *
 * Configuration:
 * - One BQ79600 bridge.
 * - TOTALBOARDS - 1 BQ79616 devices.
 * - Fourteen cell channels per BQ79616.
 * - Eight assumed NTC inputs per BQ79616.
 * - Panasonic ERT-J1VG103GA NTC.
 * - 10 kOhm pull-up resistor.
 *
 * IMPORTANT:
 * - Exclude the application main.c from the build.
 * - Verify UART_BASE and TEST_UART_USE_FIFO in board.h / board.c.
 * - Verify the GPIO and thermistor connections before testing.
 * - The current BQ driver contains blocking waits without timeouts.
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <math.h>

#include "driverlib.h"
#include "device.h"
#include "board.h"

#include "bq79616.h"
#include "bq79600.h"


/* ============================================================
 * UART CONFIGURATION
 * ============================================================
 *
 * Confirm UART_BASE in the generated board.h.
 *
 * Set TEST_UART_USE_FIFO to match the SCI configuration:
 *
 * 0U = SCI FIFO disabled
 * 1U = SCI FIFO enabled
 *
 * This refers to the UART SCI FIFO, not the SPI FIFO.
 */

#define TEST_UART_BASE          UART_BASE
#define TEST_UART_USE_FIFO      0U


/* ============================================================
 * TEST CONFIGURATION
 * ============================================================
 */

#define TEST_BQ_COUNT           (TOTALBOARDS - 1U)
#define TEST_CELL_COUNT         14U
#define TEST_TEMP_INPUT_COUNT   8U

#define TEST_CELL_DATA_BYTES    (TEST_CELL_COUNT * 2U)
#define TEST_CELL_FRAME_BYTES   (TEST_CELL_DATA_BYTES + 6U)

#define TEST_BQ_SPI_RDY_PIN     224U
#define TEST_BQ_READ_TIMEOUT_US 10000UL


/* ============================================================
 * BQ REGISTER ADDRESSES
 * ============================================================
 */

#define TEST_ACTIVE_CELL_ADDR   0x0003U

#define TEST_GPIO_CONF1_ADDR    0x000EU
#define TEST_GPIO_CONF2_ADDR    0x000FU
#define TEST_GPIO_CONF3_ADDR    0x0010U
#define TEST_GPIO_CONF4_ADDR    0x0011U

#define TEST_DIR0_ADDR_REG      0x0306U
#define TEST_CONTROL1_ADDR      0x0309U
#define TEST_CONTROL2_ADDR      0x030AU
#define TEST_ADC_CTRL1_ADDR     0x030DU

#define TEST_ADC_STAT1_ADDR     0x0527U

#define TEST_BRIDGE_DEV_CONF1   0x2001U

#define TEST_TSREF_HI           0x058CU
#define TEST_GPIO1_HI           0x058EU

/*
 * The TI example reads active cell channels in descending
 * register order. For 14 channels, start at VCELL14_HI.
 */
#define TEST_VCELL14_HI         (VCELL16_HI + 4U)

#define TEST_ADC_MAIN_READY     0x01U


/* ============================================================
 * THERMISTOR PARAMETERS
 * ============================================================
 */

#define TEST_NTC_PULLUP_OHMS    10000.0f
#define TEST_NTC_R25_OHMS       10000.0f
#define TEST_NTC_BETA_K          3435.0f
#define TEST_NTC_T25_K            298.15f

#define TEST_GPIO_LSB_VOLTS       0.00015259f
#define TEST_TSREF_LSB_VOLTS      0.00016954f


/* ============================================================
 * UART FUNCTIONS
 * ============================================================
 */

static void Test_UART_SendChar(uint16_t character)
{
#if TEST_UART_USE_FIFO
    SCI_writeCharBlockingFIFO(TEST_UART_BASE, character);
#else
    SCI_writeCharBlockingNonFIFO(TEST_UART_BASE, character);
#endif
}


static void Test_UART_Print(const char *text)
{
    while (*text != '\0')
    {
        Test_UART_SendChar((uint16_t)*text);
        text++;
    }
}


static void Test_UART_PrintHex8(uint16_t value)
{
    const char hexDigits[] = "0123456789ABCDEF";

    value &= 0x00FFU;

    Test_UART_SendChar(
        (uint16_t)hexDigits[(value >> 4U) & 0x0FU]
    );

    Test_UART_SendChar(
        (uint16_t)hexDigits[value & 0x0FU]
    );
}


static void Test_UART_PrintHex16(uint16_t value)
{
    Test_UART_PrintHex8((value >> 8U) & 0x00FFU);
    Test_UART_PrintHex8(value & 0x00FFU);
}


static void Test_UART_PrintUint32(uint32_t value)
{
    char digits[10];
    uint16_t count = 0U;

    if (value == 0U)
    {
        Test_UART_SendChar('0');
        return;
    }

    while ((value > 0U) && (count < 10U))
    {
        digits[count] = (char)('0' + (value % 10U));
        value /= 10U;
        count++;
    }

    while (count > 0U)
    {
        count--;
        Test_UART_SendChar((uint16_t)digits[count]);
    }
}


static void Test_UART_PrintTemperature(float temperatureC)
{
    uint32_t tenths;

    if (temperatureC < 0.0f)
    {
        Test_UART_Print("-");
        temperatureC = -temperatureC;
    }

    tenths = (uint32_t)((temperatureC * 10.0f) + 0.5f);

    Test_UART_PrintUint32(tenths / 10U);
    Test_UART_Print(".");
    Test_UART_PrintUint32(tenths % 10U);
    Test_UART_Print(" C");
}


/* ============================================================
 * RESPONSE VALIDATION
 * ============================================================
 */

/*
 * Validate a single-device response:
 *
 * INIT | DEVICE ID | REGISTER HI | REGISTER LO |
 * DATA... | CRC LOW | CRC HIGH
 */
static bool Test_BQ_ValidateSingleResponse(
    uint16_t *frame,
    uint16_t dataLength,
    uint16_t expectedDeviceID,
    uint16_t expectedRegister
)
{
    uint16_t frameLength;
    uint16_t receivedCRC;
    uint16_t calculatedCRC;
    uint16_t receivedRegister;

    frameLength = dataLength + 6U;

    /*
     * A response has frame-type bit 0.
     * Its length field contains dataLength - 1.
     */
    if (((frame[0] & 0x0080U) != 0U) ||
        ((frame[0] & 0x007FU) != (dataLength - 1U)))
    {
        return false;
    }

    if ((frame[1] & 0x00FFU) != expectedDeviceID)
    {
        return false;
    }

    receivedRegister =
        ((frame[2] & 0x00FFU) << 8U) |
        (frame[3] & 0x00FFU);

    if (receivedRegister != expectedRegister)
    {
        return false;
    }

    receivedCRC =
        (frame[frameLength - 2U] & 0x00FFU) |
        ((frame[frameLength - 1U] & 0x00FFU) << 8U);

    calculatedCRC = (uint16_t)SpiCRC16(
        frame,
        (int)(frameLength - 2U)
    );

    return receivedCRC == calculatedCRC;
}


/*
 * Read one register byte from a single device.
 */
static bool Test_BQ_ReadRegister8(
    uint16_t deviceID,
    uint16_t registerAddress,
    uint16_t *result
)
{
    uint16_t frame[7] = {0U};
    uint16_t index;
    int count;

    if (result == NULL)
    {
        return false;
    }

    count = SpiReadReg(
        deviceID,
        registerAddress,
        frame,
        1U,
        TEST_BQ_READ_TIMEOUT_US,
        FRMWRT_SGL_R
    );

    /*
     * The current driver returns an expected byte count.
     * The response still needs validation.
     */
    if (count != 7)
    {
        Test_UART_Print("Read incomplete (SPI_RDY timeout or unexpected length)\r\n");
        return false;
    }

    if (!Test_BQ_ValidateSingleResponse(
            frame,
            1U,
            deviceID,
            registerAddress))
    {
        Test_UART_Print("Invalid response for device 0x");
        Test_UART_PrintHex8(deviceID);
        Test_UART_Print(", register 0x");
        Test_UART_PrintHex16(registerAddress);
        Test_UART_Print(". RX");
        for (index = 0U; index < 7U; index++)
        {
            Test_UART_Print(" ");
            Test_UART_PrintHex8(frame[index]);
        }
        Test_UART_Print("\r\n");
        return false;
    }

    *result = frame[4] & 0x00FFU;

    return true;
}


/*
 * Read two consecutive register bytes from one device.
 */
static bool Test_BQ_ReadRegister16(
    uint16_t deviceID,
    uint16_t registerAddress,
    uint16_t *result
)
{
    uint16_t frame[8] = {0U};
    int count;

    if (result == NULL)
    {
        return false;
    }

    count = SpiReadReg(
        deviceID,
        registerAddress,
        frame,
        2U,
        TEST_BQ_READ_TIMEOUT_US,
        FRMWRT_SGL_R
    );

    if (count != 8)
    {
        return false;
    }

    if (!Test_BQ_ValidateSingleResponse(
            frame,
            2U,
            deviceID,
            registerAddress))
    {
        return false;
    }

    *result =
        ((frame[4] & 0x00FFU) << 8U) |
        (frame[5] & 0x00FFU);

    return true;
}


/*
 * Write one byte to a readable configuration register,
 * then read it back and compare the selected bits.
 */
static bool Test_BQ_WriteAndVerify8(
    uint16_t deviceID,
    uint16_t registerAddress,
    uint16_t value,
    uint16_t compareMask
)
{
    uint16_t readBack;
    int written;

    written = SpiWriteReg(
        deviceID,
        registerAddress,
        value,
        1U,
        FRMWRT_SGL_W
    );

    /*
     * A positive return means the driver built/sent a frame.
     * It is not an acknowledgement from the BQ.
     */
    if (written <= 0)
    {
        return false;
    }

    if (!Test_BQ_ReadRegister8(
            deviceID,
            registerAddress,
            &readBack))
    {
        return false;
    }

    return ((readBack & compareMask) ==
            (value & compareMask));
}


/* ============================================================
 * CRC AND BRIDGE TESTS
 * ============================================================
 */

static bool Test_BQ_CRC(void)
{
    uint16_t frame[] = {
        0x80U,
        0x00U,
        0x02U,
        0x0FU,
        0x0BU
    };

    uint32_t calculatedCRC;

    calculatedCRC = SpiCRC16(frame, 5);

    Test_UART_Print("\r\n[CRC TEST]\r\n");
    Test_UART_Print("Expected:   0x29C0\r\n");
    Test_UART_Print("Calculated: 0x");
    Test_UART_PrintHex16((uint16_t)calculatedCRC);
    Test_UART_Print("\r\n");

    if (calculatedCRC == 0x29C0UL)
    {
        Test_UART_Print("CRC: PASS\r\n");
        return true;
    }

    Test_UART_Print("CRC: FAIL\r\n");
    return false;
}


static bool Test_BQ_Bridge(void)
{
    uint16_t value;

    Test_UART_Print("\r\n[BQ79600 BRIDGE]\r\n");

    if (!Test_BQ_ReadRegister8(
            0U,
            TEST_BRIDGE_DEV_CONF1,
            &value))
    {
        Test_UART_Print("Bridge response: INVALID\r\n");
        return false;
    }

    Test_UART_Print("DEV_CONF1: 0x");
    Test_UART_PrintHex8(value);
    Test_UART_Print("\r\n");

    if (value == 0x14U)
    {
        Test_UART_Print("TI startup example value: MATCH\r\n");
    }
    else
    {
        Test_UART_Print(
            "Value differs from TI startup example; check configuration.\r\n"
        );
    }

    return true;
}


static bool Test_BQ_VerifyAddress(uint16_t deviceID)
{
    uint16_t address;

    if (!Test_BQ_ReadRegister8(
            deviceID,
            TEST_DIR0_ADDR_REG,
            &address))
    {
        return false;
    }

    return (address & 0x00FFU) == deviceID;
}


/* ============================================================
 * STACK CONFIGURATION
 * ============================================================
 */

/*
 * Configure GPIO1 through GPIO8 as ADC-only inputs.
 *
 * Assumption: all eight GPIO pins are used for NTC measurements.
 * Confirm that none are assigned to another function.
 */
static bool Test_BQ_ConfigureTemperatureGPIOs(uint16_t deviceID)
{
    uint16_t registerAddress;
    uint16_t currentValue;
    uint16_t newValue;

    for (registerAddress = TEST_GPIO_CONF1_ADDR;
         registerAddress <= TEST_GPIO_CONF4_ADDR;
         registerAddress++)
    {
        if (!Test_BQ_ReadRegister8(
                deviceID,
                registerAddress,
                &currentValue))
        {
            return false;
        }

        /*
         * GPIO_CONF1:
         * bit 7 = FAULT_IN_EN
         * bit 6 = SPI_EN
         *
         * Stop if either feature overrides GPIO assignments.
         */
        if ((registerAddress == TEST_GPIO_CONF1_ADDR) &&
            ((currentValue & 0x00C0U) != 0U))
        {
            Test_UART_Print(
                "GPIO conflict: SPI or fault input enabled.\r\n"
            );

            return false;
        }

        /*
         * Each GPIO_CONF register controls two GPIO pins.
         * 010 = ADC-only input for each pin.
         *
         * 0b010010 = 0x12.
         */
        newValue = (currentValue & 0x00C0U) | 0x0012U;

        if (!Test_BQ_WriteAndVerify8(
                deviceID,
                registerAddress,
                newValue,
                0x003FU))
        {
            return false;
        }
    }

    return true;
}


/*
 * Configure one monitor for 14 active cell channels and
 * enable the thermistor reference.
 */
static bool Test_BQ_UpdateCustomerCRC(uint16_t deviceID)
{
    enum { shadowLength = CUST_CRC_HI - DIR0_ADDR_OTP };
    uint16_t frame[shadowLength + 6U];
    uint16_t crc;
    uint16_t hostCRC;
    uint16_t deviceCRC = 0U;
    uint16_t expectedCRC;
    uint16_t status;
    uint16_t otpFault;
    uint16_t attempt;

    if (SpiReadReg(deviceID, DIR0_ADDR_OTP, frame, shadowLength,
                   TEST_BQ_READ_TIMEOUT_US, FRMWRT_SGL_R) != shadowLength + 6U ||
        !Test_BQ_ValidateSingleResponse(frame, shadowLength, deviceID,
                                       DIR0_ADDR_OTP))
    {
        Test_UART_Print("[INIT] Customer CRC shadow read failed.\r\n");
        return false;
    }

    crc = (uint16_t)SpiCRC16(&frame[4], shadowLength);
    /* Customer CRC registers store the first CRC stream byte at HI. */
    hostCRC = (uint16_t)((crc << 8U) | (crc >> 8U));

    /* Allow the monitor's background CRC check to finish after configuration. */
    for (attempt = 0U; attempt < 50U; attempt++)
    {
        if (!Test_BQ_ReadRegister16(deviceID, CUST_CRC_RSLT_HI, &deviceCRC))
        {
            return false;
        }
        if (deviceCRC == hostCRC)
        {
            break;
        }
        DEVICE_DELAY_US(1000U);
    }

    if (deviceCRC != hostCRC)
    {
        Test_UART_Print("[INIT] Customer CRC mismatch. Host 0x");
        Test_UART_PrintHex16(hostCRC);
        Test_UART_Print(", monitor 0x");
        Test_UART_PrintHex16(deviceCRC);
        Test_UART_Print("\r\n");
        return false;
    }

    if (SpiWriteReg(deviceID, CUST_CRC_HI, hostCRC, 2U, FRMWRT_SGL_W) <= 0 ||
        !Test_BQ_ReadRegister16(deviceID, CUST_CRC_HI, &expectedCRC) ||
        expectedCRC != hostCRC)
    {
        Test_UART_Print("[INIT] Customer CRC write verification failed.\r\n");
        return false;
    }

    Test_UART_Print("[INIT] Customer CRC verified: 0x");
    Test_UART_PrintHex16(hostCRC);
    Test_UART_Print("\r\n");

    /* RST_OTP_CRC clears both CRC flags. Preserve a reported factory CRC fault. */
    if (!Test_BQ_ReadRegister8(deviceID, FAULT_OTP, &otpFault))
    {
        return false;
    }
    if ((otpFault & 0x08U) != 0U)
    {
        Test_UART_Print("[INIT] Factory OTP CRC fault is active.\r\n");
        return false;
    }
    if ((otpFault & 0x10U) == 0U)
    {
        return true;
    }

    if (SpiWriteReg(deviceID, FAULT_RST2, 0x40U, 1U, FRMWRT_SGL_W) <= 0 ||
        !Test_BQ_ReadRegister8(deviceID, DEV_STAT, &status))
    {
        return false;
    }

    /* The first DEV_STAT read clears any previous CRC completion indication. */
    for (attempt = 0U; attempt < 50U; attempt++)
    {
        DEVICE_DELAY_US(1000U);
        if (!Test_BQ_ReadRegister8(deviceID, DEV_STAT, &status))
        {
            return false;
        }
        if ((status & 0x20U) != 0U)
        {
            if (!Test_BQ_ReadRegister8(deviceID, FAULT_OTP, &otpFault) ||
                (otpFault & 0x18U) != 0U)
            {
                Test_UART_Print("[INIT] OTP CRC fault still active or unreadable.\r\n");
                return false;
            }
            Test_UART_Print("[INIT] Customer CRC fault cleared.\r\n");
            return true;
        }
    }

    Test_UART_Print("[INIT] Customer CRC recheck timed out.\r\n");
    return false;
}

static bool Test_BQ_ConfigureMonitor(uint16_t deviceID)
{
    uint16_t registerValue;
    uint16_t newValue;

    /*
     * ACTIVE_CELL NUM_CELL = 0x08 corresponds to 14S.
     */
    if (!Test_BQ_ReadRegister8(
            deviceID,
            TEST_ACTIVE_CELL_ADDR,
            &registerValue))
    {
        return false;
    }

    newValue = (registerValue & 0x00F0U) | 0x0008U;

    if (!Test_BQ_WriteAndVerify8(
            deviceID,
            TEST_ACTIVE_CELL_ADDR,
            newValue,
            0x000FU))
    {
        return false;
    }

    if (!Test_BQ_ConfigureTemperatureGPIOs(deviceID))
    {
        return false;
    }

    /*
     * Enable CONTROL2[TSREF_EN].
     */
    if (!Test_BQ_ReadRegister8(
            deviceID,
            TEST_CONTROL2_ADDR,
            &registerValue))
    {
        return false;
    }

    /*
     * Set TSREF_EN and avoid setting SEND_HW_RESET.
     */
    newValue = (registerValue & 0x00FCU) | 0x0001U;

    if (SpiWriteReg(
            deviceID,
            TEST_CONTROL2_ADDR,
            newValue,
            1U,
            FRMWRT_SGL_W) <= 0)
    {
        return false;
    }

    /*
     * Wait after enabling TSREF before sending another command.
     */
    DEVICE_DELAY_US(10000U);

    if (!Test_BQ_ReadRegister8(
            deviceID,
            TEST_CONTROL2_ADDR,
            &registerValue))
    {
        return false;
    }

    return (registerValue & 0x0001U) != 0U &&
           Test_BQ_UpdateCustomerCRC(deviceID);
}


/*
 * Wait for Main ADC data-ready status.
 *
 * The loop is bounded, but SpiReadReg() itself can still block.
 */
static bool Test_BQ_WaitForMainADC(uint16_t deviceID)
{
    uint16_t attempt;
    uint16_t adcStatus;

    for (attempt = 0U; attempt < 100U; attempt++)
    {
        if (!Test_BQ_ReadRegister8(
                deviceID,
                TEST_ADC_STAT1_ADDR,
                &adcStatus))
        {
            return false;
        }

        if ((adcStatus & TEST_ADC_MAIN_READY) != 0U)
        {
            return true;
        }

        DEVICE_DELAY_US(1000U);
    }

    return false;
}


static void Test_BQ_ReadMonitorFault(uint16_t deviceID);

/*
 * Wake, address and configure the stack.
 */
static bool Test_BQ_InitializeStack(void)
{
    uint16_t deviceID;

    Test_UART_Print("\r\n[INIT] Waking BQ79600...\r\n");

    SpiWake79600();
    DEVICE_DELAY_US(3500U);

    SpiWake79600();
    DEVICE_DELAY_US(3500U);

    Test_UART_Print("[INIT] Checking bridge before stack wake...\r\n");
    if (!Test_BQ_Bridge())
    {
        Test_UART_Print("[INIT] Bridge check failed before stack wake.\r\n");
        return false;
    }

    Test_UART_Print("[INIT] Waking BQ79616 stack...\r\n");

    /*
     * CONTROL1[SEND_WAKE] on the BQ79600 bridge.
     */
    if (SpiWriteReg(
            0U,
            TEST_CONTROL1_ADDR,
            0x20U,
            1U,
            FRMWRT_SGL_W) <= 0)
    {
        Test_UART_Print("[INIT] Stack wake command failed.\r\n");
        return false;
    }

    /*
     * TI example:
     * Allow 11.6 ms per stacked monitor.
     */
    DEVICE_DELAY_US(11600UL * TEST_BQ_COUNT);

    Test_UART_Print("[INIT] Running auto-addressing...\r\n");

    SpiAutoAddress();

    Test_UART_Print("[INIT] Checking bridge after auto-addressing...\r\n");
    if (!Test_BQ_Bridge())
    {
        Test_UART_Print("[INIT] Bridge check failed after auto-addressing.\r\n");
        return false;
    }

    /*
     * Verify the expected monitor addresses.
     */
    for (deviceID = 1U; deviceID <= TEST_BQ_COUNT; deviceID++)
    {
        Test_UART_Print("[INIT] Checking BQ ID ");
        Test_UART_PrintUint32(deviceID);
        Test_UART_Print("\r\n");

        if (!Test_BQ_VerifyAddress(deviceID))
        {
            Test_UART_Print("[INIT] Address check failed.\r\n");
            return false;
        }
    }

    /*
     * Configure each monitor separately and verify the settings.
     */
    for (deviceID = 1U; deviceID <= TEST_BQ_COUNT; deviceID++)
    {
        Test_UART_Print("[INIT] Reading monitor faults before configuration...\r\n");
        Test_BQ_ReadMonitorFault(deviceID);

        Test_UART_Print("[INIT] Configuring BQ ID ");
        Test_UART_PrintUint32(deviceID);
        Test_UART_Print("\r\n");

        if (!Test_BQ_ConfigureMonitor(deviceID))
        {
            Test_UART_Print("[INIT] Configuration failed.\r\n");
            return false;
        }
    }

    /*
     * Initial laboratory settling delay.
     * Verify settling for the actual circuit and operating range.
     */
    DEVICE_DELAY_US(20000U);

    Test_UART_Print("[INIT] Starting Main ADC...\r\n");

    /*
     * MAIN_GO = 1, continuous mode.
     */
    if (SpiWriteReg(
            0U,
            TEST_ADC_CTRL1_ADDR,
            0x06U,
            1U,
            FRMWRT_STK_W) <= 0)
    {
        Test_UART_Print("[INIT] ADC start command failed.\r\n");
        return false;
    }

    /*
     * Confirm Main ADC data-ready for every monitor.
     */
    for (deviceID = 1U; deviceID <= TEST_BQ_COUNT; deviceID++)
    {
        if (!Test_BQ_WaitForMainADC(deviceID))
        {
            Test_UART_Print("[INIT] ADC not ready on BQ ID ");
            Test_UART_PrintUint32(deviceID);
            Test_UART_Print("\r\n");
            return false;
        }
    }

    Test_UART_Print("[INIT] Stack checks passed.\r\n");

    return true;
}

/* ============================================================
 * BQ79600 FAULT Registers Check
 * ============================================================
 */

/*
 * BQ79600-Q1 Fault Diagnostics
 *
 * true  = all required register reads succeeded
 * false = at least one register read failed
 *
 * Does not clear or mask faults.
 */

static void Test_BQ_PrintFaultBits(
    uint16_t value,
    const char * const descriptions[8])
{
    uint16_t bit;

    value &= 0x00FFU;

    if (value == 0U)
    {
        Test_UART_Print("  No bits asserted\r\n");
        return;
    }

    for (bit = 0U; bit < 8U; bit++)
    {
        if ((value & (1U << bit)) != 0U)
        {
            if (descriptions[bit] != NULL)
            {
                Test_UART_Print("  ");
                Test_UART_Print(descriptions[bit]);
                Test_UART_Print("\r\n");
            }
        }
    }
}

static bool Test_BQ_ReadFaultDetail(
    uint16_t address,
    const char *name,
    const char * const descriptions[8],
    uint16_t *value)
{
    *value = 0U;

    if (!Test_BQ_ReadRegister8(0U, address, value))
    {
        Test_UART_Print("ERROR reading ");
        Test_UART_Print(name);
        Test_UART_Print("\r\n");
        return false;
    }

    *value &= 0x00FFU;

    Test_UART_Print("\r\n[");
    Test_UART_Print(name);
    Test_UART_Print("] = 0x");
    Test_UART_PrintHex16(*value);
    Test_UART_Print("\r\n");

    Test_BQ_PrintFaultBits(*value, descriptions);

    return true;
}

static void Test_BQ_ReadMonitorFault(uint16_t deviceID)
{
    static const struct {
        uint16_t address;
        const char *name;
    } registers[] = {
        {FAULT_SUMMARY, "FAULT_SUMMARY"},
        {FAULT_SYS, "FAULT_SYS"},
        {FAULT_OTP, "FAULT_OTP"},
        {CUST_CRC_HI, "CUST_CRC_HI (expected)"},
        {CUST_CRC_LO, "CUST_CRC_LO (expected)"},
        {CUST_CRC_RSLT_HI, "CUST_CRC_RSLT_HI (computed)"},
        {CUST_CRC_RSLT_LO, "CUST_CRC_RSLT_LO (computed)"},
        {FAULT_COMM1, "FAULT_COMM1"},
        {FAULT_COMM2, "FAULT_COMM2"},
        {FAULT_COMM3, "FAULT_COMM3"},
        {FAULT_PROT1, "FAULT_PROT1"},
        {FAULT_PROT2, "FAULT_PROT2"},
        {FAULT_OV1, "FAULT_OV1"},
        {FAULT_OV2, "FAULT_OV2"},
        {FAULT_UV1, "FAULT_UV1"},
        {FAULT_UV2, "FAULT_UV2"},
        {FAULT_OT, "FAULT_OT"},
        {FAULT_UT, "FAULT_UT"},
        {FAULT_PWR1, "FAULT_PWR1"},
        {FAULT_PWR2, "FAULT_PWR2"},
        {FAULT_PWR3, "FAULT_PWR3"}
    };
    uint16_t index;
    uint16_t value;

    Test_UART_Print("\r\n[BQ79616 FAULT DIAGNOSTICS] BQ ID ");
    Test_UART_PrintUint32(deviceID);
    Test_UART_Print("\r\n");

    for (index = 0U; index < sizeof(registers) / sizeof(registers[0]); index++)
    {
        if (Test_BQ_ReadRegister8(deviceID, registers[index].address, &value))
        {
            Test_UART_Print(registers[index].name);
            Test_UART_Print(" = 0x");
            Test_UART_PrintHex8(value);
        }
        else
        {
            Test_UART_Print("ERROR reading ");
            Test_UART_Print(registers[index].name);
        }
        Test_UART_Print("\r\n");
    }
}

static bool Test_BQ_ReadFault(void)
{
    uint16_t fault_summary = 0U;
    uint16_t fault_reg = 0U;
    uint16_t fault_sys = 0U;
    uint16_t fault_pwr = 0U;
    uint16_t fault_comm1 = 0U;
    uint16_t fault_comm2 = 0U;
    uint16_t debug_value = 0U;
    bool summary_read;
    bool all_read;

    // Bit descriptions are indexed B0 through B7.
    static const char * const summaryBits[8] = {
        "B0 FAULT_PWR: Power fault",
        "B1 FAULT_SYS: System fault",
        "B2 FAULT_REG: Register fault",
        "B3 FAULT_COMM: Communication fault",
        NULL, NULL, NULL, NULL
    };

    static const char * const regBits[8] = {
        "B0 FACT_CRC: Factory register CRC error",
        "B1 FACTLDERR: Factory OTP load error",
        "B2 CONF_MON_ERR: Configuration monitor error",
        NULL, NULL, NULL, NULL, NULL
    };

    static const char * const sysBits[8] = {
        "B0 INH: INH driver enabled (status)",
        "B1 TSHUT: Thermal shutdown detected",
        "B2 CTS: Short communication timeout",
        "B3 CTL: Long communication timeout",
        "B4 DRST: Digital reset occurred",
        "B5 SHUTDOWN_REC: Shutdown ping was received",
        "B6 LFO: Low-frequency oscillator fault",
        "B7 VALIDATE_DET: Entered VALIDATE mode"
    };

    static const char * const pwrBits[8] = {
        "B0 AVAO_SW_FAIL: AVAO reference switch fault",
        "B1 AVDDREF_OV: Analog reference overvoltage",
        "B2 DVDD_OV: DVDD overvoltage",
        "B3 CVDD_OV: CVDD overvoltage",
        "B4 CVDD_UV_DRST: CVDD undervoltage caused reset",
        NULL, NULL, NULL
    };

    static const char * const comm1Bits[8] = {
        "B0 STOP_DET: Unexpected UART STOP",
        "B1 COMMCLR_DET: Communication clear detected",
        "B2 UART_FRAME: UART frame error",
        "B3 HB_FAST: Heartbeat too fast",
        "B4 HB_FAIL: Heartbeat missing",
        "B5 FTONE_DET: Fault tone detected",
        "B6 FCOMM_DET: Stack device reported fault",
        NULL
    };

    static const char * const comm2Bits[8] = {
        "B0 COMH_PHY: COMH physical error",
        "B1 COMH_FRAME: COMH frame error",
        "B2 COML_PHY: COML physical error",
        "B3 COML_FRAME: COML frame error",
        "B4 SPI_PHY: SPI physical/FIFO error",
        "B5 SPI_FRAME: SPI frame error",
        NULL, NULL
    };

    static const char * const spiPhyBits[8] = {
        "B0 RXFIFO_OF: RX FIFO overflow",
        "B1 TXFIFO_UF: TX FIFO underflow",
        "B2 TXFIFO_OF: TX FIFO overflow",
        "B3 RXDATA_UNEXP: Unexpected SPI input",
        "B4 TXDATA_UNEXP: Unexpected response data",
        "B5 COMCLR_ERR: Malformed communication clear",
        "B6 FMT_ERR: Malformed SPI transfer",
        NULL
    };

    static const char * const frameBits[8] = {
        "B0 RC_CRC: Received frame CRC error",
        "B1 RC_BYTE_ERR: Received byte error",
        "B2 RC_SOF: Start-of-frame error",
        "B3 RC_IERR: Invalid initialization byte",
        "B4 TR_WAIT: Communication clear while waiting",
        "B5 TR_SOF: Communication clear during transfer",
        NULL, NULL
    };

    static const char * const comPhyBits[8] = {
        "B0 BIT: Uncertain bit detection",
        "B1 SYNC1: Synchronization demodulation error",
        "B2 SYNC2: Synchronization timing error",
        "B3 BERR_TAG: Byte error tag received",
        "B4 PERR: Physical communication error",
        NULL, NULL, NULL
    };

    static const char * const comFrameBits[8] = {
        "B0 RR_CRC: Response CRC error",
        "B1 RR_UNEXP: Unexpected response direction",
        "B2 RR_BYTE_ERR: Response byte error",
        "B3 RR_SOF: Response start-of-frame error",
        "B4 RR_IERR: Invalid response initialization",
        NULL, NULL, NULL
    };

    Test_UART_Print("\r\n============================\r\n");
    Test_UART_Print(" BQ79600 FAULT DIAGNOSTICS\r\n");
    Test_UART_Print("============================\r\n");

    // 1. Fault summary
    summary_read = Test_BQ_ReadFaultDetail(
            0x2100U, "FAULT_SUMMARY",
            summaryBits, &fault_summary);
    all_read = summary_read;

    // Read all five detailed fault registers.
    // This also helps reveal masked fault conditions.

    // 2. Register faults
    all_read &= Test_BQ_ReadFaultDetail(
            0x2101U, "FAULT_REG",
            regBits, &fault_reg);

    // 3. System faults
    all_read &= Test_BQ_ReadFaultDetail(
            0x2102U, "FAULT_SYS",
            sysBits, &fault_sys);

    // 4. Power faults
    all_read &= Test_BQ_ReadFaultDetail(
            0x2103U, "FAULT_PWR",
            pwrBits, &fault_pwr);

    // 5. Communication faults (heartbeat/UART/stack)
    all_read &= Test_BQ_ReadFaultDetail(
            0x2104U, "FAULT_COMM1",
            comm1Bits, &fault_comm1);

    // 6. Communication faults (SPI/COMH/COML)
    all_read &= Test_BQ_ReadFaultDetail(
            0x2105U, "FAULT_COMM2",
            comm2Bits, &fault_comm2);

    // 7. Read additional debug registers
    // only when the corresponding fault bit is set.

    // SPI physical/FIFO errors: COMM2 B4
    if ((fault_comm2 & (1U << 4)) != 0U)
    {
        all_read &= Test_BQ_ReadFaultDetail(
                0x2301U, "DEBUG_SPI_PHY",
                spiPhyBits, &debug_value);
    }

    // SPI frame errors: COMM2 B5
    if ((fault_comm2 & (1U << 5)) != 0U)
    {
        all_read &= Test_BQ_ReadFaultDetail(
                0x2302U, "DEBUG_SPI_FRAME",
                frameBits, &debug_value);
    }

    // UART frame errors: COMM1 B2
    if ((fault_comm1 & (1U << 2)) != 0U)
    {
        all_read &= Test_BQ_ReadFaultDetail(
                0x2303U, "DEBUG_UART_FRAME",
                frameBits, &debug_value);
    }

    // COMH physical errors: COMM2 B0
    if ((fault_comm2 & (1U << 0)) != 0U)
    {
        all_read &= Test_BQ_ReadFaultDetail(
                0x2304U, "DEBUG_COMH_PHY",
                comPhyBits, &debug_value);
    }

    // COMH frame errors: COMM2 B1
    if ((fault_comm2 & (1U << 1)) != 0U)
    {
        all_read &= Test_BQ_ReadFaultDetail(
                0x2305U, "DEBUG_COMH_FRAME",
                comFrameBits, &debug_value);
    }

    // COML physical errors: COMM2 B2
    if ((fault_comm2 & (1U << 2)) != 0U)
    {
        all_read &= Test_BQ_ReadFaultDetail(
                0x2306U, "DEBUG_COML_PHY",
                comPhyBits, &debug_value);
    }

    // COML frame errors: COMM2 B3
    if ((fault_comm2 & (1U << 3)) != 0U)
    {
        all_read &= Test_BQ_ReadFaultDetail(
                0x2307U, "DEBUG_COML_FRAME",
                comFrameBits, &debug_value);
    }

    Test_UART_Print("\r\n[FAULT SUMMARY RESULT]\r\n");

    if (!summary_read)
    {
        Test_UART_Print("FAULT_SUMMARY unavailable\r\n");
    }
    else if ((fault_summary & 0x0FU) == 0U)
    {
        Test_UART_Print(
            "No unmasked fault categories reported\r\n");
    }
    else
    {
        Test_UART_Print(
            "One or more fault categories detected\r\n");
    }

    Test_UART_Print(
        all_read ? "Diagnostic register reads completed\r\n"
                 : "One or more diagnostic registers could not be read\r\n");

    return all_read;
}

static void Test_BQ_ClearStartupFaults(void)
{
    const uint16_t digitalReset = 0x10U;
    const uint16_t resetSystem = 0x02U;
    const uint16_t commClearDetected = 0x02U;
    const uint16_t stackFaultDetected = 0x40U;
    uint16_t bridgeReset = 0U;
    uint16_t deviceID;
    uint16_t status;
    uint16_t comm1;
    uint16_t comm2;
    bool monitorsClear = true;

    for (deviceID = 1U; deviceID <= TEST_BQ_COUNT; deviceID++)
    {
        if (!Test_BQ_ReadRegister8(deviceID, FAULT_SYS, &status) ||
            (status == digitalReset &&
             SpiWriteReg(deviceID, FAULT_RST1, resetSystem, 1U, FRMWRT_SGL_W) <= 0) ||
            !Test_BQ_ReadRegister8(deviceID, FAULT_SUMMARY, &status) ||
            status != 0U)
        {
            monitorsClear = false;
        }
    }

    if (Test_BQ_ReadRegister8(0U, Bridge_FAULT_SYS, &status) &&
        status == digitalReset)
    {
        bridgeReset |= resetSystem;
    }

    if (Test_BQ_ReadRegister8(0U, Bridge_FAULT_COMM1, &comm1))
    {
        /* RST_UART_SPI also clears STOP_DET, UART_FRAME, SPI_FRAME and SPI_PHY. */
        if ((comm1 & 0x07U) == commClearDetected &&
            Test_BQ_ReadRegister8(0U, Bridge_FAULT_COMM2, &comm2) &&
            (comm2 & 0x30U) == 0U)
        {
            bridgeReset |= 0x40U;  /* RST_UART_SPI */
        }
        if (monitorsClear && (comm1 & stackFaultDetected) != 0U)
        {
            bridgeReset |= 0x20U;  /* RST_FCOMM_DET */
        }
    }

    if (bridgeReset != 0U &&
        SpiWriteReg(0U, Bridge_FAULT_RST, bridgeReset, 1U, FRMWRT_SGL_W) <= 0)
    {
        Test_UART_Print("Bridge startup fault reset write failed.\r\n");
    }

    Test_UART_Print("\r\n[FAULTS AFTER STARTUP RESET]\r\n");
    (void)Test_BQ_ReadFault();
    for (deviceID = 1U; deviceID <= TEST_BQ_COUNT; deviceID++)
    {
        Test_BQ_ReadMonitorFault(deviceID);
    }
    Test_UART_Print(GPIO_readPin(BQ_NFAULT) == 0U ? "NFAULT: LOW\r\n"
                                                   : "NFAULT: HIGH\r\n");
}

/* ============================================================
 * CELL VOLTAGE TEST
 * ============================================================
 */

static void Test_BQ_CellVoltages(uint16_t deviceID)
{
    uint16_t frame[TEST_CELL_FRAME_BYTES] = {0U};

    uint16_t index;
    uint16_t rawWord;
    uint16_t dataOffset;

    int32_t signedRaw;
    uint32_t millivolts;

    int count;

    Test_UART_Print("\r\n[CELL VOLTAGES] BQ ID ");
    Test_UART_PrintUint32(deviceID);
    Test_UART_Print("\r\n");

    count = SpiReadReg(
        deviceID,
        TEST_VCELL14_HI,
        frame,
        TEST_CELL_DATA_BYTES,
        0U,
        FRMWRT_SGL_R
    );

    if ((count != (int)TEST_CELL_FRAME_BYTES) ||
        !Test_BQ_ValidateSingleResponse(
            frame,
            TEST_CELL_DATA_BYTES,
            deviceID,
            TEST_VCELL14_HI))
    {
        Test_UART_Print("Cell response: INVALID\r\n");
        return;
    }

    for (index = 0U; index < TEST_CELL_COUNT; index++)
    {
        dataOffset = 4U + (index * 2U);

        rawWord =
            ((frame[dataOffset] & 0x00FFU) << 8U) |
            (frame[dataOffset + 1U] & 0x00FFU);

        if ((rawWord & 0x8000U) != 0U)
        {
            signedRaw = (int32_t)rawWord - 65536L;
        }
        else
        {
            signedRaw = (int32_t)rawWord;
        }

        Test_UART_Print("Cell ");
        Test_UART_PrintUint32(TEST_CELL_COUNT - index);
        Test_UART_Print(": raw=0x");
        Test_UART_PrintHex16(rawWord);

        if (signedRaw < 0)
        {
            Test_UART_Print(" INVALID/NEGATIVE\r\n");
        }
        else
        {
            /*
             * 190.73 uV per count, converted to mV.
             */
            millivolts =
                (((uint32_t)signedRaw * 19073UL) + 50000UL)
                / 100000UL;

            Test_UART_Print(" ");
            Test_UART_PrintUint32(millivolts);
            Test_UART_Print(" mV\r\n");
        }
    }
}


/* ============================================================
 * TEMPERATURE TEST
 * ============================================================
 */

static bool Test_BQ_NtcToCelsius(
    uint16_t gpioRaw,
    uint16_t tsrefRaw,
    float *temperatureC
)
{
    float gpioVolts;
    float tsrefVolts;
    float ntcOhms;
    float inverseTempK;

    if (temperatureC == NULL)
    {
        return false;
    }

    /*
     * Reject negative or inactive/default results in this test.
     */
    if (((gpioRaw & 0x8000U) != 0U) ||
        ((tsrefRaw & 0x8000U) != 0U))
    {
        return false;
    }

    gpioVolts = (float)gpioRaw * TEST_GPIO_LSB_VOLTS;
    tsrefVolts = (float)tsrefRaw * TEST_TSREF_LSB_VOLTS;

    if ((gpioVolts <= 0.0f) ||
        (tsrefVolts <= 0.0f) ||
        (gpioVolts >= tsrefVolts))
    {
        return false;
    }

    ntcOhms =
        TEST_NTC_PULLUP_OHMS * gpioVolts /
        (tsrefVolts - gpioVolts);

    inverseTempK =
        (1.0f / TEST_NTC_T25_K) +
        (logf(ntcOhms / TEST_NTC_R25_OHMS) /
         TEST_NTC_BETA_K);

    if (inverseTempK <= 0.0f)
    {
        return false;
    }

    *temperatureC = (1.0f / inverseTempK) - 273.15f;

    /*
     * Test output range; not a BMS protection threshold.
     */
    return (*temperatureC >= -40.0f) &&
           (*temperatureC <= 125.0f);
}


static void Test_BQ_Temperatures(uint16_t deviceID)
{
    uint16_t sensorIndex;
    uint16_t registerAddress;

    uint16_t tsrefRaw;
    uint16_t gpioRaw;

    float temperatureC;

    Test_UART_Print("\r\n[TEMPERATURES] BQ ID ");
    Test_UART_PrintUint32(deviceID);
    Test_UART_Print("\r\n");

    if (!Test_BQ_ReadRegister16(
            deviceID,
            TEST_TSREF_HI,
            &tsrefRaw))
    {
        Test_UART_Print("TSREF response: INVALID\r\n");
        return;
    }

    Test_UART_Print("TSREF raw: 0x");
    Test_UART_PrintHex16(tsrefRaw);
    Test_UART_Print("\r\n");

    for (sensorIndex = 0U;
         sensorIndex < TEST_TEMP_INPUT_COUNT;
         sensorIndex++)
    {
        registerAddress = TEST_GPIO1_HI + (sensorIndex * 2U);

        Test_UART_Print("GPIO");
        Test_UART_PrintUint32(sensorIndex + 1U);
        Test_UART_Print(": ");

        if (!Test_BQ_ReadRegister16(
                deviceID,
                registerAddress,
                &gpioRaw))
        {
            Test_UART_Print("READ/FRAME ERROR\r\n");
            continue;
        }

        Test_UART_Print("raw=0x");
        Test_UART_PrintHex16(gpioRaw);
        Test_UART_Print(" ");

        if (Test_BQ_NtcToCelsius(
                gpioRaw,
                tsrefRaw,
                &temperatureC))
        {
            Test_UART_PrintTemperature(temperatureC);
            Test_UART_Print("\r\n");
        }
        else
        {
            Test_UART_Print("INACTIVE/INVALID\r\n");
        }
    }
}


/* ============================================================
 * TEST MAIN
 * ============================================================
 */

int main(void)
{
    uint16_t deviceID;
    bool fault_reported;

    Device_init();
    Device_initGPIO();

    Interrupt_initModule();
    Interrupt_initVectorTable();

    Board_init();

    Test_UART_Print("\r\n");
    Test_UART_Print("================================\r\n");
    Test_UART_Print("       BQ DRIVER TEST\r\n");
    Test_UART_Print("================================\r\n");

    Test_UART_Print("SPI_RDY before wake: ");

    if (GPIO_readPin(TEST_BQ_SPI_RDY_PIN) != 0U)
    {
        Test_UART_Print("HIGH\r\n");
    }
    else
    {
        Test_UART_Print("LOW\r\n");
    }

    if (!Test_BQ_CRC())
    {
        Test_UART_Print("Stopping: CRC test failed.\r\n");

        while (1)
        {
        }
    }

    if (!Test_BQ_InitializeStack())
    {
        Test_UART_Print("Stack initialization failed. Reading bridge fault registers...\r\n");
        (void)Test_BQ_ReadFault();
        Test_UART_Print("Stopping: stack initialization failed.\r\n");

        while (1)
        {
        }
    }

    if (!Test_BQ_ReadFault()){

        Test_UART_Print("Stopping: something went wrong checking fault registers\r\n");

        while(1){

        }
    }
    
    for (deviceID = 1U; deviceID <= TEST_BQ_COUNT; deviceID++)
    {
        Test_BQ_ReadMonitorFault(deviceID);
    }
    Test_BQ_ClearStartupFaults();
    fault_reported = (GPIO_readPin(BQ_NFAULT) == 0U);

    for (deviceID = 1U; deviceID <= TEST_BQ_COUNT; deviceID++)
    {
        Test_BQ_CellVoltages(deviceID);
        Test_BQ_Temperatures(deviceID);
    }

    Test_UART_Print("\r\nMeasurement test completed.\r\n");

    while (1)
    {
        bool fault_active = (GPIO_readPin(BQ_NFAULT) == 0U);
        if (fault_active && !fault_reported)
        {
            Test_UART_Print("\r\nNFAULT asserted. Reading bridge fault registers...\r\n");
            (void)Test_BQ_ReadFault();
        }
        fault_reported = fault_active;
    }
}

#endif /* !SD_CARD_TEST */
