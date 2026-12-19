#include "UsbConsole.h"

#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "tusb.h"

#include <string.h>

// pid.codes shared test ID for local board bring-up.
static const tusb_desc_device_t deviceDescriptor = {
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    .bDeviceClass = TUSB_CLASS_MISC,
    .bDeviceSubClass = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = 0x1209,
    .idProduct = 0x0001,
    .bcdDevice = 0x0100,
    .iManufacturer = 1,
    .iProduct = 2,
    .iSerialNumber = 3,
    .bNumConfigurations = 1,
};

static const uint8_t configurationDescriptor[] = {
    TUD_CONFIG_DESCRIPTOR(1, 2, 0, TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN, 0, 100),
    TUD_CDC_DESCRIPTOR(0, 0, 0x81, 8, 0x02, 0x82, 64),
};

#define SERIAL_PREFIX "WK2"
static char serialNumber[sizeof(SERIAL_PREFIX) + 24] = SERIAL_PREFIX;
static const char *const strings[] = {NULL, "WeatherKit", "WeatherKit Sensor Board", serialNumber};
static const char dfuCommand[] = "weatherkit-dfu";
static volatile uint32_t bootRequest[2] __attribute__((section(".noinit.dfu")));
#define DFU_MAGIC 0x574B4446UL
#define BOOT_ROM_BASE 0x1FFF0000UL

uint8_t const *tud_descriptor_device_cb(void)
{
    return (const uint8_t *)&deviceDescriptor;
}

uint8_t const *tud_descriptor_configuration_cb(uint8_t index)
{
    return index == 0 ? configurationDescriptor : NULL;
}

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t language)
{
    static uint16_t descriptor[32];
    size_t length = 1;
    if (index == 0)
    {
        descriptor[1] = 0x0409; // English (United States)
    }
    else
    {
        if (language != 0x0409 || index >= sizeof(strings) / sizeof(strings[0]))
        {
            return NULL;
        }
        length = strlen(strings[index]);
        for (size_t i = 0; i < length; ++i)
        {
            descriptor[i + 1] = (uint8_t)strings[index][i];
        }
    }
    descriptor[0] = (TUSB_DESC_STRING << 8) | (uint16_t)(2U * (length + 1U));
    return descriptor;
}

void USB_DRD_FS_IRQHandler(void)
{
    tud_int_handler(0);
}

uint32_t tusb_time_millis_api(void)
{
    return HAL_GetTick();
}

bool WK_UsbStart(void)
{
    RCC_OscInitTypeDef oscillator = {
        .OscillatorType = RCC_OSCILLATORTYPE_HSI48,
        .HSI48State = RCC_HSI48_ON,
        .PLL.PLLState = RCC_PLL_NONE,
    };
    RCC_PeriphCLKInitTypeDef clock = {
        .PeriphClockSelection = RCC_PERIPHCLK_USB,
        .UsbClockSelection = RCC_USBCLKSOURCE_HSI48,
    };
    if (HAL_RCC_OscConfig(&oscillator) != HAL_OK || HAL_RCCEx_PeriphCLKConfig(&clock) != HAL_OK)
    {
        return false;
    }

    __HAL_RCC_CRS_CLK_ENABLE();
    const RCC_CRSInitTypeDef recovery = {
        .Prescaler = RCC_CRS_SYNC_DIV1,
        .Source = RCC_CRS_SYNC_SOURCE_USB,
        .Polarity = RCC_CRS_SYNC_POLARITY_RISING,
        .ReloadValue = RCC_CRS_RELOADVALUE_DEFAULT,
        .ErrorLimitValue = RCC_CRS_ERRORLIMIT_DEFAULT,
        .HSI48CalibrationValue = RCC_CRS_HSI48CALIBRATION_DEFAULT,
    };
    HAL_RCCEx_CRSConfig(&recovery);
    HAL_PWREx_EnableVddUSB();
    __HAL_RCC_USB_CLK_ENABLE();
    HAL_NVIC_SetPriority(USB_DRD_FS_IRQn, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY, 0);

    static const char hex[] = "0123456789ABCDEF";
    const uint32_t uid[] = {HAL_GetUIDw0(), HAL_GetUIDw1(), HAL_GetUIDw2()};
    for (unsigned i = 0; i < 3; ++i)
    {
        for (unsigned digit = 0; digit < 8; ++digit)
        {
            serialNumber[sizeof(SERIAL_PREFIX) - 1U + i * 8U + digit] = hex[(uid[i] >> (28U - digit * 4U)) & 0xFU];
        }
    }

    const tusb_rhport_init_t port = {.role = TUSB_ROLE_DEVICE, .speed = TUSB_SPEED_FULL};
    return tusb_init(0, &port);
}

void WK_UsbPoll(void)
{
    // Saturation marks a line that cannot match. A reconnect starts a new command.
    static size_t matched;
    tud_task_ext(0, false);
    if (!tud_cdc_connected())
    {
        matched = 0;
        if (tud_ready())
        {
            tud_cdc_read_flush();
        }
        return;
    }

    uint8_t input[64];
    const uint32_t count = tud_cdc_read(input, sizeof(input));
    for (uint32_t i = 0; i < count; ++i)
    {
        if (input[i] == '\n')
        {
            if (matched == sizeof(dfuCommand) - 1U && (FLASH->SECR & FLASH_SECR_BOOT_LOCK) == 0)
            {
                tud_disconnect();
                vTaskDelay(pdMS_TO_TICKS(150));
                bootRequest[0] = DFU_MAGIC;
                bootRequest[1] = (uint32_t)~DFU_MAGIC;
                __HAL_RCC_CLEAR_RESET_FLAGS();
                NVIC_SystemReset();
            }
            matched = 0;
        }
        else if (matched < sizeof(dfuCommand) - 1U && input[i] == (uint8_t)dfuCommand[matched])
        {
            ++matched;
        }
        else if (input[i] != '\r' || matched != sizeof(dfuCommand) - 1U)
        {
            matched = sizeof(dfuCommand);
        }
    }
}

void WK_UsbWrite(const char *data, size_t length)
{
    if (tud_cdc_connected() && tud_cdc_write_available() >= length)
    {
        tud_cdc_write(data, (uint32_t)length);
        tud_cdc_write_flush();
    }
}

// Called from the reset path in thread mode. Use no stack while initializing
// SRAM parity and switching to the ROM's initial stack pointer.
__attribute__((naked, noreturn)) static void enterBootRom(
    uint32_t stack __attribute__((unused)), uint32_t reset __attribute__((unused)),
    uint32_t ramStart __attribute__((unused)), uint32_t ramEnd __attribute__((unused)))
{
    __asm volatile(
        ".syntax unified\n"
        "movs r4, #0\n"
        "1: str r4, [r2]\n"
        "adds r2, #4\n"
        "cmp r2, r3\n"
        "blo 1b\n"
        "msr msp, r0\n"
        "dsb\n"
        "isb\n"
        "cpsie i\n"
        "bx r1\n");
}

void WK_UsbBootIfRequested(void)
{
    // The flags are cleared before requesting a reset to distinguish that reset
    // from later resets. On a cold start do not read uninitialized SRAM.
    const uint32_t resetFlags = RCC->CSR;
    const bool requested = (resetFlags & (RCC_CSR_SFTRSTF | RCC_CSR_PWRRSTF)) == RCC_CSR_SFTRSTF &&
                           bootRequest[0] == DFU_MAGIC && bootRequest[1] == (uint32_t)~DFU_MAGIC;
    bootRequest[0] = 0;
    bootRequest[1] = 0;
    if (!requested || (FLASH->SECR & FLASH_SECR_BOOT_LOCK) != 0)
    {
        return;
    }

    __disable_irq();
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    __HAL_SYSCFG_REMAPMEMORY_SYSTEMFLASH();
    SCB->VTOR = BOOT_ROM_BASE;
    const uint32_t *const vectors = (const uint32_t *)BOOT_ROM_BASE;
    extern uint8_t _estack;
    enterBootRom(vectors[0], vectors[1], SRAM1_BASE, (uint32_t)&_estack);
}
