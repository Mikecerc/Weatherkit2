#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
[[noreturn]] void WK_FreeRtosAssert(void);
#else
_Noreturn void WK_FreeRtosAssert(void);
#endif
extern uint32_t SystemCoreClock;
#ifdef __cplusplus
}
#endif

#define configCPU_CLOCK_HZ                       (SystemCoreClock)
#define configTICK_RATE_HZ                       1000U
#define configTICK_TYPE_WIDTH_IN_BITS            TICK_TYPE_WIDTH_32_BITS
#define configUSE_PREEMPTION                     1
#define configUSE_TIME_SLICING                   1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION  0
#define configUSE_TICKLESS_IDLE                  0
#define configENABLE_MPU                         0
#define configMAX_PRIORITIES                     4U
#define configMINIMAL_STACK_SIZE                96U
#define configMAX_TASK_NAME_LEN                  12U
#define configSTACK_DEPTH_TYPE                   uint16_t
#define configUSE_TASK_NOTIFICATIONS             1
#define configUSE_MUTEXES                        1
#define configUSE_RECURSIVE_MUTEXES              0
#define configUSE_COUNTING_SEMAPHORES            0
#define configUSE_TIMERS                         0
#define configUSE_IDLE_HOOK                      0
#define configUSE_TICK_HOOK                      0
#define configUSE_MALLOC_FAILED_HOOK              0
#define configSUPPORT_STATIC_ALLOCATION          0
#define configSUPPORT_DYNAMIC_ALLOCATION         1
#define configTOTAL_HEAP_SIZE                    (15U * 1024U)
#define configCHECK_FOR_STACK_OVERFLOW            2
#define configCHECK_HANDLER_INSTALLATION         1
#define INCLUDE_vTaskDelete                      1
#define INCLUDE_vTaskDelay                       1
#define INCLUDE_vTaskSuspend                     1
#define INCLUDE_xTaskGetSchedulerState           1

/* ARMv6-M masks all IRQs with PRIMASK. This is the board convention for
 * RTOS-aware EXTI, using the STM32U0's two unshifted NVIC priority bits. */
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY        3U
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY   2U

#define configASSERT(condition) do { if (!(condition)) { WK_FreeRtosAssert(); } } while (0)

#endif
