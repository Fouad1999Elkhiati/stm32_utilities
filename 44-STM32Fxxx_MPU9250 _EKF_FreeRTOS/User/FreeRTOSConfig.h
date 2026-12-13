/**
 * FreeRTOS configuration for 43-STM32Fxxx_MPU9250_EKF
 * Kernel: FreeRTOS V8.2.1 from ..\00-STM32_LIBRARIES\FreeRTOS
 * Port:   portable\GCC\ARM_CM4F (STM32F4xx, Keil ARM Compiler 6 / armclang, FPU on)
 *
 * Timing budget this config is sized for (STM32F411 @ 100 MHz, I2C1 @ 400 kHz):
 *   ImuTask      5 ms period   ~0.8 ms bus + <0.1 ms EKF
 *   DisplayTask  one 128-byte page (~3.5 ms bus) in the slack after ImuTask
 *   Supervisor   100 ms period, kicks the IWDG
 */
#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#if defined(__ICCARM__) || defined(__CC_ARM) || defined(__GNUC__) || defined(__ARMCC_VERSION)
    #include <stdint.h>
    extern uint32_t SystemCoreClock;
#endif

/* ---- Scheduler ---- */
#define configUSE_PREEMPTION                    1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 1      /* CLZ-based, Cortex-M */
#define configCPU_CLOCK_HZ                      ( SystemCoreClock )
#define configTICK_RATE_HZ                      ( ( TickType_t ) 1000 )  /* 1 ms tick, matches HAL/TM tick */
#define configMAX_PRIORITIES                    ( 6 )
#define configMINIMAL_STACK_SIZE                ( ( uint16_t ) 128 )     /* words */
#define configMAX_TASK_NAME_LEN                 ( 12 )
#define configUSE_16_BIT_TICKS                  0
#define configIDLE_SHOULD_YIELD                 1
#define configUSE_TASK_NOTIFICATIONS            1

/* ---- Memory ---- (F411 has 128 KB RAM; tasks + kernel need ~7 KB) */
#define configTOTAL_HEAP_SIZE                   ( ( size_t ) ( 12 * 1024 ) )

/* ---- Sync objects ---- */
#define configUSE_MUTEXES                       1      /* I2C1 bus mutex, with priority inheritance */
#define configUSE_RECURSIVE_MUTEXES             0
#define configUSE_COUNTING_SEMAPHORES           0
#define configQUEUE_REGISTRY_SIZE               4

/* ---- Software timers: not used (keeps code under the MDK-Lite 32 KB limit) ---- */
#define configUSE_TIMERS                        0
#define configUSE_CO_ROUTINES                   0
#define configMAX_CO_ROUTINE_PRIORITIES         ( 2 )

/* ---- Hooks and run-time checks ---- */
#define configUSE_IDLE_HOOK                     0
#define configUSE_TICK_HOOK                     0
#define configCHECK_FOR_STACK_OVERFLOW          2      /* pattern check on every switch */
#define configUSE_MALLOC_FAILED_HOOK            1
#define configUSE_TRACE_FACILITY                1
#define configGENERATE_RUN_TIME_STATS           0

/* ---- Optional API ---- */
#define INCLUDE_vTaskPrioritySet                0
#define INCLUDE_uxTaskPriorityGet               0
#define INCLUDE_vTaskDelete                     0
#define INCLUDE_vTaskCleanUpResources           0
#define INCLUDE_vTaskSuspend                    1
#define INCLUDE_vTaskDelayUntil                 1
#define INCLUDE_vTaskDelay                      1
#define INCLUDE_xTaskGetSchedulerState          1      /* used by SysTick_Handler */
#define INCLUDE_uxTaskGetStackHighWaterMark     1

/* ---- Cortex-M interrupt priorities ----
   STM32F4 has 4 priority bits; HAL_Init selects NVIC_PRIORITYGROUP_4.
   ISRs that call ...FromISR() APIs must have numeric priority >= 5. */
#ifdef __NVIC_PRIO_BITS
    #define configPRIO_BITS                     __NVIC_PRIO_BITS
#else
    #define configPRIO_BITS                     4
#endif
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY         0x0F
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY    0x05
#define configKERNEL_INTERRUPT_PRIORITY         ( configLIBRARY_LOWEST_INTERRUPT_PRIORITY << ( 8 - configPRIO_BITS ) )
#define configMAX_SYSCALL_INTERRUPT_PRIORITY    ( configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << ( 8 - configPRIO_BITS ) )

#define configASSERT( x ) if( ( x ) == 0 ) { taskDISABLE_INTERRUPTS(); for( ;; ); }

/* Map the port's handlers onto the CMSIS vector names.
   SysTick_Handler is NOT mapped: stm32fxxx_it.c keeps it so HAL_IncTick
   (TM_DELAY / HAL timeouts) keeps running, and calls xPortSysTickHandler. */
#define vPortSVCHandler     SVC_Handler
#define xPortPendSVHandler  PendSV_Handler

#endif /* FREERTOS_CONFIG_H */
