# 44-STM32Fxxx_MPU9250_EKF_FreeRTOS

FreeRTOS version of `43-STM32Fxxx_MPU9250 _EKF` (bare-metal super-loop).

Kernel: FreeRTOS V8.2.1 from `..\00-STM32_LIBRARIES\FreeRTOS`, Keil port `portable\GCC\ARM_CM4F` (the RVDS port only builds with ARM Compiler 5; this project uses ARM Compiler 6 / armclang).
Target: NUCLEO_F411 (HSE or HSI). `User/main.c` is the FreeRTOS application. The project file already contains the FreeRTOS group, include paths and `USE_FREERTOS` for the **STM32F411_DISCOVERY** target.

## Keil setup (already done for STM32F411_DISCOVERY; repeat for other targets)
1. Options for Target -> Target: Floating Point Hardware = **Single Precision** (the CM4F port needs it).
2. Options for Target -> C/C++ -> Define: append `,USE_FREERTOS`.
3. Options for Target -> C/C++ -> Include Paths: add
   `..\00-STM32_LIBRARIES\FreeRTOS\include;..\00-STM32_LIBRARIES\FreeRTOS\portable\GCC\ARM_CM4F`
4. New group **FreeRTOS** with:
   `tasks.c`, `queue.c`, `list.c` (in `..\00-STM32_LIBRARIES\FreeRTOS`),
   `portable\GCC\ARM_CM4F\port.c`, `portable\MemMang\heap_4.c`.
   Do NOT add `cmsis_os.c` or `timers.c` (not used; saves code under the 32 KB limit).


## Tasks
| Task | Prio | Trigger | Work | Budget |
|---|---|---|---|---|
| ImuTask | 4 | every 5 ms (vTaskDelayUntil) | read MPU9250, EKF | ~0.9 ms |
| Supervisor | 3 | every 100 ms | heartbeats, IWDG, LED, stack marks | ~10 us |
| DisplayTask | 2 | notified by ImuTask every 2nd cycle | one OLED page | ~3.5 ms |

The I2C1 bus is shared through a mutex. DisplayTask only runs in the slack right after
ImuTask, one 128-byte page at a time, so the 5 ms deadline holds.

## Verifying on the board
Watch `rt_stats` in a Keil Watch window (cycle counts at 100 MHz, divide by 100 for us):
- `imu_exec_max_cyc` should stay well below 500000 (5 ms)
- `imu_overruns`, `imu_bus_timeouts` should stay 0
- `disp_page_max_cyc` ~350000 (3.5 ms)
- `stack_free_*` should stay above ~50 words

## Other changes made for this
- `stm32fxxx_it.c`: SVC/PendSV handlers come from FreeRTOS when `USE_FREERTOS` is set;
  SysTick also drives the RTOS tick once the scheduler runs.
- `imu_port.c/.h`: dt from the DWT cycle counter (was 1 ms resolution), gap limit
  `IMU_PORT_DT_MAX` = 50 ms (was 0.5 s), time base restarted after a bus recovery.
- `00-STM32_LIBRARIES/tm_stm32_ssd1306.c/.h`: added `TM_SSD1306_UpdatePage(page)`.
The bare-metal originals are in `43-STM32Fxxx_MPU9250 _EKF`.
