/**
 * Attitude estimation on STM32F411 with MPU9250 + SSD1306 using an EKF,
 * scheduled with FreeRTOS so the filter runs at the sensor rate.
 *
 * FreeRTOS version of 43-STM32Fxxx_MPU9250_EKF (the bare-metal super-loop).
 * USE_FREERTOS must be defined in the target's C/C++ defines (already set
 * for STM32F411_DISCOVERY; see README.md for other targets).
 *
 *   I2C1: PB6 = SCL, PB7 = SDA (shared by MPU9250 and SSD1306)
 *   LED:  PA5
 *
 * ------------------------------------------------------------------
 * Task set (rate-monotonic: shortest period = highest priority)
 *
 *   Task         Prio  Period / trigger         Work                     Budget
 *   ImuTask       4    5 ms, vTaskDelayUntil    read IMU (bus), EKF       ~0.9 ms
 *   Supervisor    3    100 ms                   heartbeats, IWDG, LED     ~10 us
 *   DisplayTask   2    notified by ImuTask      1 OLED page (bus)         ~3.5 ms
 *   Idle          0
 *
 * Bus timeline inside one 10 ms window (DISPLAY_SLOT_DIV = 2):
 *
 *   0 ms      ~0.9     ~4.4      5 ms     ~5.9          10 ms
 *   |ImuTask|DisplayTask page|  idle |ImuTask| idle ...    |
 *
 * DisplayTask only starts after ImuTask has released the bus and finishes
 * before the next ImuTask release, so the 5 ms deadline is met by
 * construction. The I2C mutex is still taken on both sides as a guard:
 * if a display transfer ever overruns, ImuTask waits at most
 * IMU_BUS_WAIT_MS and then skips that sample instead of blocking.
 *
 * A full screen (8 pages) takes 80 ms of page slots, so the display
 * refreshes at DISPLAY_PERIOD_MS (10 Hz) without ever holding the bus
 * for the ~25 ms that TM_SSD1306_UpdateScreen needs.
 * ------------------------------------------------------------------
 */

/* Include core modules */
#include "stm32fxxx_hal.h"

/* Include my libraries here */
#include "defines.h"
#include "tm_stm32_disco.h"
#include "tm_stm32_delay.h"
#include "tm_stm32_ssd1306.h"
#include "tm_stm32_fonts.h"

/* RTOS */
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

/* EKF application */
#include "ekf.h"
#include "imu_port.h"

#ifndef USE_FREERTOS
#error "Define USE_FREERTOS in Options for Target -> C/C++ -> Define (stm32fxxx_it.c needs it too)"
#endif

/* ---------------------------------------------------------------- */
/* Configuration                                                      */
/* ---------------------------------------------------------------- */

/* Set to 1 only after the magnetometer has been calibrated and MAG_REF
   holds the local field direction (with inclination). Uncalibrated mag
   updates corrupt yaw and also pull roll/pitch. */
#define EKF_USE_MAG          0

#define IMU_PERIOD_MS        5      /* 200 Hz = MPU9250 output rate (SMPLRT_DIV = 4) */
#define IMU_BUS_WAIT_MS      2      /* max wait for the bus before skipping a sample  */
#define DISPLAY_SLOT_DIV     2      /* one display page every N IMU periods           */
#define DISPLAY_PERIOD_MS    100    /* new frame rendered at 10 Hz                    */
#define SUPERVISOR_PERIOD_MS 100
#define HEARTBEAT_MAX_MS     500    /* a task silent for longer stops the IWDG kicks  */

/* Stack sizes in words (4 bytes). ekf_predict alone uses ~450 B. */
#define IMU_STACK_WORDS      512
#define DISPLAY_STACK_WORDS  384
#define SUPER_STACK_WORDS    192

#define PRIO_IMU             4
#define PRIO_SUPERVISOR      3
#define PRIO_DISPLAY         2

#define RAD2DEG              57.29578f

/* ---------------------------------------------------------------- */
/* Shared state                                                       */
/* ---------------------------------------------------------------- */

static ekf_t             ekf;          /* owned by ImuTask only */
static SemaphoreHandle_t i2c_mutex;    /* guards I2C1: MPU9250 + SSD1306 */
static TaskHandle_t      h_imu, h_display, h_super;

/* Snapshot published by ImuTask, read by DisplayTask (copied under a
   critical section: 6 floats, a few hundred ns). */
typedef struct {
    float roll, pitch, yaw;
    float bias[3];
} attitude_t;

static attitude_t att_shared;

/* Heartbeats: tick count of each task's last completed cycle */
static volatile TickType_t hb_imu, hb_display;

/* Timing statistics -- add to a Keil Watch window to verify the budget.
   Cycle counts are DWT->CYCCNT ticks; divide by 100 for us at 100 MHz. */
volatile struct {
    uint32_t imu_exec_max_cyc;    /* worst ImuTask execution time            */
    uint32_t imu_exec_last_cyc;
    uint32_t imu_overruns;        /* cycles that finished past their deadline */
    uint32_t imu_bus_timeouts;    /* samples skipped: bus held too long       */
    uint32_t imu_bad_samples;     /* imu_port_read returned 0                 */
    uint32_t disp_page_max_cyc;   /* worst single-page transfer time          */
    uint32_t disp_errors;
    UBaseType_t stack_free_imu;   /* words never used (high-water mark)       */
    UBaseType_t stack_free_disp;
    UBaseType_t stack_free_super;
} rt_stats;

/* ---------------------------------------------------------------- */
/* Independent watchdog (direct registers, no extra library file)     */
/* ---------------------------------------------------------------- */

static void iwdg_start(void)
{
    /* LSI ~32 kHz (17..47 kHz). /32 prescaler, reload 1500
       -> timeout 1.0 s (fast LSI) .. 2.8 s (slow LSI).
       Must exceed the ~350 ms bus recovery in imu_port. */
    DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;   /* pause while halted in the debugger */
    IWDG->KR  = 0xCCCC;           /* start (also starts LSI) */
    IWDG->KR  = 0x5555;           /* unlock PR/RLR           */
    IWDG->PR  = 3;                /* /32                     */
    IWDG->RLR = 1500;
    while (IWDG->SR) { }          /* wait for registers to update */
    IWDG->KR  = 0xAAAA;           /* reload                  */
}

static void iwdg_kick(void)
{
    IWDG->KR = 0xAAAA;
}

/* ---------------------------------------------------------------- */
/* Display helpers (unchanged from main.c, no stdio)                  */
/* ---------------------------------------------------------------- */

static char* putu(char *p, uint32_t v)
{
    char tmp[12];
    int8_t n = 0;

    if (v == 0) { *p++ = '0'; return p; }
    while (v) { tmp[n++] = (char)('0' + (v % 10)); v /= 10; }
    while (n--) *p++ = tmp[n];
    return p;
}

static void fmt(char *dst, const char *label, float val)
{
    char *p = dst;
    uint32_t scaled, frac;

    while (*label) *p++ = *label++;

    if (val < 0.0f) { *p++ = '-'; val = -val; }
    if (!(val < 9999.0f)) val = 9999.0f;   /* also catches NaN and inf */

    scaled = (uint32_t)(val * 100.0f + 0.5f);

    p = putu(p, scaled / 100);
    *p++ = '.';
    frac = scaled % 100;
    *p++ = (char)('0' + (frac / 10));
    *p++ = (char)('0' + (frac % 10));
    *p   = '\0';
}

static void draw_line(int y, const char *label, float value)
{
    char buf[24];
    fmt(buf, label, value);
    TM_SSD1306_GotoXY(0, y);
    TM_SSD1306_Puts(buf, &TM_Font_7x10, SSD1306_COLOR_WHITE);
}

static void fail_blink(void)
{
    while (1) {
        TM_DISCO_LedToggle(LED_GREEN);
        Delayms(80);
    }
}

/* ---------------------------------------------------------------- */
/* ImuTask -- hard 5 ms period                                        */
/* ---------------------------------------------------------------- */

static void ImuTask(void *arg)
{
    imu_sample_t sample;
    attitude_t   a;
    TickType_t   wake = xTaskGetTickCount();
    uint32_t     cycle = 0, t0, exec;
    int          ok;

    (void)arg;

    for (;;) {
        /* Absolute-time release: no drift, unlike Delayms after the work. */
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(IMU_PERIOD_MS));
        t0 = DWT->CYCCNT;

        /* 1. Bus phase -- keep it as short as possible */
        ok = 0;
        if (xSemaphoreTake(i2c_mutex, pdMS_TO_TICKS(IMU_BUS_WAIT_MS)) == pdTRUE) {
            ok = imu_port_read(&sample);
            xSemaphoreGive(i2c_mutex);
        } else {
            rt_stats.imu_bus_timeouts++;
        }

        /* 2. Let the display use the bus in the rest of this period */
        if (++cycle % DISPLAY_SLOT_DIV == 0)
            xTaskNotifyGive(h_display);

        /* 3. Filter -- CPU only, no bus */
        if (ok) {
            ekf_predict(&ekf, sample.gyro, sample.dt);
            ekf_update_accel(&ekf, sample.acc);
#if EKF_USE_MAG
            if (sample.mag_new && sample.mag_valid)
                ekf_update_mag(&ekf, sample.mag);
#endif
            ekf_euler(&ekf, &a.roll, &a.pitch, &a.yaw);
            a.bias[0] = ekf.bias[0];
            a.bias[1] = ekf.bias[1];
            a.bias[2] = ekf.bias[2];

            taskENTER_CRITICAL();
            att_shared = a;
            taskEXIT_CRITICAL();
        } else {
            rt_stats.imu_bad_samples++;
        }

        /* 4. Deadline bookkeeping */
        exec = DWT->CYCCNT - t0;
        rt_stats.imu_exec_last_cyc = exec;
        if (exec > rt_stats.imu_exec_max_cyc)
            rt_stats.imu_exec_max_cyc = exec;
        if ((TickType_t)(xTaskGetTickCount() - wake) >= pdMS_TO_TICKS(IMU_PERIOD_MS))
            rt_stats.imu_overruns++;

        hb_imu = xTaskGetTickCount();
    }
}

/* ---------------------------------------------------------------- */
/* DisplayTask -- soft, runs in ImuTask's slack                       */
/* ---------------------------------------------------------------- */

static void DisplayTask(void *arg)
{
    attitude_t a;
    int8_t     page = -1;          /* -1: no frame in flight; 0..7: next page to send */
    TickType_t last_render = 0;
    uint32_t   t0, dtc;
    uint8_t    ok;

    (void)arg;

    for (;;) {
        /* Wait until ImuTask has just finished with the bus */
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        hb_display = xTaskGetTickCount();

        if (page < 0) {
            /* Between frames: render a new one when due. Rendering is
               CPU-only and gets its own slot, so no slot does render + page. */
            if ((TickType_t)(xTaskGetTickCount() - last_render) < pdMS_TO_TICKS(DISPLAY_PERIOD_MS))
                continue;
            last_render = xTaskGetTickCount();

            taskENTER_CRITICAL();
            a = att_shared;
            taskEXIT_CRITICAL();

            TM_SSD1306_Fill(SSD1306_COLOR_BLACK);
            draw_line( 0, "R:",  a.roll    * RAD2DEG);
            draw_line(10, "P:",  a.pitch   * RAD2DEG);
            draw_line(20, "Y:",  a.yaw     * RAD2DEG);
            draw_line(30, "bx:", a.bias[0] * RAD2DEG);
            draw_line(40, "by:", a.bias[1] * RAD2DEG);
            draw_line(50, "bz:", a.bias[2] * RAD2DEG);

            page = 0;              /* page 0 goes out in the next slot */
            continue;
        }

        /* Send one page. Never wait for the bus: if it is busy, retry next slot. */
        if (xSemaphoreTake(i2c_mutex, 0) != pdTRUE)
            continue;

        t0  = DWT->CYCCNT;
        ok  = TM_SSD1306_UpdatePage((uint8_t)page);
        dtc = DWT->CYCCNT - t0;
        xSemaphoreGive(i2c_mutex);

        if (dtc > rt_stats.disp_page_max_cyc)
            rt_stats.disp_page_max_cyc = dtc;

        if (!ok) {
            rt_stats.disp_errors++;
            page = -1;             /* drop the frame; imu_port recovers the bus */
            continue;
        }

        if (++page >= SSD1306_HEIGHT / 8)
            page = -1;             /* frame complete */
    }
}

/* ---------------------------------------------------------------- */
/* Supervisor -- watchdog, LED, stack monitoring                      */
/* ---------------------------------------------------------------- */

static void SupervisorTask(void *arg)
{
    TickType_t wake = xTaskGetTickCount();
    TickType_t now;

    (void)arg;

    iwdg_start();

    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(SUPERVISOR_PERIOD_MS));
        now = xTaskGetTickCount();

        /* Kick only while every task is alive. A stuck task stops the
           kicks and the IWDG resets the MCU after ~1-3 s. */
        if ((TickType_t)(now - hb_imu)     < pdMS_TO_TICKS(HEARTBEAT_MAX_MS) &&
            (TickType_t)(now - hb_display) < pdMS_TO_TICKS(HEARTBEAT_MAX_MS))
            iwdg_kick();

        if (imu_port_bus_ok())
            TM_DISCO_LedOn(LED_GREEN);
        else
            TM_DISCO_LedOff(LED_GREEN);

        rt_stats.stack_free_imu   = uxTaskGetStackHighWaterMark(h_imu);
        rt_stats.stack_free_disp  = uxTaskGetStackHighWaterMark(h_display);
        rt_stats.stack_free_super = uxTaskGetStackHighWaterMark(NULL);
    }
}

/* ---------------------------------------------------------------- */
/* FreeRTOS hooks                                                     */
/* ---------------------------------------------------------------- */

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask; (void)pcTaskName;
    taskDISABLE_INTERRUPTS();
    for (;;) { }                   /* IWDG resets; inspect pcTaskName in the debugger */
}

void vApplicationMallocFailedHook(void)
{
    taskDISABLE_INTERRUPTS();
    for (;;) { }                   /* raise configTOTAL_HEAP_SIZE */
}

/* ---------------------------------------------------------------- */

int main(void)
{
    ekf_cfg_t cfg;

    /* --- Bare-metal bring-up, before the scheduler. Blocking delays are
       fine here: no deadlines exist yet. TM_DELAY_Init enables the DWT
       cycle counter that imu_port uses for dt. --- */
    TM_RCC_InitSystem();
    HAL_Init();                    /* also sets NVIC_PRIORITYGROUP_4, required by FreeRTOS */
    TM_DELAY_Init();
    TM_DISCO_LedInit();

    Delayms(300);

    if (!TM_SSD1306_Init())        /* brings up shared I2C1 */
        fail_blink();

    TM_SSD1306_Fill(SSD1306_COLOR_BLACK);
    TM_SSD1306_GotoXY(0, 20);
    TM_SSD1306_Puts("Starting RTOS", &TM_Font_7x10, SSD1306_COLOR_WHITE);
    TM_SSD1306_UpdateScreen();     /* the only full 25 ms update, before deadlines */

    if (!imu_port_init()) {
        TM_SSD1306_Fill(SSD1306_COLOR_BLACK);
        TM_SSD1306_GotoXY(0, 20);
        TM_SSD1306_Puts("MPU9250 FAIL", &TM_Font_7x10, SSD1306_COLOR_WHITE);
        TM_SSD1306_UpdateScreen();
        while (1);
    }

    cfg.gyro_noise  = 0.01f;
    cfg.bias_noise  = 0.0005f;
    cfg.accel_noise = 0.05f;
    cfg.mag_noise   = 0.10f;
    cfg.mag_ref[0]  = 1.0f;        /* placeholder until calibrated */
    cfg.mag_ref[1]  = 0.0f;
    cfg.mag_ref[2]  = 0.0f;
    ekf_init(&ekf, &cfg);

    /* --- RTOS objects --- */
    i2c_mutex = xSemaphoreCreateMutex();
    configASSERT(i2c_mutex);

    configASSERT(xTaskCreate(ImuTask,        "imu",   IMU_STACK_WORDS,     NULL, PRIO_IMU,        &h_imu)     == pdPASS);
    configASSERT(xTaskCreate(DisplayTask,    "disp",  DISPLAY_STACK_WORDS, NULL, PRIO_DISPLAY,    &h_display) == pdPASS);
    configASSERT(xTaskCreate(SupervisorTask, "super", SUPER_STACK_WORDS,   NULL, PRIO_SUPERVISOR, &h_super)   == pdPASS);

    hb_imu = hb_display = 0;

    vTaskStartScheduler();         /* does not return */

    for (;;) { }
}
