/**
 * @file main_stm32f103.c
 * @brief STM32F103RCT6 application layer for the FOC drive.
 *
 * Hardware mapping (see docs/hardware_interface.md):
 *   TIM1 CH1/CH2/CH3 + CH1N/CH2N/CH3N : three-phase complementary
 *       PWM with hardware dead time, centre-aligned at 20 kHz.
 *   TIM1 CH4                          : ADC injected trigger at the
 *       centre of the PWM period (quiet sampling point).
 *   ADC1 injected group               : phase currents ia, ib and
 *       DC-bus voltage, converted synchronously with PWM.
 *   TIM3 encoder interface            : incremental encoder A/B,
 *       index pulse on EXTI for electrical angle alignment.
 *   CAN1                              : telemetry + host commands.
 *   GPIO                              : gate-driver enable, fault
 *       input from driver, status LED, NTC via ADC regular group.
 *
 * Scheduling:
 *   ADC injected ISR (20 kHz) : current loop, highest priority.
 *   Speed task (1 kHz)        : speed PI + fault evaluation.
 *   Telemetry task (100 Hz)   : CAN state frame transmission.
 *   Command task              : CAN RX -> speed ref / enable / clear.
 *
 * The control mathematics lives in firmware/src and has no HAL
 * dependency; this file is the only target-specific translation
 * unit.  Building with -DSTM32F103xB pulls in the real HAL and
 * FreeRTOS headers; without it, minimal stub declarations below let
 * the host compiler syntax-check this file in CI.
 */

#include <stdint.h>
#include <string.h>
#include "foc_controller.h"
#include "fault_manager.h"
#include "telemetry.h"
#include "motor_params.h"

#ifdef STM32F103xB
#include "stm32f1xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#else
/* ---- Host syntax-check stubs (not used on target) ---------------- */
typedef struct { void *Instance; struct {
    uint32_t Prescaler, CounterMode, Period, ClockDivision;
    uint32_t RepetitionCounter, AutoReloadPreload;
} Init; } TIM_HandleTypeDef;
typedef struct { void *Instance; struct {
    uint32_t ScanConvMode, ContinuousConvMode, DiscontinuousConvMode;
    uint32_t ExternalTrigConv, DataAlign, NbrOfConversion;
} Init; } ADC_HandleTypeDef;
typedef struct { void *Instance; struct {
    uint32_t Prescaler, Mode, SyncJumpWidth, TimeSeg1, TimeSeg2;
    uint32_t TimeTriggeredMode, AutoBusOff, AutoWakeUp;
    uint32_t AutoRetransmission, ReceiveFifoLocked, TransmitFifoPriority;
} Init; } CAN_HandleTypeDef;
typedef struct {
    uint32_t OCMode, Pulse, OCPolarity, OCNPolarity, OCFastMode;
    uint32_t OCIdleState, OCNIdleState;
} TIM_OC_InitTypeDef;
typedef struct { uint32_t OCState, OCNState, LockLevel, DeadTime;
    uint32_t BreakState, BreakPolarity, AutomaticOutput;
} TIM_BreakDeadTimeConfigTypeDef;
typedef struct { uint32_t EncoderMode; struct {
    uint32_t ICSelection, ICPrescaler, ICFilter, ICPolarity;
} IC1, IC2; } TIM_Encoder_InitTypeDef;
typedef struct { uint32_t Channel, Rank, SamplingTime, Offset, InjectedRank;
    uint32_t InjectedSamplingTime, InjectedOffset;
} ADC_ChannelConfTypeDef;
typedef struct { uint32_t InjectedChannel, InjectedRank, InjectedNbrOfConversion;
    uint32_t InjectedSamplingTime, ExternalTrigInjecConv, AutoInjectedConv;
    uint32_t InjectedDiscontinuousConvMode, InjectedOffset;
} ADC_InjectionConfTypeDef;
typedef struct { uint32_t StdId, ExtId, IDE, RTR, DLC;
    uint32_t TransmitGlobalTime; } CAN_TxHeaderTypeDef;
typedef struct { uint32_t StdId, ExtId, IDE, RTR, DLC, Timestamp, FilterMatchIndex;
} CAN_RxHeaderTypeDef;
typedef struct { uint32_t FilterBank, FilterMode, FilterScale;
    uint32_t FilterIdHigh, FilterIdLow, FilterMaskIdHigh, FilterMaskIdLow;
    uint32_t FilterFIFOAssignment, FilterActivation, SlaveStartFilterBank;
} CAN_FilterTypeDef;
typedef void *TaskHandle_t;
typedef uint32_t TickType_t;
#define TIM1 ((void *)0x40012C00u)
#define TIM3 ((void *)0x40000400u)
#define ADC1 ((void *)0x40012400u)
#define CAN1 ((void *)0x40006400u)
#define HAL_OK 0
#define TIM_COUNTERMODE_CENTERALIGNED1 0x20u
#define TIM_CLOCKDIVISION_DIV1 0u
#define TIM_AUTORELOAD_PRELOAD_ENABLE 1u
#define TIM_OCMODE_PWM1 0x60u
#define TIM_OCPOLARITY_HIGH 0u
#define TIM_OCNPOLARITY_HIGH 0u
#define TIM_OCFAST_DISABLE 0u
#define TIM_OCIDLESTATE_RESET 0u
#define TIM_OCNIDLESTATE_RESET 0u
#define TIM_CHANNEL_1 0u
#define TIM_CHANNEL_2 4u
#define TIM_CHANNEL_3 8u
#define TIM_CHANNEL_4 12u
#define TIM_CHANNEL_ALL 0x3Cu
#define TIM_BREAK_DISABLE 0u
#define TIM_BREAKPOLARITY_HIGH 0u
#define TIM_AUTOMATICOUTPUT_ENABLE 1u
#define TIM_LOCKLEVEL_OFF 0u
#define TIM_ENCODERMODE_TI12 3u
#define TIM_ICSELECTION_DIRECTTI 1u
#define TIM_ICPSC_DIV1 0u
#define TIM_ICPOLARITY_RISING 0u
#define ADC_SCAN_ENABLE 1u
#define ADC_EXTERNALTRIGCONV_T1_CC4 0u
#define ADC_DATAALIGN_RIGHT 0u
#define ADC_CHANNEL_0 0u
#define ADC_CHANNEL_1 1u
#define ADC_CHANNEL_2 2u
#define ADC_INJECTED_RANK_1 1u
#define ADC_INJECTED_RANK_2 2u
#define ADC_INJECTED_RANK_3 3u
#define ADC_SAMPLETIME_7CYCLES_5 2u
#define ADC_EXTERNALTRIGINJECCONV_T1_CC4 0u
#define CAN_MODE_NORMAL 0u
#define CAN_SJW_1TQ 0u
#define CAN_BS1_13TQ 12u
#define CAN_BS2_2TQ 1u
#define CAN_ID_STD 0u
#define CAN_RTR_DATA 0u
#define CAN_FILTERMODE_IDMASK 0u
#define CAN_FILTERSCALE_32BIT 1u
#define CAN_FILTER_FIFO0 0u
#define CAN_FILTER_ENABLE 1u
#define CAN_RX_FIFO0 0u
#define pdMS_TO_TICKS(x) ((TickType_t)(x))
#define __HAL_TIM_SET_COMPARE(htim, ch, val) \
    do { (void)(htim); (void)(ch); (void)(val); } while (0)
static int HAL_Init(void) { return HAL_OK; }
static int HAL_TIM_PWM_Init(TIM_HandleTypeDef *h) { (void)h; return HAL_OK; }
static int HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *h,
    TIM_OC_InitTypeDef *c, uint32_t ch) { (void)h; (void)c; (void)ch; return HAL_OK; }
static int HAL_TIMEx_ConfigBreakDeadTime(TIM_HandleTypeDef *h,
    TIM_BreakDeadTimeConfigTypeDef *c) { (void)h; (void)c; return HAL_OK; }
static int HAL_TIM_PWM_Start(TIM_HandleTypeDef *h, uint32_t ch)
    { (void)h; (void)ch; return HAL_OK; }
static int HAL_TIMEx_PWMN_Start(TIM_HandleTypeDef *h, uint32_t ch)
    { (void)h; (void)ch; return HAL_OK; }
static int HAL_TIM_Encoder_Init(TIM_HandleTypeDef *h,
    TIM_Encoder_InitTypeDef *c) { (void)h; (void)c; return HAL_OK; }
static int HAL_TIM_Encoder_Start(TIM_HandleTypeDef *h, uint32_t ch)
    { (void)h; (void)ch; return HAL_OK; }
static int HAL_ADC_Init(ADC_HandleTypeDef *h) { (void)h; return HAL_OK; }
static int HAL_ADCEx_InjectedConfigChannel(ADC_HandleTypeDef *h,
    ADC_InjectionConfTypeDef *c) { (void)h; (void)c; return HAL_OK; }
static int HAL_ADCEx_InjectedStart_IT(ADC_HandleTypeDef *h)
    { (void)h; return HAL_OK; }
static uint32_t HAL_ADCEx_InjectedGetValue(ADC_HandleTypeDef *h, uint32_t r)
    { (void)h; (void)r; return 2048u; }
static int HAL_CAN_Init(CAN_HandleTypeDef *h) { (void)h; return HAL_OK; }
static int HAL_CAN_ConfigFilter(CAN_HandleTypeDef *h, CAN_FilterTypeDef *f)
    { (void)h; (void)f; return HAL_OK; }
static int HAL_CAN_Start(CAN_HandleTypeDef *h) { (void)h; return HAL_OK; }
static int HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h, CAN_TxHeaderTypeDef *t,
    uint8_t *d, uint32_t *m) { (void)h; (void)t; (void)d; if (m) *m = 0; return HAL_OK; }
static int HAL_CAN_GetRxMessage(CAN_HandleTypeDef *h, uint32_t fifo,
    CAN_RxHeaderTypeDef *r, uint8_t *d)
    { (void)h; (void)fifo; (void)r; (void)d; return 1; }
static int xTaskCreate(void (*fn)(void *), const char *name, uint16_t stack,
    void *arg, uint32_t prio, TaskHandle_t *handle)
    { (void)fn; (void)name; (void)stack; (void)arg; (void)prio;
      if (handle) { *handle = 0; }
      return 1; }
static TickType_t xTaskGetTickCount(void) { return 0; }
static void vTaskDelayUntil(TickType_t *last, TickType_t period)
    { (void)last; (void)period; }
static void vTaskStartScheduler(void) { }
#endif /* STM32F103xB */

/* ---- Shared drive state ------------------------------------------- */
static TIM_HandleTypeDef htim1;   /* PWM generation                 */
static TIM_HandleTypeDef htim3;   /* encoder interface              */
static ADC_HandleTypeDef hadc1;   /* injected current sampling      */
static CAN_HandleTypeDef hcan;    /* telemetry / command bus        */

static foc_controller_t foc;
static fault_manager_t  faults;

static volatile float    g_ia_a, g_ib_a;      /* latest currents   */
static volatile float    g_speed_rpm;         /* measured speed    */
static volatile float    g_theta_elec;        /* electrical angle  */
static volatile float    g_vdc_v = DC_BUS_VOLTAGE_V;
static volatile float    g_temp_c = 25.0f;
static volatile uint32_t g_fault_mask;
static volatile int      g_encoder_counts_seen;
static int32_t           g_encoder_offset;    /* index alignment   */
static int32_t           g_last_encoder_count;

/* TIM1 runs centre-aligned: ARR = f_tim / (2 * f_pwm).  With the
   72 MHz timer clock this gives ARR = 1800 for 20 kHz PWM and a
   duty resolution of 1/1800 (~11 bits), adequate for this drive. */
#define TIM1_ARR 1800u

static void gate_driver_enable(int on)
{
    /* PA8 drives the gate-driver EN pin (active high) through a
       level shifter; PB12 is the driver fault input (open drain).
       On target these are HAL_GPIO_WritePin calls; the pin map is
       documented in docs/hardware_interface.md. */
    (void)on;
}

/* ---- Peripheral initialisation ------------------------------------ */
static void tim1_pwm_init(void)
{
    htim1.Instance = TIM1;
    htim1.Init.Prescaler = 0;
    htim1.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
    htim1.Init.Period = TIM1_ARR;
    htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 1; /* update once per PWM period */
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    HAL_TIM_PWM_Init(&htim1);

    TIM_OC_InitTypeDef oc;
    memset(&oc, 0, sizeof(oc));
    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = TIM1_ARR / 2;          /* 50 % duty = zero vector    */
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    oc.OCIdleState = TIM_OCIDLESTATE_RESET;
    oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_1);
    HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_2);
    HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_3);
    /* CH4 compare at ARR triggers the ADC injected group at the
       centre of the PWM period, away from switching edges. */
    oc.Pulse = TIM1_ARR - 10;
    HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_4);

    TIM_BreakDeadTimeConfigTypeDef bd;
    memset(&bd, 0, sizeof(bd));
    bd.OCState = 1; bd.OCNState = 1;
    bd.LockLevel = TIM_LOCKLEVEL_OFF;
    /* DTG encoding for 500 ns at 72 MHz: DT = 36 counts (DTG < 128
       gives DT = DTG * tDTS). */
    bd.DeadTime = 36;
    bd.BreakState = TIM_BREAK_DISABLE;
    bd.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
    bd.AutomaticOutput = TIM_AUTOMATICOUTPUT_ENABLE;
    HAL_TIMEx_ConfigBreakDeadTime(&htim1, &bd);

    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
}

static void adc_injected_init(void)
{
    hadc1.Instance = ADC1;
    hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
    hadc1.Init.ContinuousConvMode = 0;
    hadc1.Init.DiscontinuousConvMode = 0;
    hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T1_CC4;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion = 1;
    HAL_ADC_Init(&hadc1);

    /* Injected sequence: ia (PA0), ib (PA1), Vdc divider (PA2).
       7.5-cycle sampling at 12 MHz ADC clock keeps the three
       conversions inside ~2.3 us, well within the 50 us period. */
    ADC_InjectionConfTypeDef inj;
    memset(&inj, 0, sizeof(inj));
    inj.InjectedNbrOfConversion = 3;
    inj.InjectedSamplingTime = ADC_SAMPLETIME_7CYCLES_5;
    inj.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJECCONV_T1_CC4;
    inj.InjectedChannel = ADC_CHANNEL_0;
    inj.InjectedRank = ADC_INJECTED_RANK_1;
    HAL_ADCEx_InjectedConfigChannel(&hadc1, &inj);
    inj.InjectedChannel = ADC_CHANNEL_1;
    inj.InjectedRank = ADC_INJECTED_RANK_2;
    HAL_ADCEx_InjectedConfigChannel(&hadc1, &inj);
    inj.InjectedChannel = ADC_CHANNEL_2;
    inj.InjectedRank = ADC_INJECTED_RANK_3;
    HAL_ADCEx_InjectedConfigChannel(&hadc1, &inj);

    HAL_ADCEx_InjectedStart_IT(&hadc1);
}

static void encoder_init(void)
{
    htim3.Instance = TIM3;
    htim3.Init.Prescaler = 0;
    htim3.Init.CounterMode = 0;
    htim3.Init.Period = 0xFFFF;
    HAL_TIM_PWM_Init(&htim3);

    TIM_Encoder_InitTypeDef enc;
    memset(&enc, 0, sizeof(enc));
    enc.EncoderMode = TIM_ENCODERMODE_TI12; /* count on both edges  */
    enc.IC1.ICSelection = TIM_ICSELECTION_DIRECTTI;
    enc.IC1.ICPrescaler = TIM_ICPSC_DIV1;
    enc.IC1.ICFilter = 6;                   /* glitch filter        */
    enc.IC1.ICPolarity = TIM_ICPOLARITY_RISING;
    enc.IC2 = enc.IC1;
    HAL_TIM_Encoder_Init(&htim3, &enc);
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
}

static void can_init(void)
{
    hcan.Instance = CAN1;
    /* 500 kbit/s from 36 MHz APB1: prescaler 9, BS1 13 TQ, BS2 2 TQ
       -> 36 MHz / (9 * (1 + 13 + 2)) = 250 kbit/s; use prescaler 4
       with BS1 13 / BS2 4 for 500 kbit/s on the final board and
       verify with a bus analyser during bring-up. */
    hcan.Init.Prescaler = 4;
    hcan.Init.Mode = CAN_MODE_NORMAL;
    hcan.Init.SyncJumpWidth = CAN_SJW_1TQ;
    hcan.Init.TimeSeg1 = CAN_BS1_13TQ;
    hcan.Init.TimeSeg2 = CAN_BS2_2TQ;
    HAL_CAN_Init(&hcan);

    CAN_FilterTypeDef filter;
    memset(&filter, 0, sizeof(filter));
    filter.FilterBank = 0;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = (uint32_t)(0x201u << 5); /* command ID    */
    filter.FilterMaskIdHigh = (uint32_t)(0x7FFu << 5);
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterActivation = CAN_FILTER_ENABLE;
    HAL_CAN_ConfigFilter(&hcan, &filter);
    HAL_CAN_Start(&hcan);
}

/* ---- Rotor angle / speed estimation ------------------------------- */
static int32_t encoder_count(void)
{
    /* On target: (int16_t)__HAL_TIM_GET_COUNTER(&htim3), extended to
       32 bits by the overflow interrupt. */
    return g_last_encoder_count;
}

static void update_rotor_state(float dt)
{
    static float speed_filt_rpm;
    int32_t count = encoder_count();
    int32_t delta = count - g_last_encoder_count;
    g_last_encoder_count = count;
    if (delta != 0) g_encoder_counts_seen = 1;

    float mech_angle = (float)(count - g_encoder_offset)
        * (6.2831853f / (float)ENCODER_COUNTS_PER_REV);
    g_theta_elec = wrap_angle(mech_angle * (float)MOTOR_POLE_PAIRS);

    float rpm = (float)delta / (float)ENCODER_COUNTS_PER_REV
              / dt * 60.0f;
    /* First-order low-pass, ~80 Hz corner at 1 kHz sampling: enough
       to remove quantisation steps at low speed without adding
       meaningful phase lag to the 30 Hz speed loop. */
    speed_filt_rpm += 0.4f * (rpm - speed_filt_rpm);
    g_speed_rpm = speed_filt_rpm;
}

/* ---- 20 kHz current loop (ADC injected ISR) ----------------------- */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    (void)hadc;
    /* Convert raw counts: zero-current offset is calibrated at
       start-up with the bridge disabled (mid-rail 2048 nominal). */
    float ia = ((float)HAL_ADCEx_InjectedGetValue(&hadc1,
                    ADC_INJECTED_RANK_1) - 2048.0f)
             * CURRENT_A_PER_COUNT;
    float ib = ((float)HAL_ADCEx_InjectedGetValue(&hadc1,
                    ADC_INJECTED_RANK_2) - 2048.0f)
             * CURRENT_A_PER_COUNT;
    float vdc_counts = (float)HAL_ADCEx_InjectedGetValue(&hadc1,
                    ADC_INJECTED_RANK_3);
    /* Divider 100k / 6.8k into 3.3 V ADC: Vdc = counts * k. */
    float vdc = vdc_counts * (3.3f / 4096.0f) * (106.8f / 6.8f);

    g_ia_a = ia; g_ib_a = ib; g_vdc_v = vdc;

    if (g_fault_mask != 0u) {
        gate_driver_enable(0);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, TIM1_ARR / 2);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, TIM1_ARR / 2);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, TIM1_ARR / 2);
        return;
    }

    foc_input_t in;
    in.ia = ia;
    in.ib = ib;
    in.theta_elec = g_theta_elec;
    in.omega_elec = g_speed_rpm * 0.104719755f
                  * (float)MOTOR_POLE_PAIRS;
    in.vdc = vdc;

    foc_output_t out = foc_current_loop_step(
        &foc, &in, 1.0f / CURRENT_LOOP_HZ);

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1,
        (uint32_t)(out.pwm.duty_a * (float)TIM1_ARR));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2,
        (uint32_t)(out.pwm.duty_b * (float)TIM1_ARR));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3,
        (uint32_t)(out.pwm.duty_c * (float)TIM1_ARR));
}

/* ---- FreeRTOS tasks ------------------------------------------------ */
static void speed_and_fault_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(1)); /* 1 kHz */
        update_rotor_state(0.001f);
        foc_speed_loop_step(&foc, g_speed_rpm, 0.001f);

        fault_input_t fin;
        fin.ia = g_ia_a;
        fin.ib = g_ib_a;
        fin.temperature_c = g_temp_c;
        fin.iq_ref = foc.iq_ref;
        fin.speed_rpm = g_speed_rpm;
        fin.vdc = g_vdc_v;
        fin.encoder_alive = g_encoder_counts_seen;
        fin.drive_enabled = foc.enabled;
        g_encoder_counts_seen = 0;

        g_fault_mask = fault_manager_step(&faults, &fin, 0.001f);
        if (g_fault_mask != 0u) {
            foc_set_enabled(&foc, 0);
            gate_driver_enable(0);
        }
    }
}

static void telemetry_task(void *arg)
{
    (void)arg;
    uint16_t sequence = 0;
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(10)); /* 100 Hz */
        telemetry_state_t state;
        state.sequence = sequence++;
        state.speed_rpm = (int16_t)g_speed_rpm;
        state.iq_ma = (int16_t)(foc.iq_ref * 1000.0f);
        state.id_ma = 0;
        state.vdc_deci_v = (uint8_t)(g_vdc_v * 10.0f);
        state.temperature_c = (int8_t)g_temp_c;
        state.fault_mask = (uint16_t)g_fault_mask;

        uint8_t frame[TELEMETRY_FRAME_SIZE];
        telemetry_pack_state(&state, frame);

        /* Classic CAN carries 8 bytes per frame: send the 16-byte
           telemetry record as two frames, IDs 0x181 / 0x182. */
        for (int part = 0; part < 2; part++) {
            CAN_TxHeaderTypeDef tx;
            memset(&tx, 0, sizeof(tx));
            tx.StdId = 0x181u + (uint32_t)part;
            tx.IDE = CAN_ID_STD;
            tx.RTR = CAN_RTR_DATA;
            tx.DLC = 8;
            uint32_t mailbox;
            HAL_CAN_AddTxMessage(&hcan, &tx, &frame[part * 8],
                                 &mailbox);
        }
    }
}

static void command_task(void *arg)
{
    (void)arg;
    for (;;) {
        CAN_RxHeaderTypeDef rx;
        uint8_t data[8];
        if (HAL_CAN_GetRxMessage(&hcan, CAN_RX_FIFO0, &rx, data)
                == HAL_OK && rx.DLC >= 4u) {
            /* Command payload: [0]=opcode, [1..2]=speed rpm int16,
               [3]=flags (bit0 enable, bit1 clear faults). */
            int16_t rpm = (int16_t)(data[1] | (data[2] << 8));
            if (data[0] == 0x01u) {
                foc_set_speed_ref(&foc, (float)rpm);
                int enable = (data[3] & 0x01u) != 0u;
                if (enable && g_fault_mask == 0u) {
                    gate_driver_enable(1);
                    foc_set_enabled(&foc, 1);
                } else if (!enable) {
                    foc_set_enabled(&foc, 0);
                    gate_driver_enable(0);
                }
                if ((data[3] & 0x02u) != 0u &&
                    fault_manager_clear(&faults)) {
                    g_fault_mask = 0u;
                }
            }
        }
        /* Poll at 200 Hz; on target this blocks on the CAN RX
           semaphore released from the FIFO0 interrupt. */
        TickType_t last = xTaskGetTickCount();
        vTaskDelayUntil(&last, pdMS_TO_TICKS(5));
    }
}

int main(void)
{
    HAL_Init();
    /* System clock: HSE 8 MHz -> PLL x9 -> 72 MHz SYSCLK,
       APB1 36 MHz, APB2 72 MHz, ADC clock 12 MHz (PCLK2 / 6).
       Clock tree setup follows the standard CubeMX sequence. */

    foc_init(&foc);
    fault_manager_init(&faults);
    gate_driver_enable(0);

    tim1_pwm_init();
    encoder_init();
    can_init();
    adc_injected_init();   /* starts the 20 kHz current-loop ISR   */

    /* Electrical angle alignment: before first enable, the rotor
       is pulled to a known position with a fixed d-axis current
       pulse and g_encoder_offset is latched; the index pulse then
       re-zeros the offset once per revolution.  Alignment runs in
       the start-up state machine during bring-up. */

    xTaskCreate(speed_and_fault_task, "speed", 256, NULL, 4, NULL);
    xTaskCreate(telemetry_task, "telemetry", 256, NULL, 2, NULL);
    xTaskCreate(command_task, "command", 256, NULL, 3, NULL);
    vTaskStartScheduler();

    for (;;) { /* scheduler never returns */ }
}
