#include "motor_2s_telemetry.h"

#include "adc.h"
#include "motor_forward_20s_test.h"
#include "pb3_buzzer.h"
#include "usart.h"

#include <stdio.h>

/*
 * 按野火示例的风格保持流程直观：定时读ADC，定时拼一行文本并发送。
 * 所有操作都在主循环执行，不在中断里打印；串口最多等待20 ms。
 */
#define ADC_SAMPLE_MS       10U
#define REPORT_IDLE_MS     500U
#define REPORT_RUN_MS      100U
#define UART_TIMEOUT_MS     20U
#define REFERENCE_SAMPLES   32U

volatile bool g_motor_2s_voltage_ready = false;
/* 最近一次ADC原始值，以及上电32次采样得到的参考平均值。 */
volatile uint32_t g_motor_2s_adc_raw = 0U;
volatile uint32_t g_motor_2s_adc_reference_raw = 0U;
/* 根据7.75 V单点参考换算的当前电压和本次上电最低电压。 */
volatile uint32_t g_motor_2s_battery_mv = 0U;
volatile uint32_t g_motor_2s_min_battery_mv = 0U;
/* ADC或UART HAL调用失败的累计次数，仅用于调试观察。 */
volatile uint32_t g_motor_2s_adc_error_count = 0U;
volatile uint32_t g_motor_2s_uart_error_count = 0U;

static uint32_t last_adc_ms;
static uint32_t last_report_ms;
static uint32_t reference_sum;
static uint32_t reference_count;
static uint8_t last_state;
static bool last_buzzer_state;
static char report[240];

/**
 * @brief  读取一次PC3/ADC1电池分压，并更新当前/最低电压。
 * @note   上电后的前32次采样用于把ADC平均值临时对应到7.75 V。
 */
static void Read_Battery(void)
{
  uint32_t raw;
  uint32_t voltage_numerator;

  if (HAL_ADC_Start(&hadc1) != HAL_OK)
  {
    g_motor_2s_adc_error_count++;
    return;
  }

  if (HAL_ADC_PollForConversion(&hadc1, 5U) != HAL_OK)
  {
    /* 转换5 ms内未完成就停止本次转换，下个采样周期重新尝试。 */
    (void)HAL_ADC_Stop(&hadc1);
    g_motor_2s_adc_error_count++;
    return;
  }

  raw = HAL_ADC_GetValue(&hadc1);
  (void)HAL_ADC_Stop(&hadc1);
  g_motor_2s_adc_raw = raw;

  /* 上电停车采样32次，把平均原始值对应到本次实测7.75 V。 */
  if (!g_motor_2s_voltage_ready)
  {
    reference_sum += raw;
    reference_count++;
    if (reference_count < REFERENCE_SAMPLES)
    {
      return;
    }

    g_motor_2s_adc_reference_raw = reference_sum / REFERENCE_SAMPLES;
    if (g_motor_2s_adc_reference_raw == 0U)
    {
      reference_sum = 0U;
      reference_count = 0U;
      g_motor_2s_adc_error_count++;
      return;
    }

    g_motor_2s_battery_mv = MOTOR_2S_TELEMETRY_REFERENCE_MV;
    g_motor_2s_min_battery_mv = MOTOR_2S_TELEMETRY_REFERENCE_MV;
    g_motor_2s_voltage_ready = true;
    return;
  }

  /*
   * 单点比例换算：
   * 当前电压 = 当前ADC值 × 7750 mV ÷ 上电静置ADC平均值。
   * 加上参考值的一半是为了整数除法四舍五入。
   */
  voltage_numerator = raw * MOTOR_2S_TELEMETRY_REFERENCE_MV;
  voltage_numerator += g_motor_2s_adc_reference_raw / 2U;
  g_motor_2s_battery_mv =
      voltage_numerator / g_motor_2s_adc_reference_raw;

  if (g_motor_2s_battery_mv < g_motor_2s_min_battery_mv)
  {
    g_motor_2s_min_battery_mv = g_motor_2s_battery_mv;
  }
}

/**
 * @brief  通过UART4发送一行便于RDK脚本读取的调试状态。
 * @note   在主循环中执行，最长等待20 ms；不得从中断回调调用。
 */
static void Send_Report(void)
{
  int length;
  GPIO_PinState start_pin;
  GPIO_PinState red_pin;
  GPIO_PinState blue_pin;
  uint32_t key_start;
  uint32_t key_red;
  uint32_t key_blue;

  start_pin = HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin);
  red_pin = HAL_GPIO_ReadPin(KEY_RED_GPIO_Port, KEY_RED_Pin);
  blue_pin = HAL_GPIO_ReadPin(KEY_BLUE_GPIO_Port, KEY_BLUE_Pin);

  key_start = 0U;
  key_red = 0U;
  key_blue = 0U;

  if (start_pin == GPIO_PIN_RESET)
  {
    key_start = 1U;
  }
  if (red_pin == GPIO_PIN_RESET)
  {
    key_red = 1U;
  }
  if (blue_pin == GPIO_PIN_RESET)
  {
    key_blue = 1U;
  }

  /*
   * 每行均以TEL开头，后面使用key=value格式，便于RDK脚本解析。
   * key_start/key_red/key_blue中1表示引脚当前为低电平，即按键按下。
   */
  length = snprintf(report, sizeof(report),
                    "TEL state=%u elapsed_ms=%lu battery_mv=%lu min_mv=%lu "
                    "m3_total=%ld m4_total=%ld m3_run=%ld m4_run=%ld "
                    "abort=%u buzzer=%u key_start=%lu key_red=%lu "
                    "key_blue=%lu\r\n",
                    (unsigned int)g_motor_forward_20s_state,
                    (unsigned long)g_motor_forward_20s_elapsed_ms,
                    (unsigned long)g_motor_2s_battery_mv,
                    (unsigned long)g_motor_2s_min_battery_mv,
                    (long)g_motor_forward_20s_m3_encoder_total,
                    (long)g_motor_forward_20s_m4_encoder_total,
                    (long)g_motor_forward_20s_last_m3_delta,
                    (long)g_motor_forward_20s_last_m4_delta,
                    (unsigned int)g_motor_forward_20s_abort_reason,
                    (unsigned int)g_pb3_buzzer_active,
                    (unsigned long)key_start,
                    (unsigned long)key_red,
                    (unsigned long)key_blue);

  if (length <= 0)
  {
    g_motor_2s_uart_error_count++;
    return;
  }
  if ((uint32_t)length >= sizeof(report))
  {
    /* 文本超过缓冲区时不发送截断行，避免RDK解析到残缺数据。 */
    g_motor_2s_uart_error_count++;
    return;
  }

  if (HAL_UART_Transmit(&huart4, (uint8_t *)report,
                        (uint16_t)length, UART_TIMEOUT_MS) != HAL_OK)
  {
    /* 发送失败只记录错误，不允许因为日志失败而卡死主循环。 */
    g_motor_2s_uart_error_count++;
  }
}

/**
 * @brief  清零遥测数据并建立第一次采样/发送时间。
 */
bool Motor2sTelemetry_Init(void)
{
  uint32_t now = HAL_GetTick();

  g_motor_2s_voltage_ready = false;
  g_motor_2s_adc_raw = 0U;
  g_motor_2s_adc_reference_raw = 0U;
  g_motor_2s_battery_mv = 0U;
  g_motor_2s_min_battery_mv = 0U;
  g_motor_2s_adc_error_count = 0U;
  g_motor_2s_uart_error_count = 0U;
  reference_sum = 0U;
  reference_count = 0U;
  last_adc_ms = now - ADC_SAMPLE_MS;
  last_report_ms = now - REPORT_IDLE_MS;
  last_state = 0xFFU;
  last_buzzer_state = false;

  if (hadc1.Instance != ADC1)
  {
    return false;
  }
  if (huart4.Instance != UART4)
  {
    return false;
  }
  return true;
}

/**
 * @brief  遥测主任务：每10 ms采样电压，运行中每100 ms输出一次。
 * @note   停车时每500 ms输出一次；ADC未校准好时也输出零电压状态。
 */
void Motor2sTelemetry_Task(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t period;
  uint8_t state = (uint8_t)g_motor_forward_20s_state;
  bool motor_is_running;
  bool state_changed;
  bool buzzer_changed;
  bool report_time_reached;

  if ((uint32_t)(now - last_adc_ms) >= ADC_SAMPLE_MS)
  {
    last_adc_ms = now;
    Read_Battery();
  }

  /* 电机运行时提高到100 ms一行，停车时降低到500 ms一行。 */
  motor_is_running = false;
  if (state == (uint8_t)MOTOR_FORWARD_20S_CHECK_RUNNING)
  {
    motor_is_running = true;
  }
  if (state == (uint8_t)MOTOR_FORWARD_20S_RUNNING)
  {
    motor_is_running = true;
  }

  if (motor_is_running)
  {
    period = REPORT_RUN_MS;
  }
  else
  {
    period = REPORT_IDLE_MS;
  }

  state_changed = false;
  buzzer_changed = false;
  report_time_reached = false;

  if (state != last_state)
  {
    state_changed = true;
  }
  if (g_pb3_buzzer_active != last_buzzer_state)
  {
    /* 蜂鸣器开关变化立即上报，300 ms短响也能在日志中看到。 */
    buzzer_changed = true;
  }
  if ((uint32_t)(now - last_report_ms) >= period)
  {
    report_time_reached = true;
  }

  /* 即使ADC还没有校准完成也发送，方便直接看出卡在哪一步。 */
  if (state_changed || buzzer_changed || report_time_reached)
  {
    /* 状态变化立即上报，不必等待下一个固定周期。 */
    Send_Report();
    last_report_ms = now;
    last_state = state;
    last_buzzer_state = g_pb3_buzzer_active;
  }
}

/**
 * @brief  查询32次静置ADC校准是否完成。
 */
bool Motor2sTelemetry_IsVoltageReady(void)
{
  return g_motor_2s_voltage_ready;
}
