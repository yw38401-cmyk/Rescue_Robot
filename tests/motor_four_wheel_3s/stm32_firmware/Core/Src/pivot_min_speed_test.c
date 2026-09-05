#include "pivot_min_speed_test.h"

#include "chassis_calibration_65mm.h"
#include "adc.h"
#include "tim.h"

#define CONTROL_PERIOD_MS       20U
#define RAMP_TIME_MS           500U
#define HOLD_TIME_MS          1500U
#define SETTLE_TIME_MS         800U
#define STABILITY_CHECK_MS     800U
#define NO_PROGRESS_LIMIT_MS   300U
#define STABLE_MIN_PERCENT      30L
#define PWM_LIMIT             1049U
#define SPEED_KP_X10            20L
#define BUTTON_DEBOUNCE_MS      30U
#define BATTERY_SAMPLE_MS       10U
#define BATTERY_LOW_RAW       1190U
#define BATTERY_FAULT_RAW     1800U
#define BATTERY_CONFIRM_MS     500U
#define PIVOT_FIXED_TARGET_COUNTS 80U

/*
 * 2026-09-01架空已确认完整递减方向和11档全部通过。
 * 首次落地20 counts/20 ms时四轮均未克服静摩擦，正确触发M1堵转停车。
 * 2026-09-01固定70档重复测试只保持1300 ms，未满足1500 ms稳定要求。
 * 当前固定为80 counts/20 ms单档，继续验证重复稳定性。
 * 任一轮连续300 ms无进展，或保持阶段平均低于目标的30%，都锁止停车。
 */
static const uint16_t s_targets[] =
{
  PIVOT_FIXED_TARGET_COUNTS
};

volatile PivotSweepState g_pivot_sweep_state = PIVOT_SWEEP_WAITING;
volatile uint8_t g_pivot_sweep_stage = 0U;
volatile uint16_t g_pivot_sweep_target_counts = 0U;
volatile uint16_t g_pivot_sweep_pwm[4] = {0U, 0U, 0U, 0U};
volatile int32_t g_pivot_sweep_speed_x100[4] = {0L, 0L, 0L, 0L};
volatile int32_t g_pivot_sweep_encoder[4] = {0L, 0L, 0L, 0L};
volatile uint16_t g_pivot_sweep_minimum_pass_counts = 0U;
volatile uint16_t g_pivot_sweep_battery_raw = 0U;

static const int8_t s_forward_sign[4] = {-1, 1, -1, 1};
/* 左转原地对转：左侧M1/M3倒车，右侧M2/M4前进。 */
static const int8_t s_command_direction[4] = {-1, 1, -1, 1};
/* 本方向组合严格引用正式65 mm逐轮、分方向前馈，不另造测试参数。 */
static const float s_static_pwm[4] =
{
  CHASSIS65_M1_REVERSE_KS, CHASSIS65_M2_FORWARD_KS,
  CHASSIS65_M3_REVERSE_KS, CHASSIS65_M4_FORWARD_KS
};
static const float s_slope_pwm[4] =
{
  CHASSIS65_M1_REVERSE_KV, CHASSIS65_M2_FORWARD_KV,
  CHASSIS65_M3_REVERSE_KV, CHASSIS65_M4_FORWARD_KV
};
static const int8_t s_quadrature_delta[16] =
{
   0, -1,  1,  0,  1,  0,  0, -1,
  -1,  0,  0,  1,  0,  1, -1,  0
};

static uint16_t s_m2_previous;
static uint16_t s_m4_previous;
static volatile uint8_t s_m1_ab;
static volatile uint8_t s_m3_ab;
static bool s_encoder_ready;
static int32_t s_previous_encoder[4];
static int32_t s_stage_progress[4];
static uint32_t s_last_progress_ms[4];
static uint32_t s_state_started_ms;
static uint32_t s_last_control_ms;
static GPIO_PinState s_button_sample;
static GPIO_PinState s_button_stable;
static uint32_t s_button_changed_ms;
static uint32_t s_battery_sample_ms;
static uint32_t s_battery_low_started_ms;
static bool s_battery_low_timing;

static uint8_t ReadAb(GPIO_TypeDef *port, uint16_t pin_a, uint16_t pin_b)
{
  uint32_t idr = port->IDR;
  uint8_t result = 0U;
  if ((idr & pin_a) != 0U) { result |= 2U; }
  if ((idr & pin_b) != 0U) { result |= 1U; }
  return result;
}

static void Decode(volatile uint8_t *previous, uint8_t current,
                   volatile int32_t *count)
{
  uint8_t transition;
  int8_t step;
  if (current == *previous) { return; }
  transition = (uint8_t)((*previous << 2) | current);
  step = s_quadrature_delta[transition];
  if (step != 0) { *count += step; }
  *previous = current;
}

void PivotMinSpeed_OnEncoderEdge(uint16_t pin)
{
  if (!s_encoder_ready) { return; }
  if ((pin == ENC1_A_Pin) || (pin == ENC1_B_Pin))
  {
    Decode(&s_m1_ab,
           ReadAb(ENC1_A_GPIO_Port, ENC1_A_Pin, ENC1_B_Pin),
           &g_pivot_sweep_encoder[0]);
  }
  else if ((pin == ENC3_A_Pin) || (pin == ENC3_B_Pin))
  {
    Decode(&s_m3_ab,
           ReadAb(ENC3_A_GPIO_Port, ENC3_A_Pin, ENC3_B_Pin),
           &g_pivot_sweep_encoder[2]);
  }
}

static void Stop(void)
{
  unsigned int index;
  __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0U);
  HAL_GPIO_WritePin(M1_IN1_GPIO_Port, M1_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M1_IN2_GPIO_Port, M1_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M2_IN1_GPIO_Port, M2_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M2_IN2_GPIO_Port, M2_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_RESET);
  for (index = 0U; index < 4U; ++index) { g_pivot_sweep_pwm[index] = 0U; }
}

static void SetPivotDirections(void)
{
  /* 左侧倒车，右侧前进；所有PWM为0时才调用。 */
  HAL_GPIO_WritePin(M1_IN1_GPIO_Port, M1_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M1_IN2_GPIO_Port, M1_IN2_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M2_IN1_GPIO_Port, M2_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M2_IN2_GPIO_Port, M2_IN2_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M3_IN1_GPIO_Port, M3_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M3_IN2_GPIO_Port, M3_IN2_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(M4_IN1_GPIO_Port, M4_IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(M4_IN2_GPIO_Port, M4_IN2_Pin, GPIO_PIN_SET);
}

static void WritePwm(unsigned int index, uint16_t pwm)
{
  if (pwm > PWM_LIMIT) { pwm = PWM_LIMIT; }
  if (index == 0U) { __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1, pwm); }
  else if (index == 1U) { __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pwm); }
  else if (index == 2U) { __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pwm); }
  else { __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, pwm); }
  g_pivot_sweep_pwm[index] = pwm;
}

static bool StartPressed(uint32_t now)
{
  GPIO_PinState sample = HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin);
  if (sample != s_button_sample)
  {
    s_button_sample = sample;
    s_button_changed_ms = now;
  }
  if ((sample != s_button_stable) &&
      ((uint32_t)(now - s_button_changed_ms) >= BUTTON_DEBOUNCE_MS))
  {
    s_button_stable = sample;
    return sample == GPIO_PIN_RESET;
  }
  return false;
}

static bool SafetyPressed(void)
{
  return (HAL_GPIO_ReadPin(KEY_RED_GPIO_Port, KEY_RED_Pin) == GPIO_PIN_RESET) ||
      (HAL_GPIO_ReadPin(KEY_BLUE_GPIO_Port, KEY_BLUE_Pin) == GPIO_PIN_RESET);
}

static bool BatteryFault(uint32_t now)
{
  if ((uint32_t)(now - s_battery_sample_ms) < BATTERY_SAMPLE_MS)
  {
    return false;
  }
  s_battery_sample_ms = now;
  if ((HAL_ADC_Start(&hadc1) != HAL_OK) ||
      (HAL_ADC_PollForConversion(&hadc1, 1U) != HAL_OK))
  {
    return true;
  }
  g_pivot_sweep_battery_raw = (uint16_t)HAL_ADC_GetValue(&hadc1);
  (void)HAL_ADC_Stop(&hadc1);
  if (g_pivot_sweep_battery_raw > BATTERY_FAULT_RAW)
  {
    return true;
  }
  if (g_pivot_sweep_battery_raw < BATTERY_LOW_RAW)
  {
    if (!s_battery_low_timing)
    {
      s_battery_low_timing = true;
      s_battery_low_started_ms = now;
    }
    return (uint32_t)(now - s_battery_low_started_ms) >= BATTERY_CONFIRM_MS;
  }
  s_battery_low_timing = false;
  return false;
}

static void UpdateEncoderCounters(void)
{
  uint16_t m2 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim8);
  uint16_t m4 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
  g_pivot_sweep_encoder[1] += (int32_t)(int16_t)(m2 - s_m2_previous);
  g_pivot_sweep_encoder[3] += (int32_t)(int16_t)(m4 - s_m4_previous);
  s_m2_previous = m2;
  s_m4_previous = m4;
}

static void Control(uint16_t target)
{
  uint32_t now = HAL_GetTick();
  unsigned int index;
  UpdateEncoderCounters();
  for (index = 0U; index < 4U; ++index)
  {
    int32_t raw = g_pivot_sweep_encoder[index] - s_previous_encoder[index];
    int32_t measured = raw * s_forward_sign[index] * s_command_direction[index];
    int32_t error;
    int32_t pwm;
    if (measured < 0L) { measured = 0L; }
    s_previous_encoder[index] = g_pivot_sweep_encoder[index];
    s_stage_progress[index] += measured;
    if (measured > 0L)
    {
      s_last_progress_ms[index] = now;
    }
    g_pivot_sweep_speed_x100[index] = measured * 100L;
    error = (int32_t)target - measured;
    pwm = (int32_t)(s_static_pwm[index] +
        s_slope_pwm[index] * (float)target + 0.5f) +
        (SPEED_KP_X10 * error) / 10L;
    if (pwm < 0L) { pwm = 0L; }
    WritePwm(index, (uint16_t)pwm);
  }
}

static void BeginStage(uint32_t now)
{
  unsigned int index;
  Stop();
  SetPivotDirections();
  g_pivot_sweep_target_counts = s_targets[g_pivot_sweep_stage];
  for (index = 0U; index < 4U; ++index)
  {
    s_previous_encoder[index] = g_pivot_sweep_encoder[index];
    s_stage_progress[index] = 0L;
    s_last_progress_ms[index] = now;
  }
  s_state_started_ms = now;
  s_last_control_ms = now;
  g_pivot_sweep_state = PIVOT_SWEEP_RAMP;
}

void PivotMinSpeed_EmergencyStop(void)
{
  Stop();
  g_pivot_sweep_state = PIVOT_SWEEP_ABORTED;
}

bool PivotMinSpeed_Init(void)
{
  uint32_t now = HAL_GetTick();
  unsigned int index;
  Stop();
  if ((HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_1) != HAL_OK) ||
      (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) != HAL_OK) ||
      (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK) ||
      (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4) != HAL_OK) ||
      (HAL_TIM_Encoder_Start(&htim8, TIM_CHANNEL_ALL) != HAL_OK) ||
      (HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL) != HAL_OK))
  {
    g_pivot_sweep_state = PIVOT_SWEEP_INIT_FAULT;
    return false;
  }
  __HAL_TIM_SET_COUNTER(&htim8, 0U);
  __HAL_TIM_SET_COUNTER(&htim1, 0U);
  s_m2_previous = 0U;
  s_m4_previous = 0U;
  for (index = 0U; index < 4U; ++index)
  {
    g_pivot_sweep_encoder[index] = 0L;
    s_previous_encoder[index] = 0L;
    s_last_progress_ms[index] = now;
  }
  s_m1_ab = ReadAb(ENC1_A_GPIO_Port, ENC1_A_Pin, ENC1_B_Pin);
  s_m3_ab = ReadAb(ENC3_A_GPIO_Port, ENC3_A_Pin, ENC3_B_Pin);
  s_encoder_ready = true;
  s_button_sample = HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin);
  s_button_stable = s_button_sample;
  s_button_changed_ms = now;
  s_battery_sample_ms = now;
  s_battery_low_started_ms = now;
  s_battery_low_timing = false;
  g_pivot_sweep_state = PIVOT_SWEEP_WAITING;
  return true;
}

void PivotMinSpeed_Task(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t elapsed;
  unsigned int index;
  bool pressed = StartPressed(now);
  static const PivotSweepState stall_state[4] =
  {
    PIVOT_SWEEP_M1_STALL, PIVOT_SWEEP_M2_STALL,
    PIVOT_SWEEP_M3_STALL, PIVOT_SWEEP_M4_STALL
  };

  if (BatteryFault(now))
  {
    Stop();
    g_pivot_sweep_state = PIVOT_SWEEP_LOW_VOLTAGE;
    return;
  }
  if (SafetyPressed() || (pressed && g_pivot_sweep_state != PIVOT_SWEEP_WAITING))
  {
    PivotMinSpeed_EmergencyStop();
    return;
  }
  if ((g_pivot_sweep_state == PIVOT_SWEEP_WAITING) && pressed)
  {
    g_pivot_sweep_stage = 0U;
    g_pivot_sweep_minimum_pass_counts = 0U;
    BeginStage(now);
    return;
  }
  if ((g_pivot_sweep_state == PIVOT_SWEEP_RAMP) ||
      (g_pivot_sweep_state == PIVOT_SWEEP_HOLD))
  {
    uint16_t target = g_pivot_sweep_target_counts;
    elapsed = (uint32_t)(now - s_state_started_ms);
    if (g_pivot_sweep_state == PIVOT_SWEEP_RAMP)
    {
      target = (uint16_t)(((uint32_t)target * elapsed) / RAMP_TIME_MS);
      if (elapsed >= RAMP_TIME_MS)
      {
        for (index = 0U; index < 4U; ++index)
        {
          s_stage_progress[index] = 0L;
          s_last_progress_ms[index] = now;
        }
        target = g_pivot_sweep_target_counts;
        g_pivot_sweep_state = PIVOT_SWEEP_HOLD;
        s_state_started_ms = now;
        elapsed = 0U;
      }
    }
    if ((uint32_t)(now - s_last_control_ms) >= CONTROL_PERIOD_MS)
    {
      s_last_control_ms += CONTROL_PERIOD_MS;
      Control(target);
    }
    if (g_pivot_sweep_state == PIVOT_SWEEP_HOLD)
    {
      for (index = 0U; index < 4U; ++index)
      {
        bool no_progress =
            ((uint32_t)(now - s_last_progress_ms[index]) >= NO_PROGRESS_LIMIT_MS);
        bool average_too_low = false;
        if (elapsed >= STABILITY_CHECK_MS)
        {
          int32_t expected = (int32_t)g_pivot_sweep_target_counts *
              (int32_t)elapsed / (int32_t)CONTROL_PERIOD_MS;
          int32_t minimum = expected * STABLE_MIN_PERCENT / 100L;
          if (minimum < 4L) { minimum = 4L; }
          average_too_low = (s_stage_progress[index] < minimum);
        }
        if (no_progress || average_too_low)
        {
          Stop();
          g_pivot_sweep_state = stall_state[index];
          return;
        }
      }
    }
    if ((g_pivot_sweep_state == PIVOT_SWEEP_HOLD) && elapsed >= HOLD_TIME_MS)
    {
      g_pivot_sweep_minimum_pass_counts = g_pivot_sweep_target_counts;
      Stop();
      g_pivot_sweep_state = PIVOT_SWEEP_SETTLE;
      s_state_started_ms = now;
    }
    return;
  }
  if ((g_pivot_sweep_state == PIVOT_SWEEP_SETTLE) &&
      ((uint32_t)(now - s_state_started_ms) >= SETTLE_TIME_MS))
  {
    ++g_pivot_sweep_stage;
    if (g_pivot_sweep_stage >=
        (uint8_t)(sizeof(s_targets) / sizeof(s_targets[0])))
    {
      g_pivot_sweep_state = PIVOT_SWEEP_COMPLETE;
      return;
    }
    BeginStage(now);
  }
}
