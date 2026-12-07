/* Integrated bench candidate. Verify all four driver signals before power testing. */
#include "main.h"

ADC_HandleTypeDef hadc1;
TIM_HandleTypeDef htim1;
UART_HandleTypeDef huart2;

void SystemClock_Config(void);
void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);


volatile uint32_t vin_mV, vout_mV, a0_mV, a1_mV, mode_preview, test_state;
volatile uint32_t target_mV, buck_ccr, boost_ccr;

/* One-second averages for Live Expressions only. */
volatile uint32_t vin_avg_mV, vout_avg_mV;
volatile uint32_t reset_flags, fault_line;
#define FAIL_HERE() do { fault_line = __LINE__; Error_Handler(); } while (0)

volatile uint32_t blend_boost_pct;
static float clamp(float x, float lo, float hi)
{
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

static uint32_t read_mv(uint32_t input)
{
  ADC_ChannelConfTypeDef cfg = {0};
  cfg.Channel = input;
  cfg.Rank = 1U;
  cfg.SamplingTime = ADC_SAMPLETIME_84CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &cfg) != HAL_OK) FAIL_HERE();
  uint32_t sum = 0U;
  for (unsigned i = 0; i < 3U; ++i)
  {
    if (HAL_ADC_Start(&hadc1) != HAL_OK ||
        HAL_ADC_PollForConversion(&hadc1, 1U) != HAL_OK) FAIL_HERE();
    uint32_t sample = HAL_ADC_GetValue(&hadc1);
    if (i != 0U) sum += sample;
    if (HAL_ADC_Stop(&hadc1) != HAL_OK) FAIL_HERE();
  }
  return (sum * 3300U + 4095U) / 8190U;
}

#define BOOST_INTEGRAL_MAX 0.55f

typedef struct {
  uint32_t avg_within_3pct;
  uint32_t elapsed_ms, boost_pct, ready, vin_mV, vout_mV, boost_limit_pct, integral_limit_pct;
} RunSummary;
volatile RunSummary result;

volatile uint32_t boost_ccr_limit;

static void record_run(uint32_t tick, float integral, float integral_max)
{
  static uint32_t started, count, boost_count, pwm_hits, integral_hits;
  static uint64_t input_sum, output_sum;
  if (target_mV != 15000U) return;
  if (!count) started = tick;
  ++count;
  input_sum += vin_mV;
  output_sum += vout_mV;
  if (mode_preview == 1U) {
    ++boost_count;
    if (boost_ccr >= boost_ccr_limit) ++pwm_hits;
    if (integral >= integral_max - 0.00001f) ++integral_hits;
  }
  uint32_t ms = tick - started;
  if (ms < 10000U) return;
  result.vin_mV = (uint32_t)(input_sum / count);
  result.vout_mV = (uint32_t)(output_sum / count);
  result.avg_within_3pct = result.vout_mV >= 14550U && result.vout_mV <= 15450U;
  result.boost_pct = (100U * boost_count + count / 2U) / count;
  if (boost_count) {
    result.boost_limit_pct = (100U * pwm_hits + boost_count / 2U) / boost_count;
    result.integral_limit_pct = (100U * integral_hits + boost_count / 2U) / boost_count;
  }
  result.elapsed_ms = ms;
  if (ms >= 10000U) {
    result.ready = 1U;
    count = pwm_hits = integral_hits = boost_count = 0U;
    input_sum = output_sum = 0U;
  }
}

int main(void)
{
  reset_flags = RCC->CSR;
  __HAL_RCC_CLEAR_RESET_FLAGS();
  HAL_Init();
  MX_GPIO_Init();
  SystemClock_Config();
  MX_TIM1_Init();
  MX_USART2_UART_Init();
  MX_ADC1_Init();
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  uint32_t window_start = HAL_GetTick();
  uint32_t vin_sum = 0U, vout_sum = 0U, samples = 0U;
  uint32_t last = DWT->CYCCNT;
  float integral = 0.0f, filtered_error = 0.0f, reference = 0.0f;
  float transition_vin = 0.0f;
  uint32_t valid_since = 0U;
  uint8_t qualifying = 0U;
  while (1)
  {
    uint32_t now = DWT->CYCCNT;
    uint32_t elapsed = now - last;
    if (elapsed < 8400U) continue;
    last = now;
    float dt = (float)elapsed / 84000000.0f;
    a0_mV = read_mv(ADC_CHANNEL_0);
    a1_mV = read_mv(ADC_CHANNEL_1);
    vin_mV = (a0_mV * 369U + 19U) / 39U;
    vout_mV = (a1_mV * 75481U + 4200U) / 8400U;
    vin_sum += vin_mV;
    vout_sum += vout_mV;
    ++samples;
    uint32_t tick = HAL_GetTick();
    if (tick - window_start >= 1000U)
    {
      vin_avg_mV = (vin_sum + samples / 2U) / samples;
      vout_avg_mV = (vout_sum + samples / 2U) / samples;
      vin_sum = vout_sum = samples = 0U;
      window_start = tick;
    }
    if (vin_mV < 1000U) mode_preview = 0U;
    else if (vin_mV < 14500U) mode_preview = 1U;
    else if (vin_mV > 15500U) mode_preview = 2U;
    /* Avoid an integrator jump after a debugger pause. */
    if (dt > 0.002f) dt = 0.0001f;
    if (test_state == 0U)
    {
      if (vin_mV == 0U)
      {
        qualifying = 0U;
        continue;
      }
      if (!mode_preview) mode_preview = vin_mV >= 15000U ? 2U : 1U;
      if (!qualifying)
      {
        qualifying = 1U;
        valid_since = HAL_GetTick();
      }
      if (HAL_GetTick() - valid_since < 100U) continue;
      reference = (float)vout_mV;
      test_state = 1U;
    }
    reference = clamp(reference + 5000.0f * dt, 0.0f, 15000.0f);
    target_mV = (uint32_t)reference;
    float error = (reference - (float)vout_mV) * 0.001f;
    filtered_error += dt / (0.0001f + dt) * (error - filtered_error);
    /* PI plus filtered lead acting on the commanded conversion ratio. */
    /* Smooth only the allocation weight; keep the voltage loop fast. */
    if (transition_vin == 0.0f) transition_vin = (float)vin_mV;
    transition_vin += dt / (0.002f + dt) * ((float)vin_mV - transition_vin);
    float blend = clamp((16000.0f - transition_vin) / 2000.0f, 0.0f, 1.0f);
    blend_boost_pct = (uint32_t)(100.0f * blend + 0.5f);
    float lower = 0.06f / 0.85f;
    float buck_max = 0.94f / 0.85f;
    float low_input_weight = clamp((12000.0f - transition_vin) / 2500.0f, 0.0f, 1.0f);
    /* Boost modunda sol üst anahtarın iletim oranı. 9,5 V ve altında 0,90:
       sol alt yine ~0,5 µs iletimde kalır (bootstrap dolumu); buck tarafı
       zaten 0,94'e kadar çıkıyor. */
    float pass_duty = 0.85f + 0.05f * low_input_weight;
    float extra = clamp((10500.0f - transition_vin) / 1500.0f, 0.0f, 1.0f);
    boost_ccr_limit = 510U + (uint32_t)(30.0f * extra + 0.5f);
    float boost_max = pass_duty / (1.0f - (float)boost_ccr_limit / 840.0f);
    float upper = buck_max + blend * (boost_max - buck_max);
    float feedforward = vin_mV ? reference / (float)vin_mV : 0.0f;
    float base = feedforward + 0.025f * error +
                 0.16f * (error - filtered_error);
    float integral_max = 0.5f + blend * (BOOST_INTEGRAL_MAX - 0.5f);
    /* Additional integral headroom only below 12 V, reaching +0.05 at 9.5 V. */

    integral_max += 0.05f * low_input_weight;
    /* Düşük girişte integral tavanı, PWM tavanından (upper) önce devreye
       girmesin: 9 V'ta eski tavan oranı ~2,27'de kesiyordu, PWM sınırı 2,44.
       Sınırı artık boost_ccr_limit belirler; anti-windup (aşağıdaki koşul)
       upper'da integrali yine durdurur.
       Ağırlık filtresiz girişten alınır: giriş 12 V'u geçtiği örnekte bu ek
       pay sıfırlanır, 9 -> 24 V basamağında fazla integral taşınmaz. Buck
       bölgesinde (giriş > 12 V) kod orijinaliyle aynı çalışır. */
    float fast_low_weight = clamp((12000.0f - (float)vin_mV) / 2500.0f, 0.0f, 1.0f);
    float ff_slow = transition_vin > 1000.0f ? reference / transition_vin : 0.0f;
    float headroom = upper - ff_slow + 0.02f;
    float w_head = fast_low_weight < low_input_weight ? fast_low_weight : low_input_weight;
    if (headroom > integral_max)
      integral_max += w_head * (headroom - integral_max);
    integral = clamp(integral, -0.5f, integral_max);
    float command = base + integral;
    if ((command < upper || error < 0.0f) && (command > lower || error > 0.0f))
      integral = clamp(integral + 5.0f * dt * error, -0.5f, integral_max);
    float ratio = clamp(base + integral, lower, upper);
    float left = 0.85f * ratio, right_low = 0.15f;
    if (ratio > 1.0f)
    {
      float buck_left = clamp(left, 0.85f, 0.94f);
      left = buck_left + blend * (clamp(0.85f * ratio, 0.85f, pass_duty) - buck_left);
      right_low = 1.0f - left / ratio;
    }
    buck_ccr = (uint32_t)(840.0f * left + 0.5f);
    boost_ccr = (uint32_t)(840.0f * right_low + 0.5f);
    SET_BIT(TIM1->CR1, TIM_CR1_UDIS);
    TIM1->CCR1 = buck_ccr;
    TIM1->CCR2 = boost_ccr;
    CLEAR_BIT(TIM1->CR1, TIM_CR1_UDIS);
    record_run(tick, integral, integral_max);
    if ((TIM1->CR1 & TIM_CR1_CEN) == 0U)
    {
      TIM1->EGR = TIM_EGR_UG;
      SET_BIT(TIM1->CCER, TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC2E | TIM_CCER_CC2NE);
      SET_BIT(TIM1->CR1, TIM_CR1_CEN);
      SET_BIT(TIM1->BDTR, TIM_BDTR_MOE);
      HAL_GPIO_WritePin(SD_EN_GPIO_Port, SD_EN_Pin, GPIO_PIN_SET);
    }
  }
}
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef osc = {0};
  RCC_ClkInitTypeDef clk = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  osc.HSIState = RCC_HSI_ON;
  osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  osc.PLL.PLLState = RCC_PLL_ON;
  osc.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  osc.PLL.PLLM = 16U;
  osc.PLL.PLLN = 336U;
  osc.PLL.PLLP = RCC_PLLP_DIV4;
  osc.PLL.PLLQ = 7U;

  if (HAL_RCC_OscConfig(&osc) != HAL_OK)
  {
    FAIL_HERE();
  }

  clk.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                  RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
  clk.APB1CLKDivider = RCC_HCLK_DIV2;
  clk.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK)
  {
    FAIL_HERE();
  }
}

static void MX_TIM1_Init(void)
{
  TIM_ClockConfigTypeDef clock = {0};
  TIM_MasterConfigTypeDef master = {0};
  TIM_OC_InitTypeDef pwm = {0};
  TIM_BreakDeadTimeConfigTypeDef deadtime = {0};

  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0U;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 839U;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0U;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    FAIL_HERE();
  }

  clock.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &clock) != HAL_OK ||
      HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    FAIL_HERE();
  }

  master.MasterOutputTrigger = TIM_TRGO_RESET;
  master.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &master) != HAL_OK)
  {
    FAIL_HERE();
  }

  /* The four 6N137 paths invert the MCU signals. */
  pwm.OCMode = TIM_OCMODE_PWM1;
  pwm.Pulse = 714U;
  pwm.OCPolarity = TIM_OCPOLARITY_LOW;
  pwm.OCNPolarity = TIM_OCNPOLARITY_LOW;
  pwm.OCFastMode = TIM_OCFAST_DISABLE;
  pwm.OCIdleState = TIM_OCIDLESTATE_SET;
  pwm.OCNIdleState = TIM_OCNIDLESTATE_SET;

  if (HAL_TIM_PWM_ConfigChannel(&htim1, &pwm, TIM_CHANNEL_1) != HAL_OK)
  {
    FAIL_HERE();
  }

  pwm.OCMode = TIM_OCMODE_PWM2;
  pwm.Pulse = 126U;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &pwm, TIM_CHANNEL_2) != HAL_OK)
  {
    FAIL_HERE();
  }

  deadtime.OffStateRunMode = TIM_OSSR_ENABLE;
  deadtime.OffStateIDLEMode = TIM_OSSI_ENABLE;
  deadtime.LockLevel = TIM_LOCKLEVEL_OFF;
  deadtime.DeadTime = 42U;         /* 500 ns at 84 MHz. */
  deadtime.BreakState = TIM_BREAK_DISABLE;
  deadtime.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  deadtime.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;

  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &deadtime) != HAL_OK)
  {
    FAIL_HERE();
  }

  /* Use the four TIM1 pins configured in the project's MSP file. */
  HAL_TIM_MspPostInit(&htim1);
}

static void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200U;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;

  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    FAIL_HERE();
  }
}

static void MX_ADC1_Init(void)
{
  ADC_ChannelConfTypeDef channel = {0};

  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1U;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;

  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    FAIL_HERE();
  }

  channel.Channel = ADC_CHANNEL_1;
  channel.Rank = 1U;
  channel.SamplingTime = ADC_SAMPLETIME_84CYCLES;

  if (HAL_ADC_ConfigChannel(&hadc1, &channel) != HAL_OK)
  {
    FAIL_HERE();
  }
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();

  HAL_GPIO_WritePin(SD_EN_GPIO_Port, SD_EN_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;

  gpio.Pin = SD_EN_Pin;
  HAL_GPIO_Init(SD_EN_GPIO_Port, &gpio);

  gpio.Pin = LD2_Pin;
  HAL_GPIO_Init(LD2_GPIO_Port, &gpio);

  gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1;
  gpio.Mode = GPIO_MODE_ANALOG;
  gpio.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &gpio);


}

void Error_Handler(void)
{
  test_state = 2U;
  HAL_GPIO_WritePin(SD_EN_GPIO_Port, SD_EN_Pin, GPIO_PIN_RESET);

  if (htim1.Instance == TIM1)
  {
    CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
  }

  __disable_irq();
  while (1)
  {
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file;
  (void)line;
  FAIL_HERE();
}
#endif
