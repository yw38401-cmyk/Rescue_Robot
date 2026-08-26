#include "independent_watchdog.h"

#include "stm32f4xx_hal.h"

#define IWDG_KEY_UNLOCK       0x5555U
#define IWDG_KEY_REFRESH      0xAAAAU
#define IWDG_KEY_START        0xCCCCU
#define IWDG_PRESCALER_64_VALUE   4U
#define IWDG_RELOAD_2S_NOMINAL  999U
#define IWDG_REGISTER_TIMEOUT_MS  10U

bool IndependentWatchdog_Start(void)
{
  uint32_t started_ms = HAL_GetTick();

  /*
   * STM32F4的IWDG由LSI驱动。必须先写START让LSI和看门狗运行，
   * 再开放PR/RLR写访问；否则在LSI尚未运行时等待PVU/RVU清零，
   * 部分实机会一直超时并使正式应用进入Error_Handler。
   */
  IWDG->KR = IWDG_KEY_START;
  IWDG->KR = IWDG_KEY_UNLOCK;
  IWDG->PR = IWDG_PRESCALER_64_VALUE;
  IWDG->RLR = IWDG_RELOAD_2S_NOMINAL;
  while ((IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0U)
  {
    if ((uint32_t)(HAL_GetTick() - started_ms) > IWDG_REGISTER_TIMEOUT_MS)
    {
      return false;
    }
  }
  IWDG->KR = IWDG_KEY_REFRESH;
  return true;
}

void IndependentWatchdog_Refresh(void)
{
  IWDG->KR = IWDG_KEY_REFRESH;
}
