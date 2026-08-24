#ifndef BUZZER_TEST_H
#define BUZZER_TEST_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* PA10有源蜂鸣器的非阻塞提示；主循环必须持续调用BuzzerTest_Task。 */
void BuzzerTest_Init(void);
void BuzzerTest_Beep(uint32_t duration_ms);
void BuzzerTest_BeepPattern(uint8_t count,
                            uint32_t on_time_ms,
                            uint32_t off_time_ms);
/* 普通故障提示：短音、长音为一组，按repeats非阻塞重复。 */
void BuzzerTest_ShortLongPattern(uint8_t repeats,
                                 uint32_t short_time_ms,
                                 uint32_t long_time_ms,
                                 uint32_t off_time_ms);
void BuzzerTest_Task(void);
void BuzzerTest_Stop(void);
/* 欠压锁止专用：持续高电平，普通提示音和Stop均不能覆盖，复位才解除。 */
void BuzzerTest_ContinuousAlarm(void);

#ifdef __cplusplus
}
#endif

#endif /* BUZZER_TEST_H */
