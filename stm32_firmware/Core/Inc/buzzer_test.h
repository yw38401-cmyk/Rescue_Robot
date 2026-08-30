#ifndef BUZZER_TEST_H
#define BUZZER_TEST_H

#ifdef __cplusplus
extern "C" {
#endif

/* PA10高电平有源蜂鸣器：上电短鸣与低压持续报警。 */
void BuzzerTest_Init(void);
void BuzzerTest_Task(void);
/* 锁存后持续高电平，软件不提供解除接口，只能复位/断电清除。 */
void BuzzerTest_LatchContinuousAlarm(void);
int BuzzerTest_IsContinuousAlarmLatched(void);
void BuzzerTest_Stop(void);

#ifdef __cplusplus
}
#endif

#endif /* BUZZER_TEST_H */
