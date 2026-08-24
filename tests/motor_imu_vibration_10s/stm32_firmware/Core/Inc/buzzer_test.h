#ifndef BUZZER_TEST_H
#define BUZZER_TEST_H

#ifdef __cplusplus
extern "C" {
#endif

/* Diagnostic-only, non-blocking startup beep on the active-high PA10 buzzer. */
void BuzzerTest_Init(void);
void BuzzerTest_Task(void);
void BuzzerTest_Stop(void);

#ifdef __cplusplus
}
#endif

#endif /* BUZZER_TEST_H */
