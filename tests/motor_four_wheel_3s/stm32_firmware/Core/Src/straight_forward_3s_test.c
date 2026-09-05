#include "straight_forward_3s_test.h"

#include "motor_four_wheel_test.h"

bool StraightForward3s_Init(void)
{
  return MotorFour_Init();
}

void StraightForward3s_Task(void)
{
  MotorFour_Task();
}

void StraightForward3s_EmergencyStop(void)
{
  MotorFour_EmergencyStop();
}
