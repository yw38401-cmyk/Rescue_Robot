# STM32诊断构建接入说明

本目录代码只用于有人值守的UART4通信实验。不要直接覆盖CubeMX文件，也不要
替换正式 `robot_app`。建议先复制当前正式工程形成单独Git分支或可审核测试
构建；不要在 `saved_versions/` 再复制整套HAL/CMSIS。

## 1. 加入源文件

把以下文件加入测试构建：

- `uart_link_test_protocol.c/.h`
- `uart_link_test.c/.h`

头文件搜索路径需包含本目录，或者在明确的测试分支中复制到正式
`Core/Inc`、`Core/Src` 后加入Keil工程。未经测试不得提交为正式比赛协议。

## 2. 初始化

在 `main.c` 的 `USER CODE BEGIN Includes` 中加入：

```c
#include "uart_link_test.h"
```

在 `RobotApp_Init()` 成功之后、进入主循环之前加入：

```c
if (UartLinkTest_Init() != HAL_OK)
{
  RobotApp_EmergencyStop();
  Error_Handler();
}
```

在主循环 `RobotApp_Task()` 之后加入：

```c
UartLinkTest_Task();
```

`RobotApp_Task()` 仍会持续清零电机输出，不得为了测试串口而删除该逻辑。

## 3. 转发HAL回调

在一个且仅一个用户源文件中定义：

```c
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  UartLinkTest_OnRxComplete(huart);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  UartLinkTest_OnTxComplete(huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  UartLinkTest_OnUartError(huart);
}
```

如果工程已经存在这些HAL回调，应在现有回调内转发，禁止创建重复定义。
UART5/JY901P后续也会使用UART回调，因此诊断函数会先检查是否为UART4。

## 4. 构建前复核

- UART4仍为PC10 TX、PC11 RX、115200、8N1。
- UART4全局中断仍启用，优先级仍为5。
- TIM3 CH1/CH4比较值初始化为0。
- M3/M4四个方向输出初始化为低。
- 代码中没有 `HAL_Delay()` 和阻塞式 `HAL_UART_Transmit()`。
- `uart_link_test`不接收或生成任何运动命令。

## 5. 测试结束

测试结果记录后，移除测试构建中的诊断模块或保持其不参与正式构建。后续应先
在根目录建立并评审 `docs/protocol.md`，再实现带通信看门狗、长度检查、CRC、
超时、错误恢复和STOP语义的正式UART4模块。
