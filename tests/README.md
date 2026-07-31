# 跨模块测试

本目录保存不属于单一正式源码模块的联调和协议测试。

当前 `rdk_stm32_uart4_link/` 用于验证RDK UART1与STM32 UART4之间的3.3 V串口、固定12字节诊断帧、CRC-8、流重同步和双向PING/PONG。

诊断协议不是根目录 `docs/protocol.md` 定义的正式比赛协议，不得用于运动控制，也不得刷新正式通信看门狗。

运行当前主机检查：

```powershell
powershell -ExecutionPolicy Bypass -File rdk_stm32_uart4_link/run_host_checks.ps1
```
