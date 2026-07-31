# STM32主机侧测试

本目录在Windows电脑上使用GCC验证不依赖实车的应用逻辑。

覆盖内容：

- 红方、蓝方选择和互斥。
- RDK阵营确认一致性。
- 启动按下沿、重复启动和故障锁止。
- HAL替身下的初始化、周期任务和紧急停车输出归零。

运行：

```powershell
powershell -ExecutionPolicy Bypass -File run_host_tests.ps1
```

测试使用严格警告选项，临时可执行文件写入系统临时目录。主机测试不能替代Keil构建、引脚波形测量或实车安全测试。
