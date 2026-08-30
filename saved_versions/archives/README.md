# 历史压缩归档

> 本目录中的ZIP为操作者本机恢复资产，受`.gitignore`排除，不上传GitHub。
> GitHub保留删除前的完整提交历史；本文件只记录本地归档的内容与校验值。

## `legacy_motor_pid_modes_20260826.zip`

- 生成日期：2026-08-26
- SHA-256：`07CC9FB4AD39CF2C2EFC8A60A911F296096F7517B01F0D4D1547D4115DB36E78`
- ZIP条目：1733
- 解压后原始大小：297837107 bytes

内容包括已退出当前工作树的：

- `tests/motor_four_speed_pid_imu/stm32_firmware/`
- `tests/motor_four_speed_pid_imu/tests/`
- 根目录旧`main.c`、旧`app_config.h`和`hello_world.py`

这里只用于追溯Mode历史或恢复旧测试，不得从压缩包直接覆盖正式
`stm32_firmware/`。需要恢复时解压到新的临时目录，先核对哈希，再人工挑选
所需文件。

## `legacy_pc_remote_mode72_20260826.zip`

- SHA-256：`EFAA93B69769FC36D398E89225CC0E45284C69BF511F2F3F39BC6595CEFB75F7`
- ZIP条目：13

内容包括旧Mode72的5个HEX、直接打开UART4的`pc_remote_bridge.py`及服务文件、
以及仍写着700哨兵和无需PB3的旧本地速查。正式电脑遥控只使用
`rdk_control/robot_gateway.py`和`pc_remote_control/windows/robot_remote_ui.py`；
不得把本归档中的桥与统一网关同时运行。
