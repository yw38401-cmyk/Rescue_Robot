# 65 mm轮倒车直线Mode123～125一次性测试包

## 测试顺序

必须按顺序执行，不可从Mode125开始：

1. Mode123：单独倒车1 m，目标4978 counts。
2. Mode124：单独倒车2 m，目标9956 counts。
3. Mode125：前进2 m—全停800 ms—倒车2 m，目标每段9956 counts。

三项均采用30 counts/20 ms正常速度、400 ms S形加速、剩余1000 counts减速、最低6 counts/20 ms、PWM240上限、逐轮65 mm正/倒车前馈、混合低速估计和板载IMU零航向保持。电脑经统一网关自动启动，不按PB3；低压、堵转、IMU、链路、PB5急停和硬超时保护保持。

## 放行规则

- Mode123必须`state=3`、四PWM0、诊断全0，物理距离在97～103 cm内，才继续Mode124。
- Mode124必须`state=3`、四PWM0、诊断全0，物理距离在194～206 cm内，才继续Mode125。
- 任一轮距离超界，停止后续测试，用实测比例重算counts；横移较大但IMU航向很小则先记录侧滑，不写固定航向补偿。
- Mode125记录前进端点、最终相对起点纵向/横向误差和最终朝向；停顿期间必须连续看到PWM0。

## 构建证据

| Mode | 工程/HEX简称 | HEX字节 | SHA-256 |
|---:|---|---:|---|
| 123 | `motor_reverse_distance_1m_65mm_remote` | 80286 | `A7C996CE852C2291D358DCF8DE6E7F4C96C7D9C329A6F9657C24C5348A834E71` |
| 124 | `motor_reverse_distance_2m_65mm_remote` | 80286 | `93382990B725204BDFCE70BC9D1FE2C53C078CC27AB5004FD8E1C180AEB32BFA` |
| 125 | `motor_forward2m_pause_reverse2m_65mm_remote` | 81771 | `01BC0AD726901E0AF8D5C135999EDA803DFF037022D36245A52D275367F06A3B` |

三个工程均经Keil ARMCC5全量重建，0 Error、0 Warning。完整主机回归通过；专项覆盖倒车方向脚、倒车编码器符号、逐轮倒车前馈、S形距离完成、倒车航向修正、800 ms全低换向、最终停车、故障和PWM限幅。

实车异常时立即按PB5；PB5无效则切断12 V。实车结果未写入日志前，三个HEX只算专用测试固件，不算比赛固件。
