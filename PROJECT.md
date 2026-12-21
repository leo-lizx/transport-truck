# transport-truck — RT1064 运输车主控基础工程

> 当前入口为模式 14。RT1064 配合 OpenART Plus，五站取块放入 B13 单仓，终点由 BDS300 抽销卸仓。
>
> 本文档面向工具链和 AI 编码助手，提供可执行参考信息。
> 模块列表和目录结构见 [README.md](README.md)。

## 硬件

| 项目 | 规格 |
|------|------|
| 主板 | 逐飞 RT1064 主板 V3.0（用户确认丝印；具体小修订待核对），可用接口与针号见 [docs/PINOUT.md](docs/PINOUT.md) |
| MCU | NXP RT1064DVL6A, Cortex-M7；当前启动配置为 528MHz（`clock_config.h`） |
| 底盘 | 4 Mecanum 轮, DRV8701E 双路电机驱动 |
| 编码器 | 4 路正交编码器 (QTIMER1: LB+RB, QTIMER2: LF+RF) |
| IMU | IMU660RB (SPI4, SCK=C23 MOSI=C22 MISO=C21 CS=C20) |
| 显示屏 | IPS200（驱动保留，旧菜单已移除） (SPI3, SCK=B0 MOSI=B1 RST=B2 DC=C19 CS=B3 BL=C18) |
| 按键 | K1~K4 (C15~C12)；模式 4 使用 C15，按下低有效 |
| 吸盘独立测试 | 模式 4：D0／P17.1 控泵，D1／P18.1 控阀，PWM1 子模块 3 A／B；[接线与测试](docs/吸盘模式4接线与测试.md) |
| 舵机独立测试 | 模式 5 使用 P7.6 / D14 控制 BDS300 卸仓，独立 5 V 供电并共地。上电或复位直接锁仓，C15 首次开仓、再次锁仓。C12 回中保持，之后按 C15 先锁仓。参数见 [configServo.h](project/code/config/configServo.h) |
| 升降步进测试 | 模式 9：RMN28 驱动器 + FSK30 丝杆（导程 12 mm，1/8 细分）；D12 脉冲、B12 方向（P15.4）、D4 限位（按下导通），GPT1 中断产生脉冲；上电回原点后 K1/K2 点动 10 mm、K3 回原点、K4 软件停脉冲（不切电）；见 [接线与测试](docs/升降步进模式9接线与测试.md) |
| 舵机手动标定 | 模式 6 上电到 90° 后保持。C15/C14 分别加减 10°，C13/C12 分别加减 0.5°，长按只调一步。IAR Live Watch 可读写 `g_servo_cmd_deg`，指令角范围 0–180°。 |
| 视觉串口 | 模式 12–15 用 P5 的 LPUART4（C16/C17）接收 OpenART 数据。B12 已作步进方向，不可同时启用 UART1 TX。 |
| 完整比赛 | 默认模式 14。蓝色起点摆车，上电锁仓，回零后转至右侧 30.5°，降至 130 mm。收到连续 3 帧有效相机数据后自动发车。五站统一在 85° 放块，末站车身右转取块，继续右转至 −90°，对框抽销、直退 100 mm。`MS_DONE` 后才可按 C15 插销或抽销、C12 回中。见[运行模式说明](docs/运行模式说明.md) |
| 右侧单站试抓 | 模式 15 默认 `MISSION_DROP_RIGHT`。第 1 站摆车，预热后按 C15，右取 30.5°，高位转至单仓 85° 放块。此模式不驱动 BDS300。`MISSION_DROP_UNLOAD` 是双仓提箱试验，勿用于 B13 |
| 调试串口 | 115200bps 8N1, VOFA+ FireWater 协议 |

## 编译

```bash
# 主工具链: IAR EWARM 9.2
# 打开工作空间
project/iar/rt1064.eww

# 活动配置
nor_sdram_zf_dtcm

# 编译
Project → Rebuild All  (或 Ctrl+F7 单文件编译)
```

- 备选工具链: MDK/Keil (`project/mdk/rt1064.uvprojx`)
- 2026-10-19 的 IAR 和 MDK 构建记录对应早期模式 1–4。当前单仓任务需按所选模式重新构建。
- C 标准: C11, 编译选项 `--c99`
- 编码: UTF-8 no BOM, 4 空格缩进

## 烧录与调试

| 操作 | 方法 |
|------|------|
| 调试器 | CMSIS-DAP / J-Link |
| 烧录 | IAR → Download and Debug (Ctrl+D) |
| 串口监控 | 115200bps 8N1, VOFA+ FireWater 12 通道 |
| Live Watch | IAR 调试视图，观测 `s_main_tick_*` / `g_chassis_*` 全局变量 |

## 硬件契约层

| 文件 | 职责 |
|------|------|
| [project/code/config/pinMap.h](project/code/config/pinMap.h) | 零依赖纯 `#define` 引脚映射 |
| [project/code/config/configChassis.h](project/code/config/configChassis.h) | 分节参数 §A~§F，含 **§极性段**（所有方向系数的 SSOT） |
| [project/code/config/configSuction.h](project/code/config/configSuction.h) | 吸盘测试名义波形、C15 去抖与泄压参数，不作为开关实测规格 |
| [configMission.h](project/code/config/configMission.h) | 五站角度、连续视觉判稳、卸仓位移与试抓分支 |
| [configServo.h](project/code/config/configServo.h) | C30 转臂与 D14 卸仓的 PWM 参数、两侧抽销方向与速度 |
| [project/code/chassis_config.h](project/code/chassis_config.h) | 聚合入口头 (include pinMap + configChassis + 枚举 + inline 工具) |

> **极性 SSOT 规则**: 所有方向系数 (`*_OUTPUT_DIR`, `ENCODER_*_DIR`, `IMU_YAW_SIGN`) 集中在 `configChassis.h` §极性段。PID Kp 全部为正；符号由极性段统一处理，不散落在各模块。

## 关键入口

| 文件 | 作用 |
|------|------|
| [project/user/src/main.c](project/user/src/main.c) | 系统初始化、主循环调度、5ms tick 节拍 |
| [project/code/app_suction_test.c](project/code/app_suction_test.c) | 模式 4：C15 按住吸附、松手泄压 2 秒后关阀；底盘 STOP |
| [project/code/app_servo_test.c](project/code/app_servo_test.c) | BDS300 开合和回中。模式 5 独调，模式 14 自动开仓、完赛后按键装仓 |
| [project/code/app_mission.c](project/code/app_mission.c) | 视觉、步进、底盘、舵机和日志的任务调度 |
| [project/code/mission_ctrl.c](project/code/mission_ctrl.c) | 五站取放、末站右转及 `MS_BIN_PARK` 至 `MS_BIN_EXIT` 卸仓状态 |
| [project/code/app_servo_sequence.c](project/code/app_servo_sequence.c) | 模式 6：按键与 Live Watch 手动调角 |
| [project/code/app_stepper_test.c](project/code/app_stepper_test.c) | 模式 9：升降步进回原点与按键点动；底盘 STOP |
| [project/user/src/isr.c](project/user/src/isr.c) | PIT/UART/GPT1 中断入口 |
| [project/code/chassis_ctrl.c](project/code/chassis_ctrl.c) | 底盘顶层控制 (IMU→里程计→导航→运动学→PID→电机) |
| [project/code/app_link.c](project/code/app_link.c) | 视觉串口帧协议解析 (CRC8/状态机/Seq-Lock) |

## 硬约束

| 约束 | 值 | 来源 |
|------|-----|------|
| SRAM 预算 | ≤ 512KB | CLAUDE.md |
| 新增 BSS 数组上限 | ≤ 10KB | CLAUDE.md |
| 姿态采样 / 底盘闭环 | 5ms / 20ms | main.c / isr.c |

## 文档索引

| 文档 | 内容 |
|------|------|
| [README.md](README.md) | 工程概览、目录结构、模块说明 |
| [docs/PINOUT.md](docs/PINOUT.md) | V3.0 主板接口标注、底盘占用、候选接口与复用／供电限制 |
| [B13 单仓设计](docs/货框整箱卸货设计方案.md) | 仓脚、两侧销架、舵盘、循迹板退出与对框坐标 |
| [方案迭代](docs/方案迭代/README.md) | 双仓历版原图、机械备份索引和单仓对照 |
| [分步调试与整车联调](docs/分步调试与整车联调指南.md) | 台架接线、右侧试抓、整场验收和故障排查 |
| [吸盘模式 4 接线与测试](docs/吸盘模式4接线与测试.md) | 泵阀控制端、供电边界、无负载检查与短按吸放测试 |
| [代码编写与变更规范.md](代码编写与变更规范.md) | 编码规范、审查清单、AI 助手强制指令 |
| [docs/Git提交流程.md](docs/Git提交流程.md) | 提交粒度、消息格式、验证清单与不入库资料 |
| [.hecateflow/project.json](.hecateflow/project.json) | HecateFlow 项目清单 (外设/约束/构建系统) |
