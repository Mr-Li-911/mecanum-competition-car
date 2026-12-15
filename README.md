# 工训智能搬运小车

[![离线检查](https://github.com/xingxue-ux/mecanum-competition-car/actions/workflows/checks.yml/badge.svg)](https://github.com/xingxue-ux/mecanum-competition-car/actions/workflows/checks.yml)
[![License](https://img.shields.io/badge/license-GPL--3.0--only-blue)](LICENSE)

**本分支为 v1.4.0-survey 离线候选版，尚未烧录。** [侧装 IMU 标定、Android 麦轮测线与停车验证](docs/imu-survey.md) · [Android 源码](android/RoutePad) · [测线汇总工具](tools/route_report.py)。本版只用 IMU 估算位姿，编码器用于轮速和停稳检查。新 IMU 需在每次上电后标定。手机记录不回放。

四轮麦克纳姆底盘的 STM32F407 固件、ESP32-S3 蓝牙扫码程序和上位机调试工具。上一轮实车基线为 `v1.3.3-field`，新增 J1 云台本地 50 Hz S 曲线斜坡并完成上下行实车验证。X42S 正向脉冲已由现场目视确认下降，但第二次 5 mm 试验出现 `RS485_OR_ACK` 未闭环，机械零位、真实行程和带载能力仍待实测。底盘低速 `trial` 未正常到点，实测位移大于里程计且存在横偏，正在排查机械负载与标定；自动取放、码垛与整场连续运行仍在开发。

**接手调试请先读 [交接文档](docs/handover.md)、[12 月 15 日全天调试日志](docs/2026-12-15-debug-log.md) 和 [X42S 丝杆联调日志](docs/2026-12-15-x42s.md)。** 升降通信异常和机械标定仍未闭环，整场自动取放尚未验收。

[实车问题](https://github.com/xingxue-ux/mecanum-competition-car/issues/new?template=field-test.yml) · [软件问题或建议](https://github.com/xingxue-ux/mecanum-competition-car/issues/new?template=software.yml) · [提交 PR](CONTRIBUTING.md) · [现场调试和已知问题](docs/field-notes.md)

## 从哪开始看

| 模块 | 入口 |
|---|---|
| STM32 控制与命令 | [主循环](firmware/f407_4motor/src/main.c)、[串口命令](firmware/f407_4motor/src/console.c)、[单段保护](firmware/f407_4motor/src/trial.c) |
| 里程与航向 | [运动控制](firmware/f407_4motor/src/motion.c)、[梯形速度规划](firmware/f407_4motor/src/profile.c)、[IMU](firmware/f407_4motor/src/imu.c) |
| 取放和视觉 | [舵机](firmware/f407_4motor/src/servo.c)、[X42S](firmware/f407_4motor/src/stepper.c)、[K230 协议](firmware/f407_4motor/src/k230.c)、[任务预览](firmware/f407_4motor/src/competition.c) |
| ESP32-S3 | [蓝牙串口](esp32/qr_bridge/main/ble.c)、[OV2640 扫码](esp32/qr_bridge/main/scan.c) |
| 调试工具 | [单段监控](tools/field_trial.py)、[路线净距估算](tools/check_field.py)、[本地舵机斜坡](tools/gimbal_ramp.py)、[BLE截图](tools/cam_snapshot.py)、[USB实时预览](tools/cam_preview.py)、[测试入口](tools/test_all.py) |

### 先在电脑上运行

安装 Python 3.12 或 3.13，并保证本机 GCC 在 PATH 中。下列命令在仓库根目录执行，不连接硬件。

```bash
git clone https://github.com/xingxue-ux/mecanum-competition-car.git
cd mecanum-competition-car
git switch feat/imu-route-teach
python -m pip install -r requirements.txt
python -B tools/test_all.py
```

覆盖任务码与校验、模拟视觉回包、姿态与运动、失联停车、步进异常、蓝牙分片、路线几何及合成二维码。提交到 main 或打开 PR 时，GitHub Actions 还会编译 STM32。ESP32 工程需在本地 ESP-IDF 环境验证。

### 编译 STM32F407ZGT6

使用 Arm GNU Toolchain，需带 newlib-nano。把工具链 bin 目录加入 PATH 或设置 `ARM_GCC_BIN`。本地基线使用 15.2.1。

```bash
python firmware/f407_4motor/build.py
```

产物在 `firmware/f407_4motor/build/`。应用从 0x08000000 开始，最后一个扇区 0x080E0000 保存标定和旧路径。烧录前记录当前参数并备份。field 版本屏蔽旧路径自启和云台启动脉冲。

### 编译 ESP32-S3

使用已激活的 ESP-IDF 5.3.2 终端。两种模式择一构建，板型需匹配实际 Flash 和 PSRAM 配置。组件及 STM32 共享的任务码解析源文件均在仓库内。

```bash
cd esp32/qr_bridge
idf.py -DQR_BLE_DEBUG=ON build
```

`ON` 同时开启蓝牙调试和二维码识别。需要关闭蓝牙时在同一目录执行 `idf.py -DQR_BLE_DEBUG=OFF build`。该配置无法接收电脑的蓝牙心跳。构建脚本不会自动烧录。

## 连接实车

调试版广播名为 `STM32-JOG`。给两块板分别供电并共地，支撑升降机构，保留现场断电条件。仅在受控环境启用蓝牙。请先运行只读查询，将参数换成现场确认的 BLE 设备地址。

```bash
python tools/field_trial.py --address "<BLE_ADDRESS>"
```

调试工具也可从本机环境变量 `CAR_BLE_ADDRESS` 读取地址。不要把地址写进源码或公开日志。先看[接线、命令和停止条件](docs/field-notes.md)，确认控制台返回有效状态后再安排实车试验。

## 许可与范围

原创代码按 [GPL-3.0-only](LICENSE) 发布。[第三方组件及其许可](THIRD_PARTY.md)单独列出。K230 板端推理代码、模型、厂商资料、Flash 备份、实车原始日志及私有参数不在本仓库。
