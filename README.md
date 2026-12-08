# 两轮自平衡小车

本项目基于 STM32F407VET6、MPU6050、TB6612 和双轮编码器。固件支持直立 PD、速度 PI、位置与航向保持，可通过 OLED 菜单操作、USB2 或 HC‑04 蓝牙调参，并用 TF 卡记录试验数据。

## 项目目录

| 路径 | 内容 |
|---|---|
| (self-balancing-cart/) | 小车固件、开发板测试、工程模板和例程 |
| (PCBs/) | PCB 相关文件 ，包含开发板和转接板
| (SW平衡小车/) | 平衡小车的Solidworks装配体 以及 相关零件

## 编译与使用

1. 在 Keil MDK 打开 [Project.uvprojx](<self-balancing-cart/project/MDK(V5)/Project.uvprojx>)，选择 `Project` 目标。
2. 编译后，烧录固件目录下的 `project/MDK(V5)/Objects/Project.hex`。
3. 上电后保持车身静止，等 IMU 校准完成。先架空两轮确认转向和停轮键，再进入 `Balance PD` 做 3 秒短测。按 SW4 或从 USB2 发送 `X` 可停轮。

接线、串口命令、TF 日志和调参步骤见 [固件 README](self-balancing-cart/README.md)。
