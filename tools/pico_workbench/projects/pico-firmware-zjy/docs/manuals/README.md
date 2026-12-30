# 上游手册索引

本地控制台仅合并说明文件，资料链接以 [zjy 手册目录](https://github.com/pico-humanoid/pico-firmware/tree/289faa0996e92c9adf98cd82fc59d65b069d1066/docs/manuals) 为准。

本目录是硬件资料索引，不参与固件编译。板卡引脚和固件分工见[接线说明](../hardware/README.md)，控制和通信流程见[整机驱动](../Robot14_Driver.md)。

## 开发板与遥控器（三种固件共用）

- [NUCLEO-G474RE 板卡手册 UM2505（PDF）](UM2505_RS.pdf) · [检索文本](UM2505_RS.txt)：排针位置见表 16。
- [遥控器手册（PDF）](1599119283636282.pdf)：接收机 CH5 输出 PWM。当前固件的挡位映射以 [rc_switch.c](../../firmware/PICO_CAN/App/robot/Modules/rc_switch.c) 为准。

## CAN1 设备与外部适配器

两种整机版通过 FDCAN1 直接与 BMS、电源板通信；USB-CAN-A 仅为可选的外部调试工具。`RcBench` 不启动 CAN。以下四份资料的下载日期、来源和 SHA-256 见 [2026-11-01 下载清单](download-manifest.json)，该清单不包含上述板卡与遥控器手册。

- [电源板使用说明 V1.5_20260507（PDF）](电源板使用说明V1.5_20260507.pdf)：电源板接线、CAN 查询/控制、状态回复与参数表。
- [嘉佰达 CAN 通讯协议定义（DOCX）](嘉佰达CAN通讯协议定义.docx)：BMS CAN 帧、查询、数据和 CRC 定义。
- [USB-CAN-A 官方使用说明（HTML 快照）](USB-CAN-A官方使用说明.html)：适配器接线、终端、配置工具及收发操作。
- [USB-CAN-A 二次开发协议（HTML 快照）](USB-CAN-A二次开发协议.html)：电脑串口与适配器之间的协议；不是电源板自身的 CAN 协议。

HTML 是下载当时的官网页面，网页样式、图片和相对链接未完整离线打包；查看插图和下载工具请使用官方在线页。

## 便于搜索的文本提取版

- [电源板文本](电源板使用说明V1.5_20260507.txt)
- [BMS 文本](嘉佰达CAN通讯协议定义.txt)
- [USB-CAN-A 使用说明文本](USB-CAN-A官方使用说明.txt)
- [USB-CAN-A 二次开发协议文本](USB-CAN-A二次开发协议.txt)

文本为机器提取，尤其表格可能丢失行列关系；字段、位定义和接线必须回查原件，不能只凭文本排版判断。

## 在线来源

- [电源板 PDF](https://github.com/pico-humanoid/pico-electronics/blob/main/datasheet/电源板使用说明V1.5_20260507.pdf)
- [BMS DOCX](https://github.com/pico-humanoid/pico-electronics/blob/main/datasheet/嘉佰达CAN通讯协议定义.docx)
- [Waveshare USB-CAN-A](https://www.waveshare.net/wiki/USB-CAN-A)
- [Waveshare 串行转换 CAN 协议](https://www.waveshare.net/wiki/二次开发—串行转换CAN协议的定义)

## 仓库发布范围

保留协议原件、官方页面快照、文本提取版，以及硬件接线文档引用的 UM2505 手册与文本。第三方资料的权利归原权利人；本目录的引用与来源记录不代表取得额外的再分发授权，正式对外发布前应核对适用许可。

[返回仓库首页](../../README.md)
