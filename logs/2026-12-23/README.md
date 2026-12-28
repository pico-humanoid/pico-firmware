# 2026-12-23 · ROS 2、MCU 与四电机实测证据

[实验结论与逐项排查](../../docs/fsm4-experiment.md)　|　[控制台说明](../../docs/desktop-workbench.md)

- [板端校验](flash-verify.txt) · [双窗口汇总](windows.json) · [模式/Kd/中断续约](modes.csv)
- [桥故障时间线](faults.jsonl) · [USB 内核事件节选](usb.log) · [新端口待机数据](idle.csv)
- [两次 0.10 Nm 前馈](compensation.csv) · [0.12 Nm 对照](run120.csv) · [延长回程](return.csv) · [双向补偿](bidirectional.csv)
- [使能偏移触发停机](abort.csv) · [使能后收稳的末轮](settled.csv)

CSV 中时间为各轮相对秒数，负值为轨迹前的准备阶段。host 为主机最近下发值，echo 为板端回显。p、v、t 分别对应位置、速度、力矩。mrad 和 mNm 需除以 1000 换算为 rad 和 Nm。反馈年龄为 65535 或已过期时不能据该字段判定真实力矩。故障事件按北京时间记录，同一停机可有多条更新，不按行数统计故障次数。已去除设备标识、主机名、会话凭据与本机路径，不提供可直接发送的控制报文。

![前馈与跟踪对照](compensation.png)

![失能状态下两台位置反馈](idle.png)
