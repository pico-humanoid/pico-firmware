# PICO desktop workbench source

User guide: [docs/desktop-workbench.md](../../docs/desktop-workbench.md).

Build from the repository root with Python 3.12 and PyInstaller 6.22.3:

```bash
python -m pip install pyinstaller==6.22.3
python tools/pico_workbench/ui/packaging/build_distribution.py --repo . --output dist
```

On Ubuntu build hosts install python3-tk, xvfb, libpython3.12 and binutils. The release workflow builds and checks Windows x64 and Ubuntu 24.04 x86_64 independently. Public archives include app runtimes and source workspaces, and exclude proprietary editor/tool installations and user records.

## 2026.12.23 · Robot14-FSM4

[四电机实验与排查记录](../../docs/fsm4-experiment.md) · [脱敏采样](../../logs/2026-12-23/README.md) · [ROS 2 联调](ui/ros_fsm3/README.md)

实验报告也在两种发布包的 project/docs 目录中。独立实验压缩包内含图表、采样和故障事件。单台位置跟踪未通过，实验前馈参数未设为默认。
