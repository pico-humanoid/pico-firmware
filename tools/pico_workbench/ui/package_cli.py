"""Console companion for portable builds and checks, never flashes implicitly."""
import argparse
import json
from pathlib import Path
import sys
import tempfile


def self_test():
    import tkinter as tk
    from tkinter import ttk
    import catalog
    import platform_tools as tools
    import workspace
    from native import Desktop
    from log_viewer import LogViewer
    root = tk.Tk()
    root.withdraw()
    ttk.Style(root).theme_use("clam")
    desktop = Desktop(root)
    assert len(desktop.navigation.tabs())==3
    root.withdraw()
    assert desktop.mode_id() == 'Robot14-Debug'
    assert 'MotorFsm7' not in {p['id'] for p in desktop.profiles}
    desktop.open_history().withdraw()
    for button,app in [('speed','MotorSpeed'),('dual_speed','MotorDualSpeed'),('fault','MotorDualFault'),('position','MotorPosition'),('dual_position','MotorDualPosition'),('sync_position','MotorSyncPosition')]:
        desktop.history_buttons[button].invoke()
        experiment=desktop.motor_panel
        experiment.window.withdraw()
        assert str(experiment.enable_button['state'])=='disabled'
        assert experiment.profile()['cmake_options']['PICO_APP']==app
        assert desktop.profile()['cmake_options']['PICO_APP']==app
        assert hasattr(experiment,'plot') and len(experiment.details.tabs())==2
        experiment.destroy()
    assert 'enable' not in desktop.action_buttons and 'startup_speed' not in desktop.action_buttons
    desktop.history_buttons['tuning'].invoke()
    tuning=desktop.motor_panel;tuning.window.withdraw()
    assert str(tuning.start_button['state'])=='disabled'
    assert str(tuning.apply_button['state'])=='disabled'
    assert tuning.profile()['cmake_options']['PICO_APP']=='MotorTuning'
    assert desktop.profile()['cmake_options']['PICO_APP']=='MotorTuning'
    tuning.mode.set('SPD');tuning.mode_changed()
    assert str(tuning.inputs[0]['state'])=='disabled'
    assert str(tuning.inputs[2]['state'])=='normal'
    tuning.destroy()
    assert 'position_diag' not in desktop.action_buttons
    assert not any(p['cmake_options'].get('PICO_APP') == 'MotorPositionDiag' for p in catalog.profiles())
    assert (tools.ROOT / 'firmware-images/PICO_MotorFsm7.hex').is_file()
    panel = desktop.open_motor_fsm7()
    panel.window.withdraw()
    assert panel.kd_apply.instate(['disabled'])
    panel.close()
    desktop.action_buttons['robot14'].invoke()
    panel = desktop.robot14_panel
    panel.window.withdraw()
    assert panel.ids == tuple(range(1,15)) and panel.mask == 0x3fff
    panel.set_members(list(range(1,8)))
    assert panel.ids == tuple(range(1, 8)) and panel.mask == 0x007F
    assert panel.worker is None and panel.kd_apply.instate(['disabled'])
    assert tools.project_dir('Robot14-Debug').joinpath('App/robot/Modules/motor_network.c').is_file()
    panel.close()
    desktop.history_buttons['dual_tuning'].invoke()
    dual=desktop.motor_panel;dual.window.withdraw()
    assert dual.dual() and len(dual.scope_panes.panes())==2
    assert str(dual.start_button['state'])=='disabled'
    dual.destroy()
    desktop.history_window.destroy()
    desktop.refresh_profiles()
    assert len(desktop.navigation.tabs()) == 3
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / "smoke.csv"
        path.write_text("t_ms,event,format,id,dlc,data\n1000,RX,STD,0x123,1,01\n# BMS,voltage_mv=45860\n# HEALTH,query_failures=0,bus_off=0\n", encoding="utf-8")
        viewer = LogViewer(root, path)
        viewer.window.withdraw()
        root.update()
        assert viewer.summary["rx"].get() == "1"
        assert viewer.summary["warnings"].get() == "0"
        assert any(viewer.devices.item(row, "values")[2:4] == ("45.86", "V") for row in viewer.devices.get_children())
        assert (tools.ROOT / "CMakeLists.txt").is_file()
        profiles = desktop.profiles
        assert len(profiles) >= 6
        path, entry = workspace.prepare("BMS-Read-500K")
        config = json.loads(path.read_text(encoding="utf-8"))
        if getattr(sys, "frozen", False):
            assert Path(config["tasks"]["tasks"][0]["command"]).name.startswith("PICOCLI")
        viewer.close()
    root.destroy()
    return {"result": "PASS", "project": str(tools.ROOT), "profiles": len(profiles),
            "checks": ["native_console", "single_leg_can2_1_to_7", "native_log_viewer", "grouped_experiment_center", "live_trajectory_and_log_tabs", "seven_motor_kd_and_removed_diagnostic", "history_single_and_dual_speed", "CSV_and_comment_parsing", "units", "zero_error_counters", "portable_project", "VS_Code_build_command"]}


def main():
    parser = argparse.ArgumentParser(description="PICO portable build and environment check")
    parser.add_argument("action", choices=("check", "self-test", "build", "export"))
    parser.add_argument("profile", nargs="?")
    args = parser.parse_args()
    if args.action == "export":
        if not args.profile:parser.error("export requires a destination path")
        from portable_export import export
        export(args.profile,print);return 0
    if args.action == "build":
        if not args.profile:
            parser.error("build requires a profile ID")
        from build_selected import main as build
        return build(args.profile)
    if args.action == "self-test":
        value = self_test()
    else:
        import platform_tools as tools
        value = tools.status()
    print(json.dumps(value, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
