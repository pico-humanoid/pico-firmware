"""One-way desktop -> ROS 2 pipe. The serial thread never waits for DDS or pipe I/O."""
from pathlib import Path
import json
import queue
import subprocess
import select
import threading
import time


class Relay:
    def __init__(self, folder, events, mask=0x3fff):
        self.mask = mask
        self.events = events
        self.folder = Path(folder)
        self.frames = queue.Queue(maxsize=64)
        self.closing = threading.Event()
        self.next_send = 0
        self.thread = threading.Thread(target=self.run, daemon=True, name='ROS2-feedback')
        self.thread.start()

    def push(self, core, bad, now, fault, change, commands, error=None):
        if self.closing.is_set():
            return
        if not change and not commands and now < self.next_send:
            return
        self.next_send = now+.04
        # Received dictionaries are replaced, never mutated by the controller.
        row = dict(fsm=core.fsm, health=core.health, kd=core.kd,
                   latched=core.latched, nodes=list(core.nodes.values()), bad=bad,
                   fault=fault, event=change, local=commands, error=error,
                   fsm_rx=core.fsm_rx if core.fsm else 0,
                   health_rx=core.health_rx if core.health else 0, at=now)
        try:
            self.frames.put_nowait(row)
        except queue.Full:
            self.events.put(('ros','ROS 2 发布进程积压，已停止共享，串口调试仍可用'))
            self.close()

    def close(self):
        self.closing.set()

    def run(self):
        proc = None
        try:
            here = Path(__file__).resolve().parent
            with (self.folder/'ros.log').open('a',encoding='utf-8') as log:
                proc = subprocess.Popen(['bash',str(here/'start.sh'),'relay', str(self.mask)],
                                        stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        stderr=log, text=True, encoding='utf-8')
                deadline = time.monotonic()+12
                while not select.select([proc.stdout], [], [], .1)[0]:
                    if time.monotonic() > deadline:
                        raise RuntimeError('等待 Jazzy 就绪超时')
                    if self.closing.is_set() and self.frames.empty():
                        return
                if proc.stdout.readline().strip() != 'READY':
                    raise RuntimeError('请检查 ROS 2 Jazzy 环境和 ros.log')
                self.events.put(('ros','ROS 2 已连接  ·  /pico/robot14'))
                while not self.closing.is_set() or not self.frames.empty():
                    try:
                        row = self.frames.get(timeout=.05)
                    except queue.Empty:
                        if proc.poll() is not None:
                            raise RuntimeError('发布进程已退出')
                        continue
                    if time.monotonic()-row['at']>.3 and not row['event']:
                        continue
                    proc.stdin.write(json.dumps(row,allow_nan=False,ensure_ascii=False)+'\n')
                    proc.stdin.flush()
        except Exception as exc:
            self.events.put(('ros',f'ROS 2 共享失败 · {exc}'))
        finally:
            self.closing.set()
            if proc is not None:
                try:
                    proc.stdin.close()
                except OSError:
                    pass
                proc.stdout.close()
                try:
                    proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    proc.terminate()
                    proc.wait(timeout=2)
