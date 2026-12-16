"""验证软件仿真收到 SIGTERM 时，飞行进程先于 ROS 退出。只对本脚本创建的进程发信号。"""
import json
import os
from pathlib import Path
import signal
import subprocess
import time

root = Path(__file__).resolve().parent
logs = root.parents[1] / "output/hover_sitl"
logs.mkdir(parents=True, exist_ok=True)
with (logs / "interrupt.log").open("w") as stream:
    proc = subprocess.Popen(["bash", "run.sh", "wall"], cwd=root, stdout=stream,
                            stderr=subprocess.STDOUT, start_new_session=True)
    try:
        limit = time.monotonic() + 150
        while proc.poll() is None and time.monotonic() < limit:
            lines = Path(stream.name).read_text().splitlines()
            if any(line.startswith("ros 16.0 truth") for line in lines):
                result = Path(lines[0])
                proc.send_signal(signal.SIGTERM)
                break
            time.sleep(0.03)
        else:
            raise RuntimeError("未进入预期测试时段，请检查 interrupt.log")
        code = proc.wait(timeout=85)
    finally:
        if proc.poll() is None:
            proc.terminate()
            proc.wait(timeout=85)

events = [json.loads(line) for line in (result / "events.jsonl").read_text().splitlines()]
exits = [(r["name"], r["status"]) for r in events if r["event"] == "exit"]
assert code == 143 and exits == [("flight", 0), ("launch", 0), ("master", 0)]
assert any(r["event"] == "signal" and r["sender_pid"] == os.getpid() for r in events)
assert "result interrupted" in (result / "run.log").read_text()
assert float((result / "fc.csv").read_text().splitlines()[-1].split(",")[0]) > 16.2
print("中断测试通过", result)
