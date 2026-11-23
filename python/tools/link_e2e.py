"""Fleet link end-to-end run: mock WMS -> MQTT -> relay gateway -> UE twin -> back.

Starts a development broker (amqtt, in process), the UE twin headless (-game -nullrhi) with the external-orders
scenario, and the twin_common.relay gateway, then runs the mock WMS demo against them and stops everything.

Usage (from python/):
    uv run python tools/link_e2e.py --ue-root D:/EpicGames/UE_5.8 [--orders 12] [--interval 1.5] [--time-scale 4]

Output: results/link/<tag>/demo.json (report), results/link/<tag>/logs/ (UE and gateway logs, not tracked).
"""

from __future__ import annotations

import argparse
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

from amr_fleet_twin.paths import REPO_ROOT, repo_relative
from amr_fleet_twin.wms.__main__ import main as wms_main
from amr_fleet_twin.wms.mqtt import DevBroker


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--ue-root", required=True, help="engine folder (contains Engine/Binaries/Win64/UnrealEditor.exe)")
    parser.add_argument("--scenario", default="scenarios/wms_w1.json")
    parser.add_argument("--orders", type=int, default=12)
    parser.add_argument("--interval", type=float, default=1.5)
    parser.add_argument("--time-scale", type=float, default=4.0, help="simulation speed-up of the twin")
    parser.add_argument("--mqtt", default="127.0.0.1:1884", help="broker address (a free port: the run starts its own broker)")
    parser.add_argument("--bridge-port", type=int, default=50061)
    parser.add_argument("--tag", default=datetime.now().strftime("%Y%m%d"))
    parser.add_argument("--timeout", type=float, default=900.0)
    args = parser.parse_args()

    ue = Path(args.ue_root) / "Engine" / "Binaries" / "Win64" / "UnrealEditor.exe"
    if not ue.exists():
        parser.error(f"{ue} not found")
    out_dir = REPO_ROOT / "results" / "link" / args.tag
    logs = out_dir / "logs"
    logs.mkdir(parents=True, exist_ok=True)

    broker = DevBroker(args.mqtt)
    broker.start()
    print(f"broker {args.mqtt}", flush=True)
    processes: list[subprocess.Popen] = []
    try:
        processes.append(subprocess.Popen(
            [str(ue), str(REPO_ROOT / "AmrFleetTwin.uproject"), "-game", "-nullrhi", "-nosound", "-unattended", "-AmrNoHUD",
             f"-AmrScenario={args.scenario}", f"-AmrTimeScale={args.time_scale}", f"-TwinBridgePort={args.bridge_port}",
             f"-abslog={logs / 'ue.log'}"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
        print(f"UE twin starting ({args.scenario}, x{args.time_scale})", flush=True)
        gateway_log = (logs / "gateway.log").open("w", encoding="utf-8")
        processes.append(subprocess.Popen(
            [sys.executable, "-m", "twin_common.relay", "--bridge", f"127.0.0.1:{args.bridge_port}", "--mqtt", args.mqtt,
             "--name", "amr", "--status-topic", "amrtwin/v1/gateway/status", "--stats-interval", "10"],
            stdout=gateway_log, stderr=subprocess.STDOUT))
        started = time.monotonic()
        code = wms_main(["--mqtt", args.mqtt, "demo", "--orders", str(args.orders), "--interval", str(args.interval),
                         "--wait-fleet", "240", "--timeout", str(args.timeout), "--out", str(out_dir / "demo.json")])
        print(f"demo exit code {code} after {time.monotonic() - started:.0f} s; logs in {repo_relative(logs)}", flush=True)
        return code
    finally:
        for process in reversed(processes):
            process.terminate()
        for process in processes:
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                process.kill()
        broker.stop()


if __name__ == "__main__":
    sys.exit(main())
