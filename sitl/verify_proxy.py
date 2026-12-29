"""Check a local, disarmed SITL -> MAVProxy -> pymavlink telemetry chain."""

import subprocess
import sys
import tempfile
import time
from pathlib import Path

from pymavlink import mavutil

root = Path(__file__).resolve().parent
with tempfile.TemporaryDirectory() as temp:
    children = []
    listener = mavutil.mavlink_connection("udpin:127.0.0.1:14932")
    try:
        children.append(
            subprocess.Popen(
                [
                    root / "bin/arducopter",
                    "--model",
                    "+",
                    "--wipe",
                    "--instance",
                    "42",
                    "--sysid",
                    "43",
                    "--defaults",
                    root / "bin/copter.parm",
                ],
                cwd=temp,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
            )
        )
        time.sleep(1)
        children.append(
            subprocess.Popen(
                [
                    Path(sys.executable).parent / "mavproxy.py",
                    "--master=tcp:127.0.0.1:6180",
                    "--out=udpout:127.0.0.1:14932",
                    "--daemon",
                    "--non-interactive",
                ],
                cwd=temp,
                stdin=subprocess.DEVNULL,
            )
        )
        heartbeat = listener.wait_heartbeat(timeout=20)
        if (
            not heartbeat
            or heartbeat.get_srcSystem() != 43
            or heartbeat.autopilot != mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA
        ):
            raise RuntimeError(f"Unexpected heartbeat: {heartbeat}")
        print("SITL via MAVProxy received by pymavlink", heartbeat)
    finally:
        listener.close()
        for child in reversed(children):
            child.terminate()
            try:
                child.wait(4)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
