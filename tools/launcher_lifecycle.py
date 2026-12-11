"""The Component Launcher end to end on the REAL user service manager, with the fake driver (no device is opened):
launch -> attach -> replace (a by-hand owner takes the name; the unit's owner queues; a writing client follows) ->
the by-hand owner leaves (the queued unit owner takes it back) -> launch --replace (a restart of our own unit) ->
owners -> systemctl --user stop. Prints a transcript; cleans up the instance drop-in it writes.

    /home/bam/robot_drivers/.venv/bin/python /home/bam/robot_drivers/tools/launcher_lifecycle.py

Needs the real templates (`robot-drivers install-rules`). WHY a script, not a test: it changes the user's systemd state.
"""

from __future__ import annotations

import json
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FIXTURES = ROOT / "tests" / "fixtures"
DEVICE = "net:lkfake0"
UNIT = f"lk-owner@{DEVICE}.service"
DROPIN = Path.home() / ".config" / "systemd" / "user" / f"{UNIT}.d"
ROWS = Path(os.environ.get("XDG_RUNTIME_DIR") or "/tmp") / "like_keras" / "lkfake0-rows.jsonl"
ENV = {**os.environ, "ROBOT_DRIVERS_ROOTS": str(FIXTURES), "FAKE_LAUNCHER_ROWS": str(ROWS)}
CLI = [sys.executable, "-m", "robot_drivers.registry"]


def say(text: str) -> None:
    print(text, flush=True)


def run(*command: str, check: bool = True) -> str:
    shown = " ".join(command).replace(sys.executable + " -m robot_drivers.registry", "robot-drivers")
    say(f"$ {shown}")
    done = subprocess.run(list(command), env=ENV, capture_output=True, text=True, timeout=120)
    out = (done.stdout + done.stderr).rstrip()
    if out:
        say("\n".join(f"  {line}" for line in out.splitlines()))
    if check and done.returncode != 0:
        raise SystemExit(f"exit {done.returncode}")
    return done.stdout.strip()


def main_pid() -> int:
    return int(subprocess.run(["systemctl", "--user", "show", UNIT, "-p", "MainPID", "--value"], capture_output=True,
                              text=True).stdout.strip() or 0)


def served_pid(address: str) -> int:
    from like_keras.attach import request

    hello, _, connection = request(address)
    connection.close()
    return hello["pid"]


def writers(address: str, stop: threading.Event) -> None:
    """A client that writes a counter to `command` at 50 Hz through lk.attach (the reconnecting proxy)."""
    import like_keras as lk
    from robot_msgs.std import Header

    class Counter(lk.Component):
        value = lk.Out(Header)

        def activate(self):
            self.count = 0

        def forward(self):
            self.count += 1
            return Header(stamp=float(self.count))

    system = lk.System("lifecycle_writer")
    owner = system.add(lk.attach(address), "owner")
    counter = system.add(Counter(), "counter")
    system.wire(owner, command=counter.value)
    deployment = lk.Deployment(system)
    deployment.place(system.counter, system.owner, hz=50)
    deployment.start()
    stop.wait()
    deployment.stop()


def pids_in_rows(since: int) -> list[int]:
    rows = [json.loads(line) for line in ROWS.read_text().splitlines()[since:]] if ROWS.exists() else []
    return list(dict.fromkeys(row["pid"] for row in rows))


def main() -> int:
    DROPIN.mkdir(parents=True, exist_ok=True)
    (DROPIN / "fake-driver.conf").write_text(
        "# tools/launcher_lifecycle.py: the fake driver's registry and its rows file (removed when it ends)\n"
        f"[Service]\nEnvironment=ROBOT_DRIVERS_ROOTS={FIXTURES}\nEnvironment=FAKE_LAUNCHER_ROWS={ROWS}\n")
    subprocess.run(["systemctl", "--user", "daemon-reload"], check=True)
    ROWS.unlink(missing_ok=True)
    by_hand = None
    stop_writer = threading.Event()
    try:
        say("== 1. launch: nothing owns it, so the unit starts and the owner answers")
        address = run(*CLI, "launch", DEVICE).splitlines()[-1]
        run("systemctl", "--user", "--no-pager", "status", UNIT, "-n", "0", check=False)
        unit_pid = main_pid()
        say(f"  socket answers: served by pid {served_pid(address)}; unit MainPID {unit_pid}")
        say("== 2. launch again: it attaches, nothing new starts")
        again = run(*CLI, "launch", DEVICE).splitlines()[-1]
        say(f"  same address: {again == address}; MainPID still {main_pid()} (unchanged: {main_pid() == unit_pid})")
        say("== 3. a client attaches and writes (lk.attach, 50 Hz)")
        writer = threading.Thread(target=writers, args=(address, stop_writer), daemon=True)
        writer.start()
        time.sleep(1.5)
        say(f"  rows written by pids {pids_in_rows(0)}")
        say("== 4. a by-hand owner takes the name with --replace; the unit's owner queues; the client follows")
        mark = len(ROWS.read_text().splitlines())
        by_hand = subprocess.Popen([*CLI, "owner", DEVICE, "--replace"], env=ENV, stdout=subprocess.PIPE,
                                   stderr=subprocess.STDOUT, text=True)
        say(f"$ robot-drivers owner {DEVICE} --replace &   (pid {by_hand.pid})")
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline and served_pid_safe(address) != by_hand.pid:
            time.sleep(0.05)
        say(f"  name now served by pid {served_pid(address)} (the by-hand owner); unit still active, MainPID "
            f"{main_pid()} waiting in line")
        time.sleep(2.0)
        say(f"  rows since the hand-off written by pids {pids_in_rows(mark)}  (the client reconnected and wrote again)")
        say("== 5. the by-hand owner leaves: the queued unit owner takes the name back")
        mark = len(ROWS.read_text().splitlines())
        by_hand.send_signal(signal.SIGTERM)
        say(f"  by-hand owner exit {by_hand.wait(timeout=20)}")
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline and served_pid_safe(address) != unit_pid:
            time.sleep(0.05)
        time.sleep(2.0)
        say(f"  name served by pid {served_pid(address)} (= unit MainPID {main_pid()}); rows since by pids "
            f"{pids_in_rows(mark)}")
        say("== 6. launch --replace while our own unit owns it: a stock restart, a new owner pid")
        run(*CLI, "launch", DEVICE, "--replace")
        time.sleep(1.0)
        say(f"  MainPID {unit_pid} -> {main_pid()}; served by pid {served_pid(address)}")
        say("== 7. owners")
        run(*CLI, "owners")
        say("== 8. stop: stock systemctl")
        stop_writer.set()
        writer.join(timeout=10)
        run("systemctl", "--user", "stop", UNIT)
        sock = Path(address[len("unix:"):])
        say(f"  socket file left behind: {sock.exists()}; unit {subprocess.run(['systemctl', '--user', 'is-active', UNIT], capture_output=True, text=True).stdout.strip()}")
        return 0
    finally:
        stop_writer.set()
        if by_hand is not None and by_hand.poll() is None:
            by_hand.send_signal(signal.SIGTERM)
            by_hand.wait(timeout=20)
        subprocess.run(["systemctl", "--user", "stop", UNIT], capture_output=True)
        for path in DROPIN.glob("*"):
            path.unlink()
        DROPIN.rmdir()
        subprocess.run(["systemctl", "--user", "daemon-reload"], check=True)
        subprocess.run(["systemctl", "--user", "reset-failed", UNIT], capture_output=True)
        ROWS.unlink(missing_ok=True)
        say(f"cleaned up: {DROPIN} removed, {UNIT} stopped")


def served_pid_safe(address: str) -> int | None:
    try:
        return served_pid(address)
    except OSError:
        return None


if __name__ == "__main__":
    raise SystemExit(main())
