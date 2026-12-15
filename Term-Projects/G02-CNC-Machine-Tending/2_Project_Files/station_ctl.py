"""Start / stop buttons of the RoboDK station (standard library only).

build_station.py adds five Python programs to the station; double click one to run it:

    Scenario 1 - no inspection          stop whatever runs, then run scenario 1
    Scenario 2 - inspection + scrap     ... scenario 2
    Scenario 3 - inspection + rework    ... scenario 3
    Stop                                stop the running scenario (cell stays as it is)
    Reset cell                          stop, parts back on the infeed, robot home

RoboDK runs a station program with its own python3 (no numpy), so each program only finds
the project folder and calls main() here. main() hands the work to run_cell.py in the
project's Python environment by exec: the program process becomes the cell program, so
RoboDK shows the program as running until the scenario ends.

Stopping: run_cell.py writes results/.cell_running (pid + process start time). "Stop", and
every start while a scenario runs, sends SIGTERM to that pid; the cell program stops the
robot at the next PLC scan, says so in the status bar and exits (run_cell.py, OperatorStop).
Ctrl+C in a terminal does the same.

Demo settings are station parameters (right click the station > Station parameters):
    DemoParts    parts per run (3 = good / rework ok / rework fails, 4 adds undersize)
    DemoSpeed    RoboDK simulation speed
    ResultPopup  1 = show the result of each run in a popup, 0 = status bar only
The output of the cell programs is appended to results/station_run.log (one header per run).
"""
import json
import os
import shutil
import signal
import subprocess
import sys
import time

# (station item name, action) - build_station.py adds one Python program per entry
PROGRAMS = [
    ("Scenario 1 - no inspection", ["start", "1"]),
    ("Scenario 2 - inspection + scrap", ["start", "2"]),
    ("Scenario 3 - inspection + rework", ["start", "3"]),
    ("Stop", ["stop"]),
    ("Reset cell", ["reset"]),
]
SCENARIO_NAMES = {1: "no inspection", 2: "inspection + scrap", 3: "inspection + rework"}

PARAM_DEFAULTS = {"DemoParts": 3, "DemoSpeed": 3.0, "ResultPopup": 1}
PARAM_LIMITS = {"DemoParts": (1, 20), "DemoSpeed": (0.5, 20.0), "ResultPopup": (0, 1)}

RUNNING_FILE = os.path.join("results", ".cell_running")
STOP_FILE = os.path.join("results", ".cell_stop")     # Windows: stop request (no SIGTERM)
LOG_FILE = os.path.join("results", "station_run.log")
STOP_TIMEOUT = 20.0            # real s to wait for a stopped cell program to exit

WINDOWS = os.name == "nt"
NO_WINDOW = getattr(subprocess, "CREATE_NO_WINDOW", 0)   # Windows: no console popup


# ====================================================================== running cell program
def _start_time_windows(pid):
    """Windows: process creation time (GetProcessTimes), None if it does not run."""
    import ctypes
    from ctypes import wintypes
    k32 = ctypes.WinDLL("kernel32", use_last_error=True)
    k32.OpenProcess.restype = wintypes.HANDLE
    PROCESS_QUERY_LIMITED_INFORMATION, STILL_ACTIVE = 0x1000, 259
    h = k32.OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION, False, int(pid))
    if not h:
        return None
    try:
        code = wintypes.DWORD()
        if not k32.GetExitCodeProcess(h, ctypes.byref(code)) or code.value != STILL_ACTIVE:
            return None
        t = [wintypes.FILETIME() for _ in range(4)]
        if not k32.GetProcessTimes(h, *[ctypes.byref(x) for x in t]):
            return None
        return str((t[0].dwHighDateTime << 32) | t[0].dwLowDateTime)
    finally:
        k32.CloseHandle(h)


def _start_time(pid):
    """Process start time from ps (with the pid it identifies the process: pids are
    reused, start times are not). None if the process does not exist or is a zombie."""
    if WINDOWS:
        try:
            return _start_time_windows(pid)
        except (OSError, ValueError, AttributeError):
            return None
    try:
        out = subprocess.run(["ps", "-o", "stat=,lstart=", "-p", str(int(pid))],
                             capture_output=True, text=True, timeout=10).stdout.strip()
    except (OSError, subprocess.SubprocessError, ValueError):
        return None
    if not out or out.startswith("Z"):
        return None
    return out.split(None, 1)[1].strip() if " " in out else None


def write_running(project, pid, what):
    path = os.path.join(project, RUNNING_FILE)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        json.dump({"pid": int(pid), "start": _start_time(pid), "what": what}, f)


def clear_running(project, pid):
    """Remove the file if it still names this process (a new run may have replaced it)."""
    path = os.path.join(project, RUNNING_FILE)
    try:
        with open(path) as f:
            if json.load(f).get("pid") != int(pid):
                return
        os.remove(path)
    except (OSError, ValueError):
        pass


def running(project):
    """The running cell program {pid, start, what}, or None (a stale file is removed)."""
    path = os.path.join(project, RUNNING_FILE)
    try:
        with open(path) as f:
            info = json.load(f)
        pid = int(info["pid"])
    except (OSError, ValueError, KeyError, TypeError):
        return None
    start = _start_time(pid)
    if start is None or start != info.get("start"):
        try:
            os.remove(path)
        except OSError:
            pass
        return None
    return info


def stop_running(project, timeout=STOP_TIMEOUT):
    """Ask the running cell program to stop and wait until it has exited.
    Returns its {pid, start, what} or None if nothing was running."""
    info = running(project)
    if info is None:
        return None
    pid = int(info["pid"])
    if pid == os.getpid():
        return None
    try:
        if WINDOWS:     # os.kill would end it at once: ask run_cell.py to stop instead
            request_stop(project, pid)
        else:
            os.kill(pid, signal.SIGTERM)
    except OSError:
        return info
    t_end = time.time() + timeout
    while time.time() < t_end:
        if _start_time(pid) != info["start"]:
            break
        time.sleep(0.1)
    else:                                      # did not stop in time: end it
        try:
            os.kill(pid, getattr(signal, "SIGKILL", signal.SIGTERM))
        except OSError:
            pass
        time.sleep(0.3)
    clear_running(project, pid)
    clear_stop(project)
    return info


def request_stop(project, pid):
    """Windows: ask the cell program `pid` to stop (run_cell.py polls this file)."""
    path = os.path.join(project, STOP_FILE)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        json.dump({"pid": int(pid)}, f)


def stop_requested(project, pid):
    try:
        with open(os.path.join(project, STOP_FILE)) as f:
            return json.load(f).get("pid") == int(pid)
    except (OSError, ValueError, AttributeError):
        return False


def clear_stop(project):
    try:
        os.remove(os.path.join(project, STOP_FILE))
    except OSError:
        pass


# ====================================================================== settings / Python
def settings(RDK):
    """Demo settings from the station parameters (defaults when missing or invalid)."""
    out = {}
    for name, default in PARAM_DEFAULTS.items():
        value = default
        try:
            raw = RDK.getParam(name)
            if raw is not None and str(raw).strip() != "":
                value = type(default)(float(raw))
        except Exception:
            pass
        lo, hi = PARAM_LIMITS[name]
        out[name] = value if lo <= value <= hi else default
    return out


def _python_ok(py):
    if not py or not os.path.isfile(py) or not os.access(py, os.X_OK):
        return False
    try:
        return subprocess.run([py, "-c", "import numpy, robodk"], capture_output=True,
                              timeout=60, creationflags=NO_WINDOW).returncode == 0
    except (OSError, subprocess.SubprocessError):
        return False


def _venv_python(folder):
    if WINDOWS:
        return os.path.join(folder, ".venv", "Scripts", "python.exe")
    return os.path.join(folder, ".venv", "bin", "python")


def find_python(project, hint=None):
    """A Python with numpy and robodk: MT_PYTHON, the one the station was built with,
    a .venv next to the project, then python3 on the PATH."""
    up = os.path.dirname(project)
    candidates = [os.environ.get("MT_PYTHON"), hint,
                  _venv_python(project), _venv_python(up),
                  _venv_python(os.path.join(up, "RoboTTT")),
                  sys.executable, shutil.which("python3"), shutil.which("python")]
    if WINDOWS:
        candidates.append(shutil.which("py"))
    else:
        candidates += ["/opt/homebrew/bin/python3", "/usr/local/bin/python3"]
    seen = set()
    for py in candidates:
        if py and py not in seen:
            seen.add(py)
            if _python_ok(py):
                return py
    return None


def cell_command(action, project, python, prm):
    """run_cell.py command line for a start / reset action."""
    run_cell = os.path.join(project, "run_cell.py")
    parts = str(int(prm["DemoParts"]))
    if action[0] == "reset":
        return [python, "-u", run_cell, "--reset", "--parts", parts]
    scenario = int(action[1])
    if scenario not in SCENARIO_NAMES:
        raise ValueError(f"unknown scenario {action[1]}")
    cmd = [python, "-u", run_cell, "--scenario", str(scenario), "--parts", parts, "--demo",
           "--speed", f"{prm['DemoSpeed']:g}", "--station"]
    if prm["ResultPopup"]:
        cmd.append("--popup")
    return cmd


# ====================================================================== entry point
def _connect():
    from robodk import robolink                # RoboDK puts its Python folder on PYTHONPATH
    return robolink.Robolink()


def main(action, project, python_hint=None):
    RDK = _connect()
    if action[0] == "stop":
        info = stop_running(project)
        if info is None:
            RDK.ShowMessage("No scenario is running", False)
        return
    if action[0] not in ("start", "reset"):
        raise ValueError(f"unknown action {action}")
    prm = settings(RDK)
    python = find_python(project, python_hint)
    if python is None:
        RDK.ShowMessage("Machine tending cell: no Python with numpy + robodk found.\n"
                        "Set the MT_PYTHON environment variable or create .venv next to "
                        f"{project} (pip install numpy robodk).", True)
        return
    cmd = cell_command(action, project, python, prm)
    if action[0] == "start":
        RDK.ShowMessage(f"Starting scenario {action[1]} ({SCENARIO_NAMES[int(action[1])]}), "
                        f"{prm['DemoParts']} parts, speed {prm['DemoSpeed']:g} ...", False)
    stop_running(project)
    what = "reset" if action[0] == "reset" else f"S{action[1]}"
    if WINDOWS:
        _run_windows(project, cmd, action, what)
        return
    # this process becomes the cell program: mark it as running before exec so that a
    # second button pressed during start-up stops it too
    write_running(project, os.getpid(), what)
    log = os.path.join(project, LOG_FILE)
    fd = os.open(log, os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o644)
    os.write(fd, f"\n===== {time.strftime('%Y-%m-%d %H:%M:%S')}  {' '.join(action)}: "
                 f"{' '.join(os.path.basename(c) for c in cmd[2:])}\n".encode())
    sys.stdout.flush()
    sys.stderr.flush()
    os.dup2(fd, 1)
    os.dup2(fd, 2)
    os.chdir(project)
    os.execv(cmd[0], cmd)


def _run_windows(project, cmd, action, what):
    """Windows has no real exec (and it breaks paths with spaces): start the cell program
    as a child and wait for it, so RoboDK still shows the station program as running."""
    os.makedirs(os.path.join(project, "results"), exist_ok=True)
    clear_stop(project)
    log = os.path.join(project, LOG_FILE)
    env = dict(os.environ, PYTHONIOENCODING="utf-8")
    with open(log, "ab") as f:
        f.write(f"\n===== {time.strftime('%Y-%m-%d %H:%M:%S')}  {' '.join(action)}: "
                f"{' '.join(os.path.basename(c) for c in cmd[2:])}\n".encode())
        f.flush()
        child = subprocess.Popen(cmd, cwd=project, stdout=f, stderr=subprocess.STDOUT,
                                 stdin=subprocess.DEVNULL, env=env, creationflags=NO_WINDOW)
    # a second button pressed during start-up must find (and stop) this run
    write_running(project, child.pid, what)
    child.wait()


def launcher_source(name, action, project, python):
    """Code of the station program `name` (RoboDK stores it inside the .rdk file)."""
    return f'''# {name}
# Station program of the CNC machine tending cell (generated by build_station.py).
# Double click to run it. RoboDK runs this file with its own python3; the work is done by
# station_ctl.py in the project folder, which hands over to the project's Python.
import os
import sys

ACTION = {action!r}
PROJECT = {project!r}    # project folder when the station was built
PYTHON = {python!r}    # project Python when the station was built


def project_folder():
    """Folder of the open station if it holds the project, else the build folder."""
    try:
        from robodk import robolink
        folder = robolink.Robolink().getParam("PATH_OPENSTATION")
        if folder and os.path.isfile(os.path.join(str(folder), "station_ctl.py")):
            return str(folder)
    except Exception:
        pass
    return PROJECT


folder = project_folder()
sys.path.insert(0, folder)
try:
    import station_ctl
except ImportError:
    from robodk import robolink
    robolink.Robolink().ShowMessage("station_ctl.py not found in " + folder +
                                    " - open the station from the project folder", True)
    raise
station_ctl.main(ACTION, folder, PYTHON)
'''
