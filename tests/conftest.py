"""Fixtures for the twincat-ads integration tests.

Two clients talk to the system under test:
- ``plc``: a pyads client acting on the PLC like an engineering tool or HMI,
- ``ioc``: the test IOC (tests/ioc), driven through PVAccess and its iocsh.

Both connect to the ADS test server in server/ads_test_server.py.
"""

import contextlib
import ctypes
import datetime
import os
import re
import socket
import subprocess
import sys
import time
from pathlib import Path

import pexpect
import pyads
import pytest
from p4p.client.thread import Context

from server.symbols import DEFAULT_PORT, find

TESTS_DIR = Path(__file__).parent
IOC_TOP = TESTS_DIR / "ioc"
IOC_BOOT = IOC_TOP / "iocBoot" / "iocAdsTest"
LOG_DIR = TESTS_DIR / "logs"

SERVER_IP = "127.0.0.2"
SERVER_NET_ID = "127.0.0.2.1.1"
SERVER_TCP_PORT = 48898
# pyads and the IOC would both derive 127.0.0.1.1.1 from their source address;
# a distinct NetId keeps the two ADS clients apart.
PYADS_NET_ID = "127.0.0.3.1.1"
# The emulated PLC clock runs behind the host, so PLC and EPICS timestamps differ
PLC_CLOCK_OFFSET = -1000.0


def pytest_collection_modifyitems(items):
    items.sort(key=lambda item: item.get_closest_marker("disruptive") is not None)


def wait_until(predicate, timeout, message, interval=0.05):
    deadline = time.monotonic() + timeout
    while True:
        result = predicate()
        if result:
            return result
        if time.monotonic() > deadline:
            raise AssertionError(f"timeout after {timeout} s: {message}")
        time.sleep(interval)


class AdsServer:
    """The ADS test server running as subprocess."""

    def __init__(self):
        self.proc = None

    def start(self):
        LOG_DIR.mkdir(exist_ok=True)
        log = open(LOG_DIR / "ads_server.log", "a")
        self.proc = subprocess.Popen(
            [sys.executable, "-m", "server.ads_test_server", "--host", SERVER_IP,
             "--clock-offset", str(PLC_CLOCK_OFFSET)],
            cwd=TESTS_DIR, stdout=log, stderr=subprocess.STDOUT,
        )
        wait_until(self._accepts, 10, "ADS test server did not start")

    def stop(self):
        self.proc.terminate()
        self.proc.wait(10)

    def restart(self):
        self.stop()
        self.start()

    def _accepts(self):
        if self.proc.poll() is not None:
            raise RuntimeError(f"ADS test server exited, see {LOG_DIR / 'ads_server.log'}")
        with contextlib.suppress(OSError), socket.create_connection((SERVER_IP, SERVER_TCP_PORT), 0.2):
            return True
        return False


class Plc:
    """pyads client: reads and writes PLC symbols by name, like an HMI would."""

    def __init__(self):
        self._connections = {}

    def connection(self, port=DEFAULT_PORT) -> pyads.Connection:
        if port not in self._connections:
            conn = pyads.Connection(SERVER_NET_ID, port, SERVER_IP)
            conn.open()
            self._connections[port] = conn
        return self._connections[port]

    def read(self, name, port=DEFAULT_PORT):
        sym = find(name, port)
        raw = self.connection(port).read_by_name(name, ctypes.c_ubyte * sym.size)
        return sym.decode(bytes(raw))

    def write(self, name, value, port=DEFAULT_PORT):
        sym = find(name, port)
        self.connection(port).write_by_name(name, list(sym.encode(value)), ctypes.c_ubyte * sym.size)

    def state(self, port=DEFAULT_PORT) -> int:
        return self.connection(port).read_state()[0]

    def set_state(self, state, port=DEFAULT_PORT):
        self.connection(port).write_control(state, 0, 0, pyads.PLCTYPE_INT)

    def online_change(self, port=DEFAULT_PORT):
        """Bump the symbol version, which the test server treats as an online change."""
        conn = self.connection(port)
        version = conn.read(pyads.constants.ADSIGRP_SYM_VERSION, 0, pyads.PLCTYPE_BYTE)
        conn.write(pyads.constants.ADSIGRP_SYM_VERSION, 0, (version + 1) % 256, pyads.PLCTYPE_BYTE)

    def close(self):
        for conn in self._connections.values():
            conn.close()
        self._connections.clear()


def _same(value, expected):
    if callable(expected):
        return expected(value)
    if hasattr(value, "tolist"):
        value = value.tolist()
    return value == expected


class _Transcript:
    """pexpect logfile that writes the IOC console to a file and keeps a copy in memory."""

    def __init__(self, path):
        self._file = open(path, "a")
        self._chunks = []

    def write(self, data):
        self._file.write(data)
        self._chunks.append(data)

    def flush(self):
        self._file.flush()

    def text(self) -> str:
        return "".join(self._chunks)


AMS_STATE_CHANGE = re.compile(r'Ams-port, (\d+), state change: "[^"]*" -> "([A-Z_ ]+)"')

# CA monitor output: "<pv> <yyyy-mm-dd> <hh:mm:ss.ffffff> <value>"
CAMONITOR_LINE = re.compile(r"^(\S+)\s+(\d{4}-\d\d-\d\d \d\d:\d\d:\d\d\.\d+)\s+(\S+)")


def camonitor_executable() -> Path:
    """camonitor of the EPICS base the test IOC was built against (see envPaths)."""
    env_paths = (IOC_BOOT / "envPaths").read_text()
    base = re.search(r'epicsEnvSet\("EPICS_BASE","([^"]+)"\)', env_paths).group(1)
    executable = next(Path(base).glob("bin/*/camonitor"), None)
    if executable is None:
        raise RuntimeError(f"camonitor not found in {base}/bin")
    return executable

class Ioc:
    """The test IOC: an iocsh session plus a PVAccess client for its records."""

    PROMPT = "epics> "

    def __init__(self, name, script="st.cmd", prefix="ADS_TEST:", pva_port=15076, env=None):
        self.name = name
        self.script = script
        self.prefix = prefix
        self.env = {
            # Keep CA and PVA traffic on the loopback, away from other IOCs
            "EPICS_CAS_INTF_ADDR_LIST": "127.0.0.1",
            "EPICS_CA_AUTO_ADDR_LIST": "NO",
            "EPICS_CA_ADDR_LIST": "127.0.0.1",
            "EPICS_PVAS_INTF_ADDR_LIST": "127.0.0.1",
            "EPICS_PVAS_BROADCAST_PORT": str(pva_port),
            "PLC_IP": SERVER_IP,
            "PLC_AMS_NET_ID": SERVER_NET_ID,
            "P": prefix,
            **(env or {}),
        }
        self.pva = Context("pva", useenv=False, conf={
            "EPICS_PVA_ADDR_LIST": "127.0.0.1",
            "EPICS_PVA_AUTO_ADDR_LIST": "NO",
            "EPICS_PVA_BROADCAST_PORT": str(pva_port),
        })
        self.proc = None
        self.startup_log = ""

    def start(self, timeout=60):
        executable = next(IOC_TOP.glob("bin/*/adsTestIoc"), None)
        if executable is None:
            raise RuntimeError("test IOC not built, run: make -C tests/ioc")
        LOG_DIR.mkdir(exist_ok=True)
        self.proc = pexpect.spawn(
            str(executable), [self.script], cwd=IOC_BOOT, env={**os.environ, **self.env},
            encoding="utf-8", codec_errors="replace", timeout=timeout,
        )
        self.transcript = _Transcript(LOG_DIR / f"{self.name}.log")
        self.proc.logfile_read = self.transcript
        self.proc.expect_exact("iocRun: All initialization complete")
        self.startup_log = self.proc.before
        self.proc.expect_exact(self.PROMPT)

    def stop(self):
        if self.proc is None or not self.proc.isalive():
            return
        self.proc.sendline("exit")
        try:
            self.proc.expect(pexpect.EOF, timeout=15)
        except pexpect.TIMEOUT:
            self.proc.terminate(force=True)
            raise AssertionError(f"{self.name} did not exit within 15 s")

    def run(self, command, timeout=10) -> str:
        """Run an iocsh command and return its output."""
        self.proc.sendline(command)
        self.proc.expect_exact(self.PROMPT, timeout=timeout)
        return self.proc.before.split("\n", 1)[-1]  # drop the echoed command

    def ams_state(self, ams_port=DEFAULT_PORT):
        """Last ADS state of ``ams_port`` reported by the driver's cyclicThread, or None."""
        self.run("")  # pull pending console output into the transcript
        states = [state for port, state in AMS_STATE_CHANGE.findall(self.transcript.text())
                  if int(port) == ams_port]
        return states[-1] if states else None

    def wait_for_ams_state(self, state, ams_port=DEFAULT_PORT, timeout=10):
        """Wait until the driver itself has seen ``ams_port`` in ``state`` (e.g. "ADSSTATE_RUN").

        Not observable through .AMSPORTSTATE. (see NOTES-code-inconsistencies.md),
        so this reads the driver's console message instead.
        """
        wait_until(lambda: self.ams_state(ams_port) == state, timeout,
                   f"{self.name} did not report ams-port {ams_port} as {state}")

    def pv(self, name) -> str:
        return self.prefix + name

    def get(self, name, timeout=5):
        return self.pva.get(self.pv(name), timeout=timeout)

    def put(self, name, value, timeout=5):
        self.pva.put(self.pv(name), value, wait=True, timeout=timeout)

    def wait_for(self, name, expected, timeout=5):
        """Wait until the PV equals ``expected`` (a value, pytest.approx or a predicate)."""
        last = []

        def check():
            last[:] = [self.get(name)]
            return _same(last[0], expected)

        try:
            wait_until(check, timeout, "")
        except AssertionError:
            raise AssertionError(f"{self.pv(name)} is {last[0]!r}, expected {expected!r}") from None
        return last[0]

    @contextlib.contextmanager
    def monitor(self, name):
        """Collect (arrival time, value) of every update while the block runs."""
        updates = []

        def on_update(value):
            if not isinstance(value, Exception):
                updates.append((time.time(), value))

        sub = self.pva.monitor(self.pv(name), on_update, request="record[queueSize=1000]")
        try:
            yield updates
        finally:
            sub.close()

    def ca_monitor(self, names, duration):
        """Collect (arrival time, record timestamp, value) of every CA update of the PVs.

        QSRV (PVA) coalesces updates that follow each other quickly, whatever the
        pvRequest queueSize; CA delivers every record processing. Use this when
        each single update matters. The first update per PV is the current value.
        """
        updates = {name: [] for name in names}
        proc = pexpect.spawn(
            str(camonitor_executable()), [self.pv(name) for name in names],
            env={**os.environ, "EPICS_CA_AUTO_ADDR_LIST": "NO", "EPICS_CA_ADDR_LIST": "127.0.0.1"},
            encoding="utf-8", codec_errors="replace",
        )
        deadline = time.monotonic() + duration
        try:
            while (remaining := deadline - time.monotonic()) > 0:
                if proc.expect([r"\r\n", pexpect.TIMEOUT, pexpect.EOF], timeout=remaining) != 0:
                    break
                arrival = time.time()
                match = CAMONITOR_LINE.match(proc.before)
                if match and match.group(1).startswith(self.prefix):
                    pv, stamp, value = match.groups()
                    stamp = datetime.datetime.strptime(stamp, "%Y-%m-%d %H:%M:%S.%f").timestamp()
                    updates[pv[len(self.prefix):]].append((arrival, stamp, float(value)))
        finally:
            proc.terminate(force=True)
        return updates

    def close(self):
        self.stop()
        self.pva.close()


@pytest.fixture(scope="session")
def ads_server():
    server = AdsServer()
    server.start()
    yield server
    server.stop()


@pytest.fixture(scope="session")
def plc(ads_server):
    pyads.open_port()
    pyads.set_local_address(PYADS_NET_ID)
    client = Plc()
    yield client
    client.close()
    pyads.close_port()


@pytest.fixture(scope="session")
def ioc(ads_server):
    instance = Ioc("ioc")
    instance.start()
    yield instance
    instance.close()
