import socket
import subprocess
import sys
import time
from pathlib import Path
from unittest.mock import MagicMock

import pytest

ROOT = Path(__file__).resolve().parent.parent

try:
    import tkinter  # noqa: F401
except ImportError:  # Tkinter olmayan ortam (ör. CI): testler pencere açmaz, bu yüzden sahte modül yeterli
    stub = MagicMock()
    stub.Tk = type("Tk", (), {})
    sys.modules["tkinter"] = stub
    sys.modules["tkinter.ttk"] = MagicMock()


def _free_port() -> int:
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


@pytest.fixture
def plc_server():
    """factory_plc.py'yi ayrı süreç olarak başlatır. `launch(*args, port=None)` portu döndürür, `launch.stop(port)` süreci durdurur."""
    processes: dict[int, subprocess.Popen] = {}

    def launch(*extra_args: str, port: int | None = None) -> int:
        port = port or _free_port()
        process = subprocess.Popen(
            [sys.executable, str(ROOT / "factory_plc.py"), "--port", str(port), *extra_args],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
        processes[port] = process
        deadline = time.time() + 10
        while time.time() < deadline:
            try:
                socket.create_connection(("127.0.0.1", port), timeout=0.2).close()
                return port
            except OSError:
                time.sleep(0.1)
        raise RuntimeError("PLC sunucusu zamanında başlamadı")

    def stop(port: int) -> None:
        process = processes.pop(port, None)
        if process:
            process.terminate()
            process.wait(timeout=5)

    launch.stop = stop
    yield launch
    for port in list(processes):
        stop(port)
