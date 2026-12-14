"""Uçtan uca testler: AgvController ile gerçek bir factory_plc.py süreci arasında gerçek Modbus TCP trafiği."""

import csv
import queue
import time
from pathlib import Path

import pytest

from agv_robot import AgvConfig, AgvController

PLC_FAST = ["--door-min", "0.4", "--door-max", "0.8", "--task-delay", "0.3", "--seed", "3"]


class Harness:
    """AGV denetleyicisini çalıştırır ve olay kuyruğunu test için toplar (arayüz yerine geçer)."""

    def __init__(self, port: int, log_dir: Path, **overrides) -> None:
        defaults = dict(
            port=port, phase_range=(0.2, 0.4), door_timeout=3.0, heartbeat_period=0.3,
            heartbeat_timeout=2.0, log_dir=log_dir,
        )
        self.events: queue.Queue = queue.Queue()
        self.controller = AgvController(self.events, AgvConfig(**{**defaults, **overrides}))
        self.state: dict = {}
        self.logs: list[str] = []
        self.controller.start()

    def wait_for(self, predicate, timeout: float = 30.0) -> bool:
        # Koşul sağlanana veya süre dolana kadar olay kuyruğunu boşaltıp son durumu kontrol eder.
        deadline = time.time() + timeout
        while time.time() < deadline:
            self._drain()
            if self.state and predicate(self.state):
                return True
            time.sleep(0.05)
        self._drain()
        return bool(self.state) and predicate(self.state)

    def _drain(self) -> None:
        while True:
            try:
                event = self.events.get_nowait()
            except queue.Empty:
                return
            if event[0] == "state":
                self.state = event[1]
            else:
                self.logs.append(event[3])

    def close(self) -> None:
        self.controller.stop()
        self.controller.join(timeout=5)


@pytest.fixture
def harness_factory(tmp_path):
    created: list[Harness] = []

    def make(port: int, **overrides) -> Harness:
        harness = Harness(port, tmp_path, **overrides)
        created.append(harness)
        return harness

    yield make
    for harness in created:
        harness.close()


def test_full_task_cycle_updates_stats_and_writes_csv(plc_server, harness_factory, tmp_path):
    port = plc_server(*PLC_FAST, "--drop-prob", "0")
    agv = harness_factory(port)
    assert agv.wait_for(lambda s: s["stats"]["completed"] == 1), "görev tamamlanmadı"
    assert agv.state["stats"]["failed"] == 0 and agv.state["stats"]["average_s"] > 0
    agv.close()

    task_rows = list(csv.reader((next(tmp_path.glob("gorev_ozeti_*.csv"))).open(encoding="utf-8-sig")))
    assert task_rows[0][0] == "baslangic" and task_rows[1][-1] == "Tamamlandı"
    message_rows = list(csv.reader((next(tmp_path.glob("mesaj_gecmisi_*.csv"))).open(encoding="utf-8-sig")))
    assert any("Görev tamamlandı" in row[2] for row in message_rows[1:])


def test_door_timeout_after_all_attempts_enters_error_and_reset_recovers(plc_server, harness_factory):
    port = plc_server(*PLC_FAST, "--drop-prob", "1.0")
    agv = harness_factory(port, door_timeout=1.0)
    assert agv.wait_for(lambda s: s["level"] == "error" and s["can_reset"]), "hata durumuna geçilmedi"
    assert agv.state["stats"]["door_timeouts"] == 3
    assert agv.state["stats"]["failed"] == 1
    assert sum("tekrarlanıyor" in line for line in agv.logs) == 2

    agv.controller.request_reset()
    assert agv.wait_for(lambda s: s["level"] != "error" and not s["can_reset"])


def test_fault_button_flag_forces_error_and_reset_clears_flag(plc_server, harness_factory):
    port = plc_server(*PLC_FAST, "--drop-prob", "0")
    agv = harness_factory(port, door_timeout=1.0)
    assert agv.wait_for(lambda s: s["connected"])
    agv.controller.enable_door_fault_simulation()
    assert agv.wait_for(lambda s: s["level"] == "error" and s["can_reset"])
    assert agv.state["fault_active"] is True

    agv.controller.request_reset()
    assert agv.wait_for(lambda s: not s["fault_active"] and not s["can_reset"])


def test_agv_detects_frozen_plc_program_via_heartbeat(plc_server, harness_factory):
    port = plc_server(*PLC_FAST, "--freeze-after", "2")
    agv = harness_factory(port)
    assert agv.wait_for(lambda s: s["connected"] and s["plc_alive"])
    assert agv.wait_for(lambda s: not s["plc_alive"], timeout=15), "watchdog PLC kaybını algılamadı"
    assert any("WATCHDOG" in line for line in agv.logs)


def test_agv_reconnects_and_completes_task_after_plc_restart(plc_server, harness_factory):
    port = plc_server(*PLC_FAST, "--drop-prob", "0", "--task-delay", "60")  # boşta kalsın
    agv = harness_factory(port)
    assert agv.wait_for(lambda s: s["connected"])

    plc_server.stop(port)
    assert agv.wait_for(lambda s: not s["connected"], timeout=10), "bağlantı kopması algılanmadı"

    plc_server(*PLC_FAST, "--drop-prob", "0", port=port)
    assert agv.wait_for(lambda s: s["connected"], timeout=15), "AGV yeniden bağlanmadı"
    assert agv.wait_for(lambda s: s["stats"]["completed"] == 1, timeout=40), "yeniden bağlandıktan sonra görev tamamlanmadı"
    assert any("bağlantısı kesildi" in line for line in agv.logs)
