"""PLC karar mantığı için deterministik birim testleri (ağ yok, saat sahte: zamanı testin kendisi ilerletir)."""

import random

from factory_plc import (
    HR_AGV_HEARTBEAT, HR_COMMAND, HR_DOOR_PERMISSION, HR_DOOR_REQUEST_ID, HR_DROPOFF, HR_FAULT_FLAG,
    HR_PICKUP, HR_PLC_HEARTBEAT, HR_STATUS, SNAPSHOT_SIZE, PlcConfig, PlcLogic,
)

TICK = 0.1


def make_logic(**overrides) -> PlcLogic:
    # Varsayılan olarak rastgele yanıtsızlık kapalıdır; testler gerektiğinde açar. Tohum sabit: sonuçlar tekrarlanabilir.
    config = PlcConfig(**{"drop_probability": 0.0, **overrides})
    return PlcLogic(config, random.Random(7))


def bank(**registers: int) -> list[int]:
    # İsimle verilen değerlerle bir register görüntüsü (HR[0]-HR[8]) üretir; verilmeyenler 0'dır.
    names = {
        "command": HR_COMMAND, "pickup": HR_PICKUP, "dropoff": HR_DROPOFF, "status": HR_STATUS,
        "door": HR_DOOR_PERMISSION, "fault": HR_FAULT_FLAG, "request": HR_DOOR_REQUEST_ID,
        "agv_hb": HR_AGV_HEARTBEAT,
    }
    regs = [0] * SNAPSHOT_SIZE
    for name, value in registers.items():
        regs[names[name]] = value
    return regs


def without_heartbeat(writes: list[tuple[int, int]]) -> list[tuple[int, int]]:
    return [(a, v) for a, v in writes if a != HR_PLC_HEARTBEAT]


def apply(regs: list[int], writes: list[tuple[int, int]]) -> None:
    # PLC'nin yazdıklarını sahte register bankasına uygular (gerçek sunucunun yaptığı iş).
    for address, value in writes:
        regs[address] = value


def run_door_scenario(logic: PlcLogic, regs: list[int], seconds: float, agv_heartbeat: bool = False):
    """PLC'yi 0,1 sn adımlarla ilerletir; kapı izninin yazıldığı zamanı (hiç yazılmadıysa None) döndürür."""
    now = 0.0
    while now <= seconds:
        if agv_heartbeat:
            regs[HR_AGV_HEARTBEAT] = int(now) + 1
        writes = logic.step(regs, now)
        if (HR_DOOR_PERMISSION, 1) in writes:
            return now
        apply(regs, writes)
        now += TICK
    return None


def test_assigns_random_task_after_idle_delay():
    logic = make_logic(new_task_delay=2.0)
    regs = bank()
    assert without_heartbeat(logic.step(regs, 0.0)) == []
    assert without_heartbeat(logic.step(regs, 1.9)) == []
    writes = without_heartbeat(logic.step(regs, 2.1))
    values = dict(writes)
    assert values[HR_COMMAND] == 1
    assert values[HR_PICKUP] in (1, 2, 3)
    assert values[HR_DROPOFF] in (1, 2, 3)
    assert writes[-1][0] == HR_COMMAND, "komut en son yazılmalı: AGV eksik görev okumasın"


def test_no_new_task_while_one_is_active():
    logic = make_logic(new_task_delay=0.0)
    regs = bank(command=1, pickup=2, dropoff=1, status=1)
    for step in range(50):
        assert (HR_COMMAND, 1) not in logic.step(regs, step * TICK)


def test_door_permission_arrives_between_3_and_8_seconds():
    for seed in range(5):
        logic = PlcLogic(PlcConfig(drop_probability=0.0), random.Random(seed))
        granted_at = run_door_scenario(logic, bank(status=3, request=1), seconds=10, agv_heartbeat=True)
        assert granted_at is not None
        assert 3.0 <= granted_at <= 8.1


def test_fault_flag_keeps_door_closed():
    logic = make_logic()
    assert run_door_scenario(logic, bank(status=3, request=1, fault=1), seconds=15, agv_heartbeat=True) is None


def test_fault_flag_set_while_waiting_withholds_permission():
    logic = make_logic(door_delay_range=(5.0, 5.0))
    regs = bank(status=3, request=1)
    logic.step(regs, 0.0)
    regs[HR_FAULT_FLAG] = 1
    assert run_door_scenario(logic, regs, seconds=8) is None


def test_random_drop_probability_one_never_answers():
    logic = PlcLogic(PlcConfig(drop_probability=1.0), random.Random(1))
    assert run_door_scenario(logic, bank(status=3, request=1), seconds=15, agv_heartbeat=True) is None


def test_retry_with_new_request_id_is_answered_after_fault_clears():
    logic = make_logic()
    regs = bank(status=3, request=1, fault=1)
    assert run_door_scenario(logic, regs, seconds=3) is None
    regs[HR_FAULT_FLAG] = 0
    regs[HR_DOOR_REQUEST_ID] = 2
    assert run_door_scenario(logic, regs, seconds=9, agv_heartbeat=True) is not None


def test_same_request_id_is_not_processed_twice():
    logic = make_logic(door_delay_range=(3.0, 3.0))
    regs = bank(status=3, request=1)
    granted = []
    now = 0.0
    while now < 12:
        regs[HR_AGV_HEARTBEAT] = int(now) + 1
        writes = logic.step(regs, now)
        if (HR_DOOR_PERMISSION, 1) in writes:
            granted.append(now)
            regs[HR_DOOR_PERMISSION] = 0  # permission consumed; AGV does not re-request
        now += TICK
    assert len(granted) == 1


def test_door_closes_when_agv_leaves_door_state():
    logic = make_logic()
    assert (HR_DOOR_PERMISSION, 0) in logic.step(bank(status=4, door=1), 0.0)


def test_completion_resets_task_and_door_registers():
    logic = make_logic()
    writes = dict(logic.step(bank(status=6, command=1, pickup=2, dropoff=3, door=1, request=2), 0.0))
    for address in (HR_COMMAND, HR_PICKUP, HR_DROPOFF, HR_DOOR_PERMISSION, HR_DOOR_REQUEST_ID):
        assert writes[address] == 0


def test_error_then_agv_reset_cancels_task():
    logic = make_logic()
    logic.step(bank(status=99, command=1, pickup=1, dropoff=1, request=3), 0.0)
    writes = dict(logic.step(bank(status=0, command=1, pickup=1, dropoff=1, request=3), 0.5))
    assert writes[HR_COMMAND] == 0 and writes[HR_DOOR_REQUEST_ID] == 0


def test_watchdog_withholds_permission_when_agv_heartbeat_stalls():
    logic = make_logic(door_delay_range=(7.0, 7.0), heartbeat_timeout=5.0)
    regs = bank(status=3, request=1, agv_hb=42)  # counter never changes
    assert run_door_scenario_fixed_heartbeat(logic, regs, seconds=9) is None
    assert logic.agv_alive is False


def run_door_scenario_fixed_heartbeat(logic, regs, seconds):
    now = 0.0
    while now <= seconds:
        writes = logic.step(regs, now)
        if (HR_DOOR_PERMISSION, 1) in writes:
            return now
        apply(regs, writes)
        now += TICK
    return None


def test_watchdog_recovers_when_heartbeat_resumes():
    logic = make_logic(heartbeat_timeout=2.0)
    regs = bank(agv_hb=1)
    for step in range(40):
        logic.step(regs, step * TICK)
    assert logic.agv_alive is False
    regs[HR_AGV_HEARTBEAT] = 2
    logic.step(regs, 4.1)
    assert logic.agv_alive is True


def test_plc_heartbeat_increments_every_second():
    logic = make_logic()
    regs = bank()
    seen = []
    now = 0.0
    while now < 3.5:
        for address, value in logic.step(regs, now):
            if address == HR_PLC_HEARTBEAT:
                seen.append(value)
        now += TICK
    assert seen == [1, 2, 3, 4]
