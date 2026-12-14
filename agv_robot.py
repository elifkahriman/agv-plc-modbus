"""AGV (otonom forklift) simülasyonu: Modbus TCP istemcisi ve Tkinter paneli.

Mimari: AgvController (arka plan iş parçacığı, durum makinesi) PLC ile ModbusLink üzerinden konuşur ve
olayları bir kuyruğa koyar; Dashboard (Tkinter) yalnızca bu kuyruğu okur, böylece arayüz ağ beklemez.
İkinci bir iş parçacığı PLC ile heartbeat alışverişi yapar; CsvRecorder mesaj geçmişini ve görev özetlerini kaydeder.
"""

import argparse
import csv
import queue
import random
import threading
import time
import tkinter as tk
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from tkinter import ttk

from pymodbus.client import ModbusTcpClient
from pymodbus.exceptions import ModbusException

# Holding register haritası (README bölüm 2 ile aynı).
# HR[6]-HR[8], ödevdeki haritaya eklenen yardımcı registerlardır.
HR_COMMAND = 0
HR_PICKUP = 1
HR_DROPOFF = 2
HR_STATUS = 3
HR_DOOR_PERMISSION = 4
HR_FAULT_FLAG = 5
HR_DOOR_REQUEST_ID = 6  # her kapı isteğinde yazılan deneme numarası (1-3)
HR_AGV_HEARTBEAT = 7  # AGV'nin her saniye artan sayacı
HR_PLC_HEARTBEAT = 8  # PLC'nin her saniye artan sayacı
TASK_BLOCK_SIZE = HR_DOOR_REQUEST_ID + 1  # boştayken HR[0]-HR[6] tek okumayla alınır

STATUS_IDLE = 0
STATUS_TO_PICKUP = 1
STATUS_LOADING = 2
STATUS_AT_DOOR = 3
STATUS_TO_DROPOFF = 4
STATUS_UNLOADING = 5
STATUS_DONE = 6
STATUS_ERROR = 99

STATUS_NAMES = {
    STATUS_IDLE: "Beklemede",
    STATUS_TO_PICKUP: "Alma Noktasına Gidiyor",
    STATUS_LOADING: "Yük Alınıyor",
    STATUS_AT_DOOR: "Otomatik Kapıda - İzin Bekliyor",
    STATUS_TO_DROPOFF: "Bırakma Noktasına Gidiyor",
    STATUS_UNLOADING: "Yük Bırakılıyor",
    STATUS_DONE: "Görev Tamamlandı",
    STATUS_ERROR: "HATA / İLETİŞİM ZAMAN AŞIMI",
}

REGISTER_NAMES = {
    HR_COMMAND: "Görev Komutu",
    HR_PICKUP: "Alma Noktası",
    HR_DROPOFF: "Bırakma Noktası",
    HR_STATUS: "AGV Durumu",
    HR_DOOR_PERMISSION: "Kapı İzni",
    HR_FAULT_FLAG: "Arıza Simülasyonu",
    HR_DOOR_REQUEST_ID: "Kapı İstek No",
    HR_AGV_HEARTBEAT: "AGV Heartbeat",
    HR_PLC_HEARTBEAT: "PLC Heartbeat",
}

# Zamanlama: kapı izni 0,25 sn'de bir, boştayken görev 0,5 sn'de bir sorgulanır; bağlantı kopunca 2 sn'de bir yeniden denenir.
DOOR_POLL_PERIOD_S = 0.25
IDLE_POLL_PERIOD_S = 0.5
COMPLETION_ACK_TIMEOUT_S = 5.0
RECONNECT_PERIOD_S = 2.0
RETURN_HOME_S = 2.0

LEVEL_IDLE, LEVEL_ACTIVE, LEVEL_WAIT, LEVEL_ERROR = "idle", "active", "wait", "error"

PROGRESS_STEPS = [
    "Görev Alındı",
    "Alma Noktası",
    "Yük Alma",
    "Kapıya Yaklaşma",
    "Kapı İzni",
    "Bırakma Noktası",
    "Yük Bırakma",
    "Tamamlandı",
]

# Saha haritası koordinatları (piksel). Yalnızca görselleştirme içindir, iş mantığını etkilemez.
MAP_WIDTH, MAP_HEIGHT = 600, 240
WALL_X = 300
DOOR_GAP = (92, 148)
WAYPOINTS = {
    "home": (40, 205),
    "door_front": (252, 120),
    "door_back": (348, 120),
    **{f"P{n}": (110, y) for n, y in zip((1, 2, 3), (50, 120, 190))},
    **{f"D{n}": (490, y) for n, y in zip((1, 2, 3), (50, 120, 190))},
}


@dataclass(frozen=True)
class AgvConfig:
    """Komut satırından ayarlanabilen AGV parametreleri (varsayılanlar ödevdeki değerlerdir)."""

    host: str = "127.0.0.1"
    port: int = 5020
    phase_range: tuple[float, float] = (2.0, 3.0)
    door_timeout: float = 10.0
    max_attempts: int = 3
    heartbeat_period: float = 1.0
    heartbeat_timeout: float = 5.0
    log_dir: Path | None = field(default_factory=lambda: Path(__file__).resolve().parent / "logs")


@dataclass
class TaskStats:
    """Arayüzdeki istatistik panelinin verisi."""

    completed: int = 0
    failed: int = 0
    door_timeouts: int = 0
    total_duration_s: float = 0.0
    last_duration_s: float | None = None

    def as_dict(self) -> dict:
        average = self.total_duration_s / self.completed if self.completed else None
        return {
            "completed": self.completed,
            "failed": self.failed,
            "door_timeouts": self.door_timeouts,
            "average_s": average,
            "last_s": self.last_duration_s,
        }


class StopRequested(Exception):
    """Uygulama kapanırken arka plan iş parçacıklarını güvenle sonlandırmak için fırlatılır."""


def describe_register(address: int, value: int) -> str:
    """Log mesajlarında register değerini okunur Türkçe anlamıyla gösterir."""
    if address == HR_COMMAND:
        return "Yeni Görev Atandı" if value == 1 else "Görev Yok"
    if address == HR_PICKUP:
        return f"P{value}" if value else "-"
    if address == HR_DROPOFF:
        return f"D{value}" if value else "-"
    if address == HR_STATUS:
        return STATUS_NAMES.get(value, "Bilinmiyor")
    if address == HR_DOOR_PERMISSION:
        return "Açık / İzin Verildi" if value == 1 else "Kapalı / Beklemede"
    if address == HR_FAULT_FLAG:
        return "İletişim Kopukluğu Simülasyonu" if value == 1 else "Normal Mod"
    if address == HR_DOOR_REQUEST_ID:
        return f"Deneme {value}" if value else "İstek Yok"
    return str(value)


class CsvRecorder:
    """Mesaj geçmişini ve görev başına bir özet satırını CSV'ye yazar (Excel'de Türkçe karakterler için UTF-8 BOM)."""

    def __init__(self, directory: Path | None) -> None:
        self._lock = threading.Lock()
        self._files: list = []
        self._messages = None
        self._tasks = None
        self.message_path: Path | None = None
        self.task_path: Path | None = None
        if directory is None:
            return
        directory.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.message_path = directory / f"mesaj_gecmisi_{stamp}.csv"
        self.task_path = directory / f"gorev_ozeti_{stamp}.csv"
        self._messages = self._open(self.message_path, ["zaman_damgasi", "seviye", "mesaj"])
        self._tasks = self._open(
            self.task_path,
            ["baslangic", "bitis", "alis_noktasi", "birakis_noktasi", "sure_sn", "kapi_denemesi", "sonuc"],
        )

    def _open(self, path: Path, header: list[str]):
        handle = open(path, "w", newline="", encoding="utf-8-sig")
        self._files.append(handle)
        writer = csv.writer(handle)
        writer.writerow(header)
        handle.flush()
        return writer, handle

    def log(self, stamp: datetime, level: str, message: str) -> None:
        self._write(self._messages, [stamp.isoformat(timespec="milliseconds"), level, message])

    def task(self, started: datetime, finished: datetime, pickup: int, dropoff: int,
             duration_s: float, attempts: int, result: str) -> None:
        self._write(self._tasks, [
            started.isoformat(timespec="seconds"), finished.isoformat(timespec="seconds"),
            f"P{pickup}", f"D{dropoff}", f"{duration_s:.1f}", attempts, result,
        ])

    def _write(self, target, row: list) -> None:
        if target is None:
            return
        writer, handle = target
        with self._lock:
            if not handle.closed:
                writer.writerow(row)
                handle.flush()

    def close(self) -> None:
        with self._lock:
            for handle in self._files:
                handle.close()


class ModbusLink:
    """İş parçacığı güvenli Modbus istemci sarmalayıcısı: otomatik yeniden bağlanma ve register düzeyinde loglama."""

    def __init__(self, controller: "AgvController", config: AgvConfig) -> None:
        self._controller = controller
        self._client = ModbusTcpClient(config.host, port=config.port, timeout=1.5, retries=1)
        self._lock = threading.RLock()
        self._last_seen: dict[int, int] = {}
        self._connected = False
        self._failure_logged = False

    def close(self) -> None:
        self._client.close()

    def read(self, address: int, count: int, quiet: bool = False) -> list[int]:
        response = self._execute(lambda: self._client.read_holding_registers(address, count=count))
        values = list(response.registers)
        if quiet:
            return values
        # Aynı değeri her turda tekrar loglamamak için yalnızca değişen register değerleri "OKUMA" olarak yazılır.
        for offset, value in enumerate(values):
            register = address + offset
            if self._last_seen.get(register) != value:
                self._last_seen[register] = value
                self._controller.log(
                    f"OKUMA   HR[{register}] = {value}  ({REGISTER_NAMES[register]}: {describe_register(register, value)})",
                    "read",
                )
        return values

    def write(self, address: int, value: int, quiet: bool = False) -> None:
        self._execute(lambda: self._client.write_register(address, value))
        if quiet:
            return
        self._last_seen[address] = value
        self._controller.log(
            f"YAZMA   HR[{address}] <- {value}  ({REGISTER_NAMES[address]}: {describe_register(address, value)})",
            "write",
        )

    def _execute(self, operation):
        """İşlemi çalıştırır; bağlantı yoksa başarılı olana kadar 2 sn aralıkla yeniden dener (kilit yalnızca G/Ç sırasında tutulur)."""
        while True:
            self._controller.check_stop()
            with self._lock:
                try:
                    if not self._client.connected and not self._client.connect():
                        raise ConnectionError("PLC'ye bağlanılamadı")
                    response = operation()
                    if response.isError():
                        raise ModbusException(str(response))
                    self._failure_logged = False
                    self._set_connected(True)
                    return response
                except (ModbusException, OSError) as exc:
                    # Bağlantı hatası: soketi kapat, "bağlantı yok" bildir. Hata yalnızca ilk kopmada loglanır (log şişmesin).
                    self._client.close()
                    self._set_connected(False)
                    if not self._failure_logged:
                        self._failure_logged = True
                        self._controller.log(
                            f"Bağlantı hatası: {exc}. {RECONNECT_PERIOD_S:.0f} sn aralıkla yeniden denenecek.", "error"
                        )
            self._controller.sleep(RECONNECT_PERIOD_S)

    def _set_connected(self, connected: bool) -> None:
        if connected != self._connected:
            self._connected = connected
            self._controller.set_connected(connected)


class AgvController(threading.Thread):
    """AGV durum makinesi: Modbus sorgulamasını arka planda yürütür ve durumu arayüze olay olarak iletir."""

    def __init__(self, events: "queue.Queue[tuple]", config: AgvConfig | None = None) -> None:
        super().__init__(name="agv-controller", daemon=True)
        self.config = config or AgvConfig()
        self._events = events
        self._rng = random.Random()
        self._stop_event = threading.Event()
        self._reset_event = threading.Event()
        self._recorder = CsvRecorder(self.config.log_dir)
        self._link = ModbusLink(self, self.config)
        self._stats = TaskStats()
        self._connected = False
        self._plc_alive = True
        self._status_text = "Bağlantı Bekleniyor"
        self._level = LEVEL_IDLE
        self._task_text = "Aktif görev yok"
        self._attempt_text = self._idle_attempt_text()
        self._step = -1
        self._fault_active = False
        self._can_reset = False
        self._awaiting_task_clear = False
        self._target = "home"
        self._move_seconds = 0.0
        self._door_open = False
        self._pickup: int | None = None
        self._dropoff: int | None = None
        self._task_started_wall = datetime.now()
        self._task_started = 0.0
        self._attempts_used = 0

    # --- public API (called from the UI thread) -------------------------------------------------

    def stop(self) -> None:
        self._stop_event.set()

    def request_reset(self) -> None:
        if self._can_reset:
            self._reset_event.set()

    def enable_door_fault_simulation(self) -> None:
        try:
            self._link.write(HR_FAULT_FLAG, 1)
        except StopRequested:
            return
        self._fault_active = True
        self.log("Kapı zaman aşımı simülasyonu etkinleştirildi: PLC kapı isteklerini yanıtsız bırakacak.", "warn")
        self._publish_state()

    # --- helpers used by ModbusLink --------------------------------------------------------------

    def log(self, message: str, level: str = "info") -> None:
        now = datetime.now()
        self._events.put(("log", now.strftime("%H:%M:%S.%f")[:-3], level, message))
        self._recorder.log(now, level, message)

    def check_stop(self) -> None:
        if self._stop_event.is_set():
            raise StopRequested

    def sleep(self, seconds: float) -> None:
        if self._stop_event.wait(seconds):
            raise StopRequested

    def set_connected(self, connected: bool) -> None:
        self._connected = connected
        self.log("PLC bağlantısı kuruldu." if connected else "PLC bağlantısı kesildi.", "ok" if connected else "error")
        self._publish_state()

    # --- state machine ---------------------------------------------------------------------------

    def run(self) -> None:
        threading.Thread(target=self._heartbeat_loop, name="agv-heartbeat", daemon=True).start()
        try:
            self.log(f"AGV başlatıldı. Modbus TCP hedefi: {self.config.host}:{self.config.port}", "info")
            if self._recorder.message_path:
                self.log(f"Kayıt dosyaları: {self._recorder.message_path.parent}", "info")
            while True:
                self._return_home()
                pickup, dropoff = self._wait_for_task()
                if self._execute_task(pickup, dropoff):
                    continue
                self._wait_for_reset()
        except StopRequested:
            pass
        finally:
            self._link.close()
            self._recorder.close()

    def _return_home(self) -> None:
        if self._target != "home":
            self._target, self._move_seconds = "home", RETURN_HOME_S
        self._enter(STATUS_NAMES[STATUS_IDLE], LEVEL_IDLE, step=-1)

    def _wait_for_task(self) -> tuple[int, int]:
        while True:
            regs = self._link.read(0, TASK_BLOCK_SIZE)
            self._sync_fault_flag(regs[HR_FAULT_FLAG])
            # Sıfırlamadan sonra PLC eski görevi temizleyene (HR[0]=0) kadar yeni görev kabul edilmez;
            # aksi halde AGV iptal edilen görevi yeniden alırdı.
            if self._awaiting_task_clear:
                self._awaiting_task_clear = regs[HR_COMMAND] != 0
            elif regs[HR_COMMAND] == 1 and regs[HR_PICKUP] and regs[HR_DROPOFF]:
                return regs[HR_PICKUP], regs[HR_DROPOFF]
            self.sleep(IDLE_POLL_PERIOD_S)

    def _execute_task(self, pickup: int, dropoff: int) -> bool:
        """Görevin tüm aşamalarını sırayla yürütür. Başarıda True, kapı zaman aşımı hatasında False döner."""
        self._begin_task(pickup, dropoff)
        self._phase(STATUS_TO_PICKUP, 1, target=f"P{pickup}")
        self._phase(STATUS_LOADING, 2)
        self.log("Durum geçişi: Otomatik Kapıya Yaklaşıyor (yerel faz, PLC'ye ayrı kod yazılmaz).", "info")
        self._target = "door_front"
        self._local_phase("Otomatik Kapıya Yaklaşıyor", step=3)

        # Kapı izni alınamazsa güvenli durma: HR[3]=99 yazılır ve operatörün sıfırlaması beklenir.
        if not self._door_handshake():
            self._link.write(HR_STATUS, STATUS_ERROR)
            self._enter(STATUS_NAMES[STATUS_ERROR], LEVEL_ERROR, step=4, can_reset=True)
            self.log(
                f"{self.config.max_attempts} denemede de kapı izni alınamadı. AGV güvenli şekilde durduruldu; 'AGV Sıfırla' bekleniyor.",
                "error",
            )
            self._finish_task("Hata: kapı izni zaman aşımı")
            return False

        # İzin alındı: kapıdan geçilerek bırakma noktasına gidilir; kapı, bırakma fazı başlamadan kapanır.
        self._phase(STATUS_TO_DROPOFF, 5, target=f"D{dropoff}")
        self._door_open = False
        self._phase(STATUS_UNLOADING, 6)
        self._link.write(HR_STATUS, STATUS_DONE)
        self._enter(STATUS_NAMES[STATUS_DONE], LEVEL_ACTIVE, step=7)
        self.log("Görev tamamlandı, PLC bilgilendirildi.", "ok")
        self._finish_task("Tamamlandı")
        # PLC görev registerlarını sıfırlayana (HR[0]=0) kadar bekle, sonra beklemeye dön (HR[3]=0).
        self._wait_for_plc_acknowledge()
        self._link.write(HR_STATUS, STATUS_IDLE)
        self._clear_task_display()
        return True

    def _begin_task(self, pickup: int, dropoff: int) -> None:
        self._pickup, self._dropoff = pickup, dropoff
        self._task_text = f"Alış: P{pickup} -> Bırakış: D{dropoff}"
        self._attempt_text = self._idle_attempt_text()
        self._attempts_used = 0
        self._task_started = time.monotonic()
        self._task_started_wall = datetime.now()
        self.log(f"Yeni görev alındı: {self._task_text}", "ok")
        self._enter("Görev Alındı", LEVEL_ACTIVE, step=0)

    def _finish_task(self, result: str) -> None:
        duration = time.monotonic() - self._task_started
        if result == "Tamamlandı":
            self._stats.completed += 1
            self._stats.total_duration_s += duration
            self._stats.last_duration_s = duration
        else:
            self._stats.failed += 1
        self._recorder.task(self._task_started_wall, datetime.now(), self._pickup or 0, self._dropoff or 0,
                            duration, self._attempts_used, result)
        self._publish_state()

    def _clear_task_display(self) -> None:
        self._pickup = self._dropoff = None
        self._task_text = "Aktif görev yok"
        self._attempt_text = self._idle_attempt_text()

    def _idle_attempt_text(self) -> str:
        return f"Kapı İzni Denemesi: -/{self.config.max_attempts}"

    def _phase_duration(self) -> float:
        return self._rng.uniform(*self.config.phase_range)

    def _phase(self, status: int, step: int, target: str | None = None) -> None:
        """Durumu PLC'ye yazar, arayüzü günceller ve hareketi/yüklemeyi taklit etmek için rastgele süre bekler."""
        duration = self._phase_duration()
        self._link.write(HR_STATUS, status)
        if target:
            self._target, self._move_seconds = target, duration
        self._enter(STATUS_NAMES[status], LEVEL_ACTIVE, step=step)
        self.log(f"Durum geçişi: {STATUS_NAMES[status]}", "info")
        self.sleep(duration)

    def _local_phase(self, text: str, step: int) -> None:
        """PLC'ye yazılmayan yerel faz (ör. kapıya yaklaşma): yalnızca arayüz ve harita güncellenir."""
        duration = self._phase_duration()
        self._move_seconds = duration
        self._enter(text, LEVEL_ACTIVE, step=step)
        self.sleep(duration)

    def _door_handshake(self) -> bool:
        """Kapı izni el sıkışması: her denemede HR[6]'ya deneme no yazılır ve `door_timeout` boyunca HR[4] beklenir.
        İzin gelirse True; tüm denemeler zaman aşımına uğrarsa False döner."""
        limit = self.config.max_attempts
        self._link.write(HR_STATUS, STATUS_AT_DOOR)
        for attempt in range(1, limit + 1):
            self._attempts_used = attempt
            self._attempt_text = f"Kapı İzni Denemesi: {attempt}/{limit}"
            self._enter(
                STATUS_NAMES[STATUS_AT_DOOR] if attempt == 1 else f"Kapı İzni Yeniden Deneniyor ({attempt}/{limit})",
                LEVEL_WAIT,
                step=4,
            )
            if attempt > 1:
                self.log(f"Kapı izni isteği tekrarlanıyor (deneme {attempt}/{limit}).", "warn")
            self._link.write(HR_DOOR_REQUEST_ID, attempt)
            if self._wait_for_door_permission(attempt):
                return True
            self._stats.door_timeouts += 1
            self._attempt_text = f"Kapı İzni Denemesi: {attempt}/{limit} (zaman aşımı)"
            self.log(f"ZAMAN AŞIMI: {self.config.door_timeout:g} sn içinde kapı izni gelmedi (deneme {attempt}/{limit}).", "warn")
            self._publish_state()
        return False

    def _wait_for_door_permission(self, attempt: int) -> bool:
        limit = self.config.max_attempts
        started = time.monotonic()
        last_second = -1
        # HR[4]'ü 0,25 sn aralıkla sorgula; saniyede bir arayüzdeki kalan süreyi güncelle.
        while (elapsed := time.monotonic() - started) < self.config.door_timeout:
            if self._link.read(HR_DOOR_PERMISSION, 1)[0] == 1:
                self.log(f"Kapı izni alındı ({elapsed:.1f} sn sonra, deneme {attempt}/{limit}). Kapıdan geçiliyor.", "ok")
                self._attempt_text = f"Kapı İzni Denemesi: {attempt}/{limit} (izin alındı)"
                self._door_open = True
                return True
            if int(elapsed) != last_second:
                last_second = int(elapsed)
                remaining = self.config.door_timeout - elapsed
                self._attempt_text = f"Kapı İzni Denemesi: {attempt}/{limit}  ·  kalan süre {remaining:.0f} sn"
                self._publish_state()
            self.sleep(DOOR_POLL_PERIOD_S)
        return False

    def _wait_for_plc_acknowledge(self) -> None:
        deadline = time.monotonic() + COMPLETION_ACK_TIMEOUT_S
        while time.monotonic() < deadline:
            if self._link.read(HR_COMMAND, 1)[0] == 0:
                return
            self.sleep(DOOR_POLL_PERIOD_S)
        self.log("PLC görev sıfırlamasını zamanında onaylamadı; AGV beklemeye dönüyor.", "warn")

    def _wait_for_reset(self) -> None:
        """Hata durumunda "AGV Sıfırla" butonunu bekler; sonra arıza bayrağını ve durumu sıfırlar."""
        self._reset_event.clear()
        while not self._reset_event.wait(0.2):
            self.check_stop()
        self.log("Operatör AGV sıfırlama komutu verdi.", "info")
        self._link.write(HR_FAULT_FLAG, 0)
        self._fault_active = False
        self._link.write(HR_STATUS, STATUS_IDLE)
        self._awaiting_task_clear = True
        self._clear_task_display()
        self.log("AGV sıfırlandı; yeni görev döngüsü başlıyor.", "ok")

    # --- heartbeat -----------------------------------------------------------------------------------

    def _heartbeat_loop(self) -> None:
        """Her periyotta AGV sayacını yazar, PLC sayacını okur; PLC sayacı `heartbeat_timeout` boyunca değişmezse
        PLC programı kayıp sayılır. TCP bağlantısı açıkken bile PLC programı donabilir, bu yüzden bağlantı tek başına yetmez."""
        counter = 0
        last_plc_value: int | None = None
        changed_at = time.monotonic()
        try:
            while True:
                counter = counter % 65535 + 1
                self._link.write(HR_AGV_HEARTBEAT, counter, quiet=True)
                plc_value = self._link.read(HR_PLC_HEARTBEAT, 1, quiet=True)[0]
                now = time.monotonic()
                if plc_value != last_plc_value:
                    last_plc_value, changed_at = plc_value, now
                    if not self._plc_alive:
                        self._plc_alive = True
                        self.log("PLC heartbeat yeniden alındı; PLC programı yanıt veriyor.", "ok")
                        self._publish_state()
                elif self._plc_alive and now - changed_at > self.config.heartbeat_timeout:
                    self._plc_alive = False
                    self.log(
                        f"WATCHDOG: PLC heartbeat'i {self.config.heartbeat_timeout:g} sn'dir değişmiyor; PLC programı yanıt vermiyor olabilir.",
                        "error",
                    )
                    self._publish_state()
                self.sleep(self.config.heartbeat_period)
        except StopRequested:
            return

    # --- UI state ----------------------------------------------------------------------------------

    def _sync_fault_flag(self, value: int) -> None:
        active = value == 1
        if active != self._fault_active:
            self._fault_active = active
            self._publish_state()

    def _enter(self, status_text: str, level: str, step: int, can_reset: bool = False) -> None:
        self._status_text = status_text
        self._level = level
        self._step = step
        self._can_reset = can_reset
        self._publish_state()

    def _publish_state(self) -> None:
        # Arayüzün ihtiyaç duyduğu tüm durum tek paket olarak kuyruğa konur; Tkinter yalnızca bu kuyruğu okur.
        self._events.put((
            "state",
            {
                "connected": self._connected,
                "plc_alive": self._plc_alive,
                "status_text": self._status_text,
                "level": self._level,
                "task_text": self._task_text,
                "attempt_text": self._attempt_text,
                "step": self._step,
                "fault_active": self._fault_active,
                "can_reset": self._can_reset,
                "target": self._target,
                "move_seconds": self._move_seconds,
                "door_open": self._door_open,
                "pickup": self._pickup,
                "dropoff": self._dropoff,
                "stats": self._stats.as_dict(),
            },
        ))


class Dashboard(tk.Tk):
    BG = "#1b1f24"
    PANEL = "#252b33"
    TEXT = "#e8ebef"
    MUTED = "#8b95a1"
    FLOOR = "#171b20"
    LEVEL_COLORS = {LEVEL_IDLE: "#59636e", LEVEL_ACTIVE: "#27ae60", LEVEL_WAIT: "#e6b800", LEVEL_ERROR: "#d63a3a"}
    LOG_COLORS = {
        "info": "#d5dae0", "read": "#6fb7ff", "write": "#b79cff",
        "ok": "#4cd480", "warn": "#f0c040", "error": "#ff6b6b",
    }

    def __init__(self, config: AgvConfig | None = None) -> None:
        super().__init__()
        self.title("AGV Otonom Forklift - PLC Haberleşme Paneli (Modbus TCP)")
        self.geometry("1080x860")
        self.minsize(960, 760)
        self.configure(bg=self.BG)
        self._config = config or AgvConfig()
        self._events: queue.Queue[tuple] = queue.Queue()
        self._controller = AgvController(self._events, self._config)
        self._step_labels: list[tk.Label] = []
        self._point_items: dict[str, tuple[int, int]] = {}
        self._agv_pos = WAYPOINTS["home"]
        self._route: list[tuple[float, float]] = []
        self._route_started = 0.0
        self._route_duration = 0.0
        self._current_target = "home"
        self._agv_level = LEVEL_IDLE
        self._door_requested_open = False
        self._stat_labels: dict[str, tk.Label] = {}
        self._build_style()
        self._build_layout()
        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self._controller.start()
        self.after(100, self._drain_events)
        self.after(33, self._animate)

    def _build_style(self) -> None:
        style = ttk.Style(self)
        style.theme_use("clam")
        style.configure("TButton", font=("Segoe UI", 10, "bold"), padding=(14, 8), background="#34404d", foreground=self.TEXT, borderwidth=0)
        style.map("TButton", background=[("active", "#44546a"), ("disabled", "#2a3038")], foreground=[("disabled", "#66707c")])
        style.configure("Danger.TButton", background="#8f2d2d")
        style.map("Danger.TButton", background=[("active", "#b03a3a"), ("disabled", "#2a3038")])
        style.configure("Vertical.TScrollbar", background="#34404d", troughcolor=self.PANEL, borderwidth=0)

    def _card(self, parent: tk.Widget, title: str) -> tk.Frame:
        card = tk.Frame(parent, bg=self.PANEL, padx=16, pady=12)
        tk.Label(card, text=title.upper(), bg=self.PANEL, fg=self.MUTED, font=("Segoe UI", 9, "bold")).pack(anchor="w")
        return card

    def _build_layout(self) -> None:
        header = tk.Frame(self, bg=self.BG, padx=20, pady=14)
        header.pack(fill="x")
        tk.Label(header, text="AGV Otonom Forklift", bg=self.BG, fg=self.TEXT, font=("Segoe UI", 18, "bold")).pack(side="left")
        tk.Label(header, text=f"Modbus TCP  ·  {self._config.host}:{self._config.port}", bg=self.BG, fg=self.MUTED, font=("Segoe UI", 11)).pack(side="right")

        cards = tk.Frame(self, bg=self.BG, padx=20)
        cards.pack(fill="x")
        cards.columnconfigure((0, 1, 2), weight=1, uniform="cards")

        connection = self._card(cards, "Bağlantı Durumu")
        connection.grid(row=0, column=0, sticky="nsew", padx=(0, 8))
        row = tk.Frame(connection, bg=self.PANEL)
        row.pack(anchor="w", pady=(8, 0))
        self._connection_dot = tk.Canvas(row, width=16, height=16, bg=self.PANEL, highlightthickness=0)
        self._connection_dot.pack(side="left")
        self._dot_item = self._connection_dot.create_oval(2, 2, 14, 14, fill=self.LEVEL_COLORS[LEVEL_ERROR], outline="")
        self._connection_label = tk.Label(row, text="Bağlantı Yok", bg=self.PANEL, fg=self.TEXT, font=("Segoe UI", 14, "bold"))
        self._connection_label.pack(side="left", padx=8)
        self._heartbeat_label = tk.Label(connection, text="PLC heartbeat: -", bg=self.PANEL, fg=self.MUTED, font=("Segoe UI", 10))
        self._heartbeat_label.pack(anchor="w", pady=(8, 0))
        self._fault_label = tk.Label(connection, text="Arıza simülasyonu: Kapalı", bg=self.PANEL, fg=self.MUTED, font=("Segoe UI", 10))
        self._fault_label.pack(anchor="w", pady=(2, 0))

        status = self._card(cards, "Anlık AGV Durumu")
        status.grid(row=0, column=1, sticky="nsew", padx=8)
        self._status_badge = tk.Label(
            status, text="Bağlantı Bekleniyor", bg=self.LEVEL_COLORS[LEVEL_IDLE], fg="#ffffff",
            font=("Segoe UI", 12, "bold"), padx=12, pady=8, wraplength=230,
        )
        self._status_badge.pack(anchor="w", pady=(8, 0), fill="x")

        task = self._card(cards, "Aktif Görev Bilgisi")
        task.grid(row=0, column=2, sticky="nsew", padx=(8, 0))
        self._task_label = tk.Label(task, text="Aktif görev yok", bg=self.PANEL, fg=self.TEXT, font=("Segoe UI", 13, "bold"))
        self._task_label.pack(anchor="w", pady=(8, 0))
        self._attempt_label = tk.Label(task, text="", bg=self.PANEL, fg=self.MUTED, font=("Segoe UI", 10), wraplength=260, justify="left")
        self._attempt_label.pack(anchor="w", pady=(6, 0))

        steps = tk.Frame(self, bg=self.BG, padx=20, pady=12)
        steps.pack(fill="x")
        for index, name in enumerate(PROGRESS_STEPS):
            steps.columnconfigure(index, weight=1, uniform="steps")
            label = tk.Label(steps, text=name, bg=self.PANEL, fg=self.MUTED, font=("Segoe UI", 9, "bold"), pady=7, wraplength=100)
            label.grid(row=0, column=index, sticky="nsew", padx=2)
            self._step_labels.append(label)

        middle = tk.Frame(self, bg=self.BG, padx=20)
        middle.pack(fill="x")
        self._build_map(middle)
        self._build_stats(middle)

        buttons = tk.Frame(self, bg=self.BG, padx=20, pady=12)
        buttons.pack(fill="x")
        self._reset_button = ttk.Button(buttons, text="AGV Sıfırla", command=self._controller.request_reset, state="disabled")
        self._reset_button.pack(side="left")
        self._fault_button = ttk.Button(
            buttons, text="Kapı Zaman Aşımı Simüle Et", style="Danger.TButton", command=self._on_simulate_fault,
        )
        self._fault_button.pack(side="left", padx=10)

        tk.Label(self, text="MESAJ GEÇMİŞİ", bg=self.BG, fg=self.MUTED, font=("Segoe UI", 9, "bold"), padx=20).pack(anchor="w", pady=(2, 4))
        log_frame = tk.Frame(self, bg=self.PANEL, padx=2, pady=2)
        log_frame.pack(fill="both", expand=True, padx=20, pady=(0, 20))
        self._log = tk.Text(
            log_frame, bg="#14171b", fg=self.TEXT, font=("Consolas", 10), wrap="word",
            relief="flat", state="disabled", padx=10, pady=8, insertbackground=self.TEXT,
        )
        scrollbar = ttk.Scrollbar(log_frame, command=self._log.yview)
        self._log.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side="right", fill="y")
        self._log.pack(side="left", fill="both", expand=True)
        for level, color in self.LOG_COLORS.items():
            self._log.tag_configure(level, foreground=color)
        self._log.tag_configure("stamp", foreground=self.MUTED)

    def _build_map(self, parent: tk.Widget) -> None:
        frame = tk.Frame(parent, bg=self.PANEL, padx=8, pady=8)
        frame.pack(side="left")
        canvas = tk.Canvas(frame, width=MAP_WIDTH, height=MAP_HEIGHT, bg=self.FLOOR, highlightthickness=0)
        canvas.pack()
        self._map = canvas
        canvas.create_text(110, 14, text="ALMA BÖLGESİ", fill=self.MUTED, font=("Segoe UI", 9, "bold"))
        canvas.create_text(490, 14, text="BIRAKMA BÖLGESİ", fill=self.MUTED, font=("Segoe UI", 9, "bold"))
        canvas.create_text(40, 228, text="PARK", fill=self.MUTED, font=("Segoe UI", 8, "bold"))
        canvas.create_rectangle(WALL_X - 5, 0, WALL_X + 5, DOOR_GAP[0], fill="#4a5461", outline="")
        canvas.create_rectangle(WALL_X - 5, DOOR_GAP[1], WALL_X + 5, MAP_HEIGHT, fill="#4a5461", outline="")
        self._door_item = canvas.create_rectangle(WALL_X - 4, DOOR_GAP[0], WALL_X + 4, DOOR_GAP[1], fill="#d6a21f", outline="")
        # Etiketin altına zemin renginde dikdörtgen çizilir; duvar yazının içinden geçip okunurluğu bozmasın.
        canvas.create_rectangle(WALL_X - 52, DOOR_GAP[0] - 22, WALL_X + 52, DOOR_GAP[0] - 4, fill=self.FLOOR, outline="")
        canvas.create_text(WALL_X, DOOR_GAP[0] - 13, text="OTOMATİK KAPI", fill=self.MUTED, font=("Segoe UI", 8, "bold"))
        for name, (x, y) in WAYPOINTS.items():
            if name[0] in "PD" and name[1:].isdigit():
                oval = canvas.create_oval(x - 16, y - 16, x + 16, y + 16, fill="#222932", outline="#4a5461", width=2)
                text = canvas.create_text(x, y, text=name, fill=self.TEXT, font=("Segoe UI", 10, "bold"))
                self._point_items[name] = (oval, text)
        x, y = self._agv_pos
        self._agv_body = canvas.create_rectangle(x - 14, y - 9, x + 14, y + 9, fill=self.LEVEL_COLORS[LEVEL_IDLE], outline="#ffffff", width=2)
        self._agv_fork = canvas.create_rectangle(x + 14, y - 7, x + 24, y + 7, fill="#cfd6dd", outline="")

    def _build_stats(self, parent: tk.Widget) -> None:
        card = self._card(parent, "Görev İstatistikleri")
        card.pack(side="left", fill="both", expand=True, padx=(10, 0))
        rows = [
            ("completed", "Tamamlanan görev"),
            ("failed", "Hatalı biten görev"),
            ("door_timeouts", "Kapı zaman aşımı"),
            ("average", "Ortalama görev süresi"),
            ("last", "Son görev süresi"),
        ]
        for key, caption in rows:
            line = tk.Frame(card, bg=self.PANEL)
            line.pack(fill="x", pady=(8, 0))
            tk.Label(line, text=caption, bg=self.PANEL, fg=self.MUTED, font=("Segoe UI", 10)).pack(side="left")
            value = tk.Label(line, text="0" if key in ("completed", "failed", "door_timeouts") else "-",
                             bg=self.PANEL, fg=self.TEXT, font=("Segoe UI", 12, "bold"))
            value.pack(side="right")
            self._stat_labels[key] = value
        if self._config.log_dir is not None:
            tk.Label(card, text=f"CSV kaydı: {self._config.log_dir.name}/", bg=self.PANEL, fg=self.MUTED,
                     font=("Segoe UI", 9)).pack(anchor="w", pady=(14, 0))

    def _on_simulate_fault(self) -> None:
        threading.Thread(target=self._controller.enable_door_fault_simulation, daemon=True).start()

    def _on_close(self) -> None:
        self._controller.stop()
        self.destroy()

    def _drain_events(self) -> None:
        """Arka plan iş parçacıklarından gelen olaylar yalnızca burada, arayüz iş parçacığında işlenir (Tkinter iş parçacığı güvenli değildir)."""
        for _ in range(300):
            try:
                event = self._events.get_nowait()
            except queue.Empty:
                break
            if event[0] == "log":
                self._append_log(*event[1:])
            else:
                self._apply_state(event[1])
        self.after(100, self._drain_events)

    def _append_log(self, stamp: str, level: str, message: str) -> None:
        self._log.configure(state="normal")
        self._log.insert("end", f"[{stamp}] ", "stamp")
        self._log.insert("end", message + "\n", level)
        if int(self._log.index("end-1c").split(".")[0]) > 3000:
            self._log.delete("1.0", "500.0")
        self._log.configure(state="disabled")
        self._log.see("end")

    def _apply_state(self, state: dict) -> None:
        connected = state["connected"]
        self._connection_dot.itemconfigure(self._dot_item, fill=self.LEVEL_COLORS[LEVEL_ACTIVE if connected else LEVEL_ERROR])
        self._connection_label.configure(text="Bağlı" if connected else "Bağlantı Yok")
        if connected:
            alive = state["plc_alive"]
            self._heartbeat_label.configure(
                text="PLC heartbeat: Canlı" if alive else "PLC heartbeat: KAYIP",
                fg="#4cd480" if alive else "#ff6b6b",
            )
        else:
            self._heartbeat_label.configure(text="PLC heartbeat: -", fg=self.MUTED)
        self._fault_label.configure(
            text="Arıza simülasyonu: AKTİF (HR[5]=1)" if state["fault_active"] else "Arıza simülasyonu: Kapalı",
            fg="#f0c040" if state["fault_active"] else self.MUTED,
        )
        level = state["level"] if connected else LEVEL_IDLE
        self._agv_level = level
        self._status_badge.configure(text=state["status_text"], bg=self.LEVEL_COLORS[level])
        self._task_label.configure(text=state["task_text"])
        self._attempt_label.configure(text=state["attempt_text"])
        self._reset_button.configure(state="normal" if state["can_reset"] else "disabled")
        self._fault_button.configure(state="normal" if connected and not state["fault_active"] else "disabled")
        self._highlight_step(state["step"], state["level"])
        self._apply_stats(state["stats"])
        self._update_map(state)

    def _apply_stats(self, stats: dict) -> None:
        self._stat_labels["completed"].configure(text=str(stats["completed"]))
        self._stat_labels["failed"].configure(text=str(stats["failed"]))
        self._stat_labels["door_timeouts"].configure(text=str(stats["door_timeouts"]))
        average, last = stats["average_s"], stats["last_s"]
        self._stat_labels["average"].configure(text="-" if average is None else f"{average:.1f} sn")
        self._stat_labels["last"].configure(text="-" if last is None else f"{last:.1f} sn")

    def _highlight_step(self, step: int, level: str) -> None:
        for index, label in enumerate(self._step_labels):
            if index < step:
                label.configure(bg="#1f4d36", fg="#b9efd0")
            elif index == step:
                label.configure(bg=self.LEVEL_COLORS[level], fg="#ffffff")
            else:
                label.configure(bg=self.PANEL, fg=self.MUTED)

    # --- map ---------------------------------------------------------------------------------------

    def _update_map(self, state: dict) -> None:
        active = {f"P{state['pickup']}" if state["pickup"] else None, f"D{state['dropoff']}" if state["dropoff"] else None}
        for name, (oval, text) in self._point_items.items():
            highlighted = name in active
            self._map.itemconfigure(oval, fill="#1d3b5c" if highlighted else "#222932",
                                    outline="#4da3ff" if highlighted else "#4a5461", width=3 if highlighted else 2)
        self._map.itemconfigure(self._agv_body, fill=self.LEVEL_COLORS[self._agv_level])
        self._door_requested_open = state["door_open"]
        if state["target"] != self._current_target:
            self._current_target = state["target"]
            self._start_route(WAYPOINTS[state["target"]], state["move_seconds"])

    def _start_route(self, destination: tuple[float, float], seconds: float) -> None:
        """Rota hesabı: AGV duvarın bir tarafından diğerine yalnızca otomatik kapıdan (kapı önü -> kapı arkası) geçer."""
        start = self._agv_pos
        points = [start]
        if start[0] < WALL_X < destination[0]:
            points += [WAYPOINTS["door_front"], WAYPOINTS["door_back"]]
        elif destination[0] < WALL_X < start[0]:
            points += [WAYPOINTS["door_back"], WAYPOINTS["door_front"]]
        points.append(destination)
        self._route = points
        self._route_started = time.monotonic()
        self._route_duration = max(seconds, 0.05)

    def _animate(self) -> None:
        if self._route:
            progress = min(1.0, (time.monotonic() - self._route_started) / self._route_duration)
            self._agv_pos = self._point_along(self._route, progress)
            if progress >= 1.0:
                self._route = []
            self._draw_agv()
        # Kapı, izin verildiyse veya AGV kapı bölgesindeyken açık gösterilir.
        doorway_busy = abs(self._agv_pos[0] - WALL_X) < 40
        door_open = self._door_requested_open or doorway_busy
        self._map.itemconfigure(self._door_item, fill=self.FLOOR if door_open else "#d6a21f")
        self.after(33, self._animate)

    @staticmethod
    def _point_along(points: list[tuple[float, float]], progress: float) -> tuple[float, float]:
        lengths = [((bx - ax) ** 2 + (by - ay) ** 2) ** 0.5 for (ax, ay), (bx, by) in zip(points, points[1:])]
        # İlerlemeyi toplam yol uzunluğuna göre parçalara dağıt; uzunluğu 0 olan parçalar
        # (ör. AGV zaten kapı önündeyse) atlanır, yoksa hareket o noktada takılır.
        remaining = progress * sum(lengths)
        for (ax, ay), (bx, by), length in zip(points, points[1:], lengths):
            if length == 0:
                continue
            if remaining <= length:
                ratio = remaining / length
                return ax + (bx - ax) * ratio, ay + (by - ay) * ratio
            remaining -= length
        return points[-1]

    def _draw_agv(self) -> None:
        x, y = self._agv_pos
        self._map.coords(self._agv_body, x - 14, y - 9, x + 14, y + 9)
        self._map.coords(self._agv_fork, x + 14, y - 7, x + 24, y + 7)


def parse_args(argv: list[str] | None = None) -> AgvConfig:
    parser = argparse.ArgumentParser(description="AGV simülasyonu (Modbus TCP istemci + Tkinter paneli)")
    parser.add_argument("--host", default="127.0.0.1", help="PLC adresi (varsayılan: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=5020, help="PLC Modbus TCP portu (varsayılan: 5020)")
    parser.add_argument("--phase-min", type=float, help="Hareket/yükleme fazı en kısa süre, sn (varsayılan: 2)")
    parser.add_argument("--phase-max", type=float, help="Hareket/yükleme fazı en uzun süre, sn (varsayılan: 3)")
    parser.add_argument("--door-timeout", type=float, help="Kapı izni bekleme süresi, sn (varsayılan: 10)")
    parser.add_argument("--max-attempts", type=int, default=3, help="Kapı izni deneme sayısı (varsayılan: 3)")
    parser.add_argument("--heartbeat-timeout", type=float, default=5.0, help="PLC heartbeat watchdog süresi, sn (varsayılan: 5)")
    parser.add_argument("--log-dir", type=Path, help="CSV kayıt klasörü (varsayılan: ./logs)")
    parser.add_argument("--no-csv", action="store_true", help="CSV kaydını kapat")
    parser.add_argument("--fast", action="store_true", help="Hızlı demo: fazlar 0.5-1 sn, kapı zaman aşımı 4 sn")
    args = parser.parse_args(argv)

    # --fast yalnızca ilgili değer ayrıca verilmediyse varsayılanı hızlandırır; açıkça verilen değer önceliklidir.
    phase_min = args.phase_min if args.phase_min is not None else (0.5 if args.fast else 2.0)
    phase_max = args.phase_max if args.phase_max is not None else (1.0 if args.fast else 3.0)
    door_timeout = args.door_timeout if args.door_timeout is not None else (4.0 if args.fast else 10.0)
    if not 0 <= phase_min <= phase_max:
        parser.error("--phase-min, --phase-max değerinden büyük olamaz ve negatif olamaz.")
    if door_timeout <= 0:
        parser.error("--door-timeout sıfırdan büyük olmalıdır.")
    if args.max_attempts < 1:
        parser.error("--max-attempts en az 1 olmalıdır.")
    if not 1 <= args.port <= 65535:
        parser.error("--port 1-65535 aralığında olmalıdır.")
    defaults = AgvConfig()
    log_dir = None if args.no_csv else (args.log_dir or defaults.log_dir)
    return AgvConfig(
        host=args.host,
        port=args.port,
        phase_range=(phase_min, phase_max),
        door_timeout=door_timeout,
        max_attempts=args.max_attempts,
        heartbeat_timeout=args.heartbeat_timeout,
        log_dir=log_dir,
    )


def main(argv: list[str] | None = None) -> None:
    Dashboard(parse_args(argv)).mainloop()


if __name__ == "__main__":
    main()
