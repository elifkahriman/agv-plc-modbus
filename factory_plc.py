"""Fabrika PLC simülasyonu: AGV için görev ve kapı arayüzünü Modbus TCP ile sunar.

Register bankasını Modbus sunucusu tutar. Ayrı bir tarama (scan) döngüsü, gerçek bir PLC programı gibi
bankayı loopback istemciyle okur, anlık görüntüyü saf `PlcLogic` sınıfına verir ve dönen yazmaları uygular.
Karar mantığı ağdan bağımsız olduğu için deterministik ve birim test edilebilir.
"""

import argparse
import logging
import random
import sys
import threading
import time
from dataclasses import dataclass

from pymodbus.client import ModbusTcpClient
from pymodbus.exceptions import ModbusException
from pymodbus.server import StartTcpServer
from pymodbus.simulator import DataType, SimData, SimDevice

REGISTER_COUNT = 16
SCAN_PERIOD_S = 0.1
HEARTBEAT_PERIOD_S = 1.0

# Holding register haritası (README bölüm 2 ile aynı).
# HR[6]-HR[8], ödevdeki haritaya eklenen yardımcı registerlardır.
HR_COMMAND = 0
HR_PICKUP = 1
HR_DROPOFF = 2
HR_STATUS = 3
HR_DOOR_PERMISSION = 4
HR_FAULT_FLAG = 5
HR_DOOR_REQUEST_ID = 6  # AGV her kapı isteğinde deneme numarasını (1-3) yazar; PLC yeni isteği bundan ayırt eder
HR_AGV_HEARTBEAT = 7  # AGV'nin her saniye artan sayacı (AGV yaşıyor mu?)
HR_PLC_HEARTBEAT = 8  # PLC'nin her saniye artan sayacı (PLC programı yaşıyor mu?)
SNAPSHOT_SIZE = HR_PLC_HEARTBEAT + 1  # her tarama turunda HR[0]-HR[8] tek okumayla alınır

STATUS_IDLE = 0
STATUS_AT_DOOR = 3
STATUS_DONE = 6
STATUS_ERROR = 99

STATUS_NAMES = {
    0: "Beklemede",
    1: "Alma Noktasına Gidiyor",
    2: "Yük Alınıyor",
    3: "Otomatik Kapıda - İzin Bekliyor",
    4: "Bırakma Noktasına Gidiyor",
    5: "Yük Bırakılıyor",
    6: "Görev Tamamlandı",
    99: "HATA / İletişim Zaman Aşımı",
}

log = logging.getLogger("PLC")


@dataclass(frozen=True)
class PlcConfig:
    """Komut satırından ayarlanabilen PLC parametreleri (varsayılanlar ödevdeki değerlerdir)."""

    host: str = "127.0.0.1"
    port: int = 5020
    door_delay_range: tuple[float, float] = (3.0, 8.0)
    drop_probability: float = 0.20
    new_task_delay: float = 2.0
    heartbeat_timeout: float = 5.0
    freeze_after: float | None = None


Write = tuple[int, int]  # (register adresi, yazılacak değer)


class PlcLogic:
    """Saf PLC programı: (register görüntüsü, zaman) -> yazılacak register listesi. Hiçbir G/Ç yapmaz."""

    def __init__(self, config: PlcConfig, rng: random.Random | None = None) -> None:
        self._config = config
        self._rng = rng or random.Random()
        self._previous_status = STATUS_IDLE
        self._assign_at: float | None = None
        self._grant_at: float | None = None
        self._last_request_id = 0
        self._error_logged = False
        self._agv_heartbeat = 0
        self._agv_heartbeat_changed_at = 0.0
        self.agv_alive = True
        self._plc_heartbeat = 0
        self._next_heartbeat_at = 0.0

    def step(self, regs: list[int], now: float) -> list[Write]:
        writes: list[Write] = []
        # Heartbeat her turda işlenir: PLC sayacı artar, AGV sayacı izlenir.
        writes += self._heartbeat(regs[HR_AGV_HEARTBEAT], now)
        status = regs[HR_STATUS]
        cleared = False

        # Durum geçişlerini logla. Hata (99) -> beklemede (0) geçişi, operatörün AGV'yi
        # sıfırladığı anlamına gelir; bu durumda yarım kalan görev iptal edilir.
        if status != self._previous_status:
            log.info("AGV durumu: %s (HR[3]=%d)", STATUS_NAMES.get(status, "Bilinmiyor"), status)
            if self._previous_status == STATUS_ERROR and status == STATUS_IDLE:
                writes += self._clear_task("AGV sıfırlandı, görev iptal edildi")
                cleared = True
            self._previous_status = status
            self._error_logged = False

        # İstek numarası 0'a dönünce (görev bitti/iptal) sonraki görevin 1. denemesi yeni istek sayılabilir.
        if regs[HR_DOOR_REQUEST_ID] == 0:
            self._last_request_id = 0

        # Duruma göre dallanma:
        #  - Tamamlandı: görev ve kapı registerlarını temizle (AGV bunu görünce HR[3]=0 yazar)
        #  - Boşta ve görev yok: gecikmeden sonra yeni görev ata (`cleared`: aynı turda iptal edilen
        #    görevin yerine hemen yenisi atanmasın)
        #  - Kapıda: izin isteğini işle
        #  - Diğer: AGV kapıdan çıktıysa kapıyı kapat
        if status == STATUS_DONE and regs[HR_COMMAND] != 0:
            writes += self._clear_task("Görev tamamlandı bildirimi alındı, görev ve kapı registerları sıfırlandı")
        elif status == STATUS_IDLE and regs[HR_COMMAND] == 0 and not cleared:
            writes += self._maybe_assign_task(now)
        elif status == STATUS_AT_DOOR:
            writes += self._handle_door(regs, now)
        else:
            self._grant_at = None
            if regs[HR_DOOR_PERMISSION] == 1:
                writes.append((HR_DOOR_PERMISSION, 0))
                log.info("Kapı kapandı, HR[4] = 0 yazıldı.")

        if status == STATUS_ERROR and not self._error_logged:
            log.warning("AGV hata durumunda; operatör sıfırlaması bekleniyor.")
            self._error_logged = True
        return writes

    def _heartbeat(self, agv_counter: int, now: float) -> list[Write]:
        # 0 = AGV henüz heartbeat yazmadı, izleme başlamaz. Sayaç değişiyorsa AGV yaşıyor;
        # `heartbeat_timeout` boyunca değişmezse watchdog devreye girer.
        if agv_counter != 0:
            if agv_counter != self._agv_heartbeat:
                self._agv_heartbeat = agv_counter
                self._agv_heartbeat_changed_at = now
                if not self.agv_alive:
                    self.agv_alive = True
                    log.info("AGV heartbeat yeniden alındı; iletişim düzeldi.")
            elif self.agv_alive and now - self._agv_heartbeat_changed_at > self._config.heartbeat_timeout:
                self.agv_alive = False
                log.warning(
                    "WATCHDOG: AGV heartbeat'i %.0f sn'dir değişmiyor; AGV iletişimi koptu, kapı izni verilmeyecek.",
                    self._config.heartbeat_timeout,
                )
        # PLC kendi sayacını saniyede bir artırır; AGV bunu izleyerek PLC programının yaşadığını anlar.
        # Sayaç 1..65535 arasında döner (0, "hiç yazılmadı" anlamına gelir).
        if now < self._next_heartbeat_at:
            return []
        self._next_heartbeat_at = now + HEARTBEAT_PERIOD_S
        self._plc_heartbeat = self._plc_heartbeat % 65535 + 1
        return [(HR_PLC_HEARTBEAT, self._plc_heartbeat)]

    def _maybe_assign_task(self, now: float) -> list[Write]:
        # Boşta kalınca hemen değil, `new_task_delay` kadar sonra atanır (arayüzde "Beklemede" görülsün).
        if self._assign_at is None:
            self._assign_at = now + self._config.new_task_delay
            return []
        if now < self._assign_at:
            return []
        pickup = self._rng.randint(1, 3)
        dropoff = self._rng.randint(1, 3)
        self._assign_at = None
        log.info("Yeni görev atandı: Alış P%d -> Bırakış D%d (HR[0]=1, HR[1]=%d, HR[2]=%d)",
                 pickup, dropoff, pickup, dropoff)
        # Sıra önemli: önce alma/bırakma noktası, en son tetikleyici HR[0]. AGV tetikleyiciyi görünce noktalar hazırdır.
        return [(HR_PICKUP, pickup), (HR_DROPOFF, dropoff), (HR_COMMAND, 1)]

    def _handle_door(self, regs: list[int], now: float) -> list[Write]:
        # Her deneme farklı bir HR[6] değeri yazar; yalnızca değişen numara yeni istek sayılır,
        # böylece aynı istek iki kez işlenmez.
        request_id = regs[HR_DOOR_REQUEST_ID]
        if request_id and request_id != self._last_request_id:
            self._last_request_id = request_id
            self._register_door_request(request_id, regs[HR_FAULT_FLAG], now)

        if self._grant_at is None or now < self._grant_at:
            return []
        self._grant_at = None
        # İzin vaktinde son kontroller: arıza bayrağı (test) ve AGV watchdog'u (güvenlik).
        # Biri varsa izin yazılmaz; AGV zaman aşımına uğrar ve isteği yeniden dener.
        if regs[HR_FAULT_FLAG] == 1:
            log.warning("Arıza simülasyonu aktif (HR[5]=1): kapı izni verilmedi, yanıt kesildi.")
            return []
        if not self.agv_alive:
            log.warning("AGV heartbeat'i kayıp: güvenlik için kapı izni verilmedi.")
            return []
        log.info("Kapı izni verildi: HR[4] = 1")
        return [(HR_DOOR_PERMISSION, 1)]

    def _register_door_request(self, request_id: int, fault_flag: int, now: float) -> None:
        log.info("Kapı izin isteği alındı (deneme %d).", request_id)
        # Yanıtsızlık simülasyonu: HR[5]=1 ise her zaman, değilse rastgele olasılıkla bu istek cevapsız kalır.
        if fault_flag == 1:
            self._grant_at = None
            log.warning("HR[5]=1: bu istek yanıtsız bırakılacak (iletişim kopukluğu simülasyonu).")
            return
        if self._rng.random() < self._config.drop_probability:
            self._grant_at = None
            log.warning("Rastgele iletişim kopukluğu: bu istek yanıtsız bırakılacak.")
            return
        # Normal durum: 3-8 sn (varsayılan) rastgele bekleyip izin ver.
        delay = self._rng.uniform(*self._config.door_delay_range)
        self._grant_at = now + delay
        log.info("Kapı açılması için %.1f sn beklenecek.", delay)

    def _clear_task(self, reason: str) -> list[Write]:
        # Görev ve kapı registerlarını sıfırlar. HR[3] (AGV durumu) AGV'ye aittir, burada dokunulmaz.
        self._grant_at = None
        self._assign_at = None
        self._last_request_id = 0
        log.info("%s.", reason)
        return [(address, 0) for address in (HR_COMMAND, HR_PICKUP, HR_DROPOFF, HR_DOOR_PERMISSION, HR_DOOR_REQUEST_ID)]


class PlcProgram(threading.Thread):
    """Tarama döngüsü: PlcLogic etrafındaki Modbus okuma/yazma işlerini yürütür."""

    def __init__(self, config: PlcConfig, rng: random.Random | None = None) -> None:
        super().__init__(name="plc-scan", daemon=True)
        self._config = config
        self._logic = PlcLogic(config, rng)
        self._client = ModbusTcpClient(config.host, port=config.port, timeout=2)
        self._stop_event = threading.Event()

    def stop(self) -> None:
        self._stop_event.set()

    def run(self) -> None:
        # Sunucu portu açana kadar bağlanmayı dene.
        while not self._client.connect():
            if self._stop_event.wait(0.2):
                return
        log.info("Tarama döngüsü başladı (periyot %.0f ms).", SCAN_PERIOD_S * 1000)
        started = time.monotonic()
        frozen_logged = False
        while not self._stop_event.wait(SCAN_PERIOD_S):
            now = time.monotonic()
            # Test amaçlı: --freeze-after dolunca tarama durur ama sunucu açık kalır;
            # AGV tarafındaki watchdog bu durumu yakalamalıdır.
            if self._config.freeze_after is not None and now - started >= self._config.freeze_after:
                if not frozen_logged:
                    log.warning("TEST: Tarama döngüsü donduruldu (sunucu açık, PLC programı yanıt vermiyor).")
                    frozen_logged = True
                continue
            try:
                for address, value in self._scan(now):
                    self._write(address, value)
            except (ModbusException, OSError) as exc:
                log.error("Register erişim hatası: %s", exc)
        self._client.close()

    def _scan(self, now: float) -> list[Write]:
        # FC03: ilgili tüm registerlar tek istekle okunur.
        response = self._client.read_holding_registers(0, count=SNAPSHOT_SIZE)
        if response.isError():
            raise ModbusException(str(response))
        return self._logic.step(list(response.registers), now)

    def _write(self, address: int, value: int) -> None:
        response = self._client.write_register(address, value)
        if response.isError():
            raise ModbusException(str(response))


def build_device() -> SimDevice:
    return SimDevice(
        id=1,
        simdata=[SimData(address=0, count=REGISTER_COUNT, values=0, datatype=DataType.REGISTERS)],
    )


def parse_args(argv: list[str] | None = None) -> tuple[PlcConfig, int | None]:
    parser = argparse.ArgumentParser(description="Fabrika PLC simülasyonu (Modbus TCP sunucu)")
    parser.add_argument("--host", default="127.0.0.1", help="Dinlenecek adres (varsayılan: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=5020, help="Modbus TCP portu (varsayılan: 5020)")
    parser.add_argument("--door-min", type=float, help="Kapı izni için en kısa bekleme, sn (varsayılan: 3)")
    parser.add_argument("--door-max", type=float, help="Kapı izni için en uzun bekleme, sn (varsayılan: 8)")
    parser.add_argument("--drop-prob", type=float, default=0.20, help="Rastgele yanıtsızlık olasılığı 0-1 (varsayılan: 0.20)")
    parser.add_argument("--task-delay", type=float, help="Boşta kalınca yeni görev atama gecikmesi, sn (varsayılan: 2)")
    parser.add_argument("--heartbeat-timeout", type=float, default=5.0, help="AGV heartbeat watchdog süresi, sn (varsayılan: 5)")
    parser.add_argument("--freeze-after", type=float, help="TEST: N sn sonra PLC programını dondurur (watchdog denemesi için)")
    parser.add_argument("--seed", type=int, help="Rastgelelik tohumu (tekrarlanabilir demo için)")
    parser.add_argument("--fast", action="store_true", help="Hızlı demo: kapı gecikmesi 1-2.5 sn, görev gecikmesi 0.5 sn")
    args = parser.parse_args(argv)

    # --fast yalnızca ilgili değer ayrıca verilmediyse varsayılanı hızlandırır; açıkça verilen değer önceliklidir.
    door_min = args.door_min if args.door_min is not None else (1.0 if args.fast else 3.0)
    door_max = args.door_max if args.door_max is not None else (2.5 if args.fast else 8.0)
    task_delay = args.task_delay if args.task_delay is not None else (0.5 if args.fast else 2.0)
    if not 0 <= door_min <= door_max:
        parser.error("--door-min, --door-max değerinden büyük olamaz ve negatif olamaz.")
    if not 0.0 <= args.drop_prob <= 1.0:
        parser.error("--drop-prob 0 ile 1 arasında olmalıdır.")
    if not 1 <= args.port <= 65535:
        parser.error("--port 1-65535 aralığında olmalıdır.")
    config = PlcConfig(
        host=args.host,
        port=args.port,
        door_delay_range=(door_min, door_max),
        drop_probability=args.drop_prob,
        new_task_delay=task_delay,
        heartbeat_timeout=args.heartbeat_timeout,
        freeze_after=args.freeze_after,
    )
    return config, args.seed


def configure_logging() -> None:
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s.%(msecs)03d [%(name)s] %(message)s",
        datefmt="%H:%M:%S",
    )
    logging.getLogger("pymodbus").setLevel(logging.WARNING)


def main(argv: list[str] | None = None) -> None:
    config, seed = parse_args(argv)
    configure_logging()
    program = PlcProgram(config, random.Random(seed))
    # Tarama programı, sunucunun portu açabilmesi için kısa bir gecikmeyle başlar.
    threading.Timer(0.5, program.start).start()
    log.info("Fabrika PLC (Modbus TCP sunucu) başlatılıyor: %s:%d", config.host, config.port)
    log.info("Kapı gecikmesi %.1f-%.1f sn, rastgele yanıtsızlık olasılığı %.0f%%.",
             *config.door_delay_range, config.drop_probability * 100)
    try:
        StartTcpServer(context=build_device(), address=(config.host, config.port))
    except KeyboardInterrupt:
        pass
    finally:
        program.stop()
        log.info("PLC kapatıldı.")


if __name__ == "__main__":
    sys.exit(main())
