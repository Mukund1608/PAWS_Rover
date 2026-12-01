"""Read battery telemetry from the STM32 power-management UART."""
import threading
import time


def parse_telemetry(line):
    parts = line.split(b',')
    if len(parts) != 11 or parts[0] != b'T':
        return None
    try:
        a, b, c, pack, current, power, good, request, confirm, low = map(int, parts[1:])
    except ValueError:
        return None
    if any(flag not in (0, 1) for flag in (good, request, confirm, low)):
        return None
    return dict(cell_mv=[a, b, c], pack_mv=pack, current_ma=current, power_mw=power,
                power_good=bool(good), low_battery=bool(low))


class BatteryTelemetry:
    def __init__(self, device='/dev/ttyAMA2'):
        self.device = device
        self.latest = None
        self.port = None
        self.write_lock = threading.Lock()
        self.stopped = threading.Event()
        self.thread = threading.Thread(target=self.read, daemon=True)
        self.thread.start()

    def read(self):
        while not self.stopped.is_set():
            try:
                import serial
                with serial.Serial(self.device, 115200, timeout=.5, write_timeout=.5, exclusive=True) as port:
                    with self.write_lock:
                        self.port = port
                    while not self.stopped.is_set():
                        line = port.read_until(size=128)
                        if line.endswith(b'\n'):
                            sample = parse_telemetry(line.strip())
                            if sample is not None:
                                self.latest = (time.monotonic(), sample)
            except (ImportError, OSError):
                with self.write_lock:
                    self.port = None
                    self.latest = None
                self.stopped.wait(2)

    def request_shutdown(self):
        with self.write_lock:
            if self.port is None or not self.snapshot():
                raise ValueError("Power board telemetry unavailable")
            try:
                if self.port.write(b"S") != 1:
                    raise OSError("Incomplete write")
            except OSError as error:
                raise ValueError("Could not send shutdown request to power board") from error

    def snapshot(self):
        latest = self.latest
        if latest and time.monotonic() - latest[0] < 3:
            return latest[1]
        return None

    def close(self):
        self.stopped.set()
        self.thread.join(timeout=1)
