"""Shared serial connection to the ESP32 hub.

Both gps_feed.py (reads GPS/IMU lines) and motor_driver.py (writes
throttle/steering commands) need to talk to the *same* physical serial
port -- the ESP32 is wired up as the hub for everything (GPS, IMU, ESC,
steering servo), connected to the Pi over one USB cable. This module
owns that one connection so the two callers don't fight over it: a
background thread continuously reads and parses incoming lines into
shared state, while sends go straight out whenever a caller wants.

See esp32_firmware/PROTOCOL.md for the exact line formats this parses
and writes -- this file and the .ino firmware must agree on that
protocol; if you change one, change the other.
"""

import threading
import time

import serial

# Not yet confirmed against the real hardware -- run `ls /dev/tty*` on
# the Pi before and after plugging in the ESP32 to see which one
# appears (commonly /dev/ttyUSB0 for the DevKitV1's CP2102/CH340 chip).
DEFAULT_PORT = "/dev/ttyUSB0"
BAUD_RATE = 115200  # our choice -- must match PI_LINK_BAUD in the .ino firmware

_link = None
_link_lock = threading.Lock()


class Esp32Link:
    def __init__(self, port=DEFAULT_PORT, baud=BAUD_RATE):
        try:
            self._ser = serial.Serial(port, baudrate=baud, timeout=1.0)
        except serial.SerialException as e:
            raise RuntimeError(
                f"Could not open {port} to reach the ESP32 ({e}). "
                f"Check the USB cable is connected, and confirm the port name with "
                f"`ls /dev/tty*` before/after plugging it in -- it may not be {port} "
                f"on this Pi (pass a different port to get_link() if so)."
            ) from e
        self._state_lock = threading.Lock()
        self._latest_gps = None  # (lat, lon) or None until a fix arrives
        self._latest_imu = None  # (ax, ay, az, gx, gy, gz) or None
        self._running = True
        self._reader_thread = threading.Thread(target=self._read_loop, daemon=True)
        self._reader_thread.start()

    def _read_loop(self):
        while self._running:
            try:
                raw = self._ser.readline()
                if not raw:
                    continue
                line = raw.decode("ascii", errors="replace").strip()
                self._handle_line(line)
            except Exception as e:
                print(f"[esp32_link] read error: {e}")
                time.sleep(0.1)

    def _handle_line(self, line):
        if line.startswith("GPS,"):
            parts = line.split(",")
            if len(parts) == 3:
                try:
                    lat, lon = float(parts[1]), float(parts[2])
                    with self._state_lock:
                        self._latest_gps = (lat, lon)
                except ValueError:
                    pass
        elif line.startswith("IMU,"):
            parts = line.split(",")
            if len(parts) == 7:
                try:
                    values = tuple(float(p) for p in parts[1:])
                    with self._state_lock:
                        self._latest_imu = values
                except ValueError:
                    pass
        elif line.startswith("WARN,"):
            print(f"[ESP32] {line[5:]}")
        # Unrecognized lines are ignored, not errors -- keeps the
        # protocol easy to extend later (see PROTOCOL.md).

    def latest_gps(self):
        """Return the most recent (lat, lon), or None if no fix has
        arrived yet."""
        with self._state_lock:
            return self._latest_gps

    def latest_imu(self):
        """Return the most recent (ax, ay, az, gx, gy, gz), or None if
        no IMU reading has arrived yet (including if the IMU isn't
        connected -- the firmware just never sends IMU lines then)."""
        with self._state_lock:
            return self._latest_imu

    def send_command(self, throttle, steering_deg):
        """Send one CMD line -- see PROTOCOL.md. Must be called
        continuously (not just once) to keep driving: the firmware
        stops the motors if it doesn't hear a CMD line for 1 second.
        """
        line = f"CMD,{throttle:.3f},{steering_deg:.2f}\n"
        self._ser.write(line.encode("ascii"))

    def close(self):
        self._running = False
        self._ser.close()


def get_link(port=DEFAULT_PORT, baud=BAUD_RATE):
    """Return the shared Esp32Link, creating it on first call. Both
    gps_feed.py and motor_driver.py call this and get the same
    connection back.
    """
    global _link
    with _link_lock:
        if _link is None:
            _link = Esp32Link(port=port, baud=baud)
        return _link


if __name__ == "__main__":
    print(f"Connecting to ESP32 on {DEFAULT_PORT} @ {BAUD_RATE} baud...")
    link = get_link()
    print("Listening for GPS/IMU lines (Ctrl+C to stop)...")
    try:
        while True:
            print(f"gps={link.latest_gps()}  imu={link.latest_imu()}")
            time.sleep(1.0)
    except KeyboardInterrupt:
        link.close()
