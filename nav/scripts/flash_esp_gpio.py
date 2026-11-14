#!/usr/bin/env python3
"""Pi 5: program classic ESP32 over UART0, controlling BOOT/EN as low or high-Z.

Run with sudo. No nonzero motor commands are sent. A failed upload leaves the
dashboard stopped; a successful upload resets the ESP and starts the service Off.
"""
import argparse
from pathlib import Path
import shutil
import subprocess
import sys
import time

EN = 17  # Pi physical 11 -> ESP EN, through 1k resistor
BOOT = 27  # Pi physical 13 -> ESP GPIO0, through 1k resistor
PYTHON = '/home/sdp/paws-venv/bin/python'
SERVICE = 'paws-rover.service'


def run(*args):
    subprocess.run(list(args), check=True)


def low(pin):
    run('pinctrl', 'set', str(pin), 'op', 'dl')


def release(pin):
    # Do not actively drive an ESP32 control line high.
    run('pinctrl', 'set', str(pin), 'ip', 'pn')


def enter_bootloader():
    low(BOOT)
    low(EN)
    time.sleep(.15)
    release(EN)
    time.sleep(.3)
    release(BOOT)
    time.sleep(.1)


def reset_application():
    release(BOOT)
    low(EN)
    time.sleep(.15)
    release(EN)
    time.sleep(.5)


def program(image_dir=None, probe=False):
    if not shutil.which('pinctrl'):
        raise RuntimeError('pinctrl is required; run this script on the Pi')
    images = []
    if not probe:
        if image_dir is None:
            raise ValueError('--image-dir is required for flashing')
        root = Path(image_dir).resolve()
        for offset, name in [(0x1000, 'paws_rover_firmware.ino.bootloader.bin'),
                             (0x8000, 'paws_rover_firmware.ino.partitions.bin'),
                             (0x10000, 'paws_rover_firmware.ino.bin')]:
            path = root / name
            if not path.is_file() or path.stat().st_size == 0:
                raise ValueError(f'Missing/empty image: {path}')
            if offset in (0x1000, 0x10000) and path.read_bytes()[0] != 0xE9:
                raise ValueError(f'Invalid ESP image: {path}')
            images.extend([hex(offset), str(path)])
    run('systemctl', 'stop', SERVICE)
    success = False
    try:
        enter_bootloader()
        base = [PYTHON, '-m', 'esptool', '--chip', 'esp32', '--port',
                '/dev/ttyAMA0', '--baud', '115200', '--before', 'no_reset',
                '--after', 'no_reset']
        if probe:
            run(*base, 'flash_id')
        else:
            run(*base, 'write_flash', '--flash_mode', 'dio', '--flash_freq',
                '40m', '--flash_size', '4MB', *images)
        reset_application()
        success = True
    finally:
        release(BOOT)
        release(EN)
    if success:
        run('systemctl', 'start', SERVICE)
        print('ESP reset; dashboard started in Off mode. Verify fresh telemetry.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--image-dir', type=Path)
    parser.add_argument('--probe', action='store_true', help='Test automatic entry and flash ID only')
    args = parser.parse_args()
    try:
        program(args.image_dir, args.probe)
    except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as error:
        print(f'Upload failed: {error}. Dashboard remains stopped.', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
