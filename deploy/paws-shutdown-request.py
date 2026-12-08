import re
import subprocess
import time
from pathlib import Path

def request_high():
    state = subprocess.check_output(['/usr/bin/pinctrl', 'get', '6'], text=True, timeout=2)
    match = re.search(r'^\s*6:\s+ip\b[^|]*\|\s*(hi|lo)\b', state)
    if not match:
        raise RuntimeError('GPIO6 is not a readable input')
    return match[1] == 'hi'

previous = False
print('Watching STM32 shutdown request on GPIO6', flush=True)
while True:
    current = request_high()
    if previous and current:
        boot_id = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        print('STM32 GPIO6 request confirmed; initiating orderly poweroff', flush=True)
        with open('/var/lib/paws-shutdown/last-request', 'w') as record:
            record.write(boot_id + '\n')
            record.flush()
            import os
            os.fsync(record.fileno())
        subprocess.run(['/usr/bin/systemctl', '--no-block', 'poweroff'], check=True)
        break
    previous = current
    time.sleep(.25)
