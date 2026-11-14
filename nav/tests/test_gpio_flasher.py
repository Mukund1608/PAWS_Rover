import subprocess
import sys
from pathlib import Path
from unittest.mock import patch
import pytest
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import flash_esp_gpio as flasher


def test_probe_stops_service_enters_boot_resets_then_restarts():
    calls = []
    with patch.object(flasher.shutil, 'which', return_value='/usr/bin/pinctrl'), \
         patch.object(flasher, 'run', side_effect=lambda *a: calls.append(a)), \
         patch.object(flasher.time, 'sleep'):
        flasher.program(probe=True)
    assert calls[0] == ('systemctl', 'stop', flasher.SERVICE)
    probe = next(i for i, c in enumerate(calls) if 'flash_id' in c)
    assert calls[1:probe] == [
        ('pinctrl', 'set', '27', 'op', 'dl'),
        ('pinctrl', 'set', '17', 'op', 'dl'),
        ('pinctrl', 'set', '17', 'ip', 'pn'),
        ('pinctrl', 'set', '27', 'ip', 'pn'),
    ]
    assert calls[-1] == ('systemctl', 'start', flasher.SERVICE)


def test_failed_upload_releases_lines_and_keeps_dashboard_stopped():
    calls = []
    def run(*args):
        calls.append(args)
        if 'flash_id' in args:
            raise subprocess.CalledProcessError(2, args)
    with patch.object(flasher.shutil, 'which', return_value='/usr/bin/pinctrl'), \
         patch.object(flasher, 'run', side_effect=run), \
         patch.object(flasher.time, 'sleep'), \
         patch.object(flasher, 'reset_application') as reset:
        with pytest.raises(subprocess.CalledProcessError):
            flasher.program(probe=True)
    reset.assert_not_called()
    assert calls[-2:] == [('pinctrl', 'set', '27', 'ip', 'pn'),
                          ('pinctrl', 'set', '17', 'ip', 'pn')]
    assert ('systemctl', 'start', flasher.SERVICE) not in calls


def test_missing_images_do_not_change_gpio_or_stop_service(tmp_path):
    with patch.object(flasher.shutil, 'which', return_value='/usr/bin/pinctrl'), \
         patch.object(flasher, 'run') as run:
        with pytest.raises(ValueError, match='Missing/empty image'):
            flasher.program(tmp_path)
    run.assert_not_called()
