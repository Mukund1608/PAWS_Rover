import sys, threading
from pathlib import Path
from unittest.mock import patch
import importlib.util

def load_audio():
    path=Path(__file__).resolve().parents[1]/'scripts'/'audio_detector.py'
    spec=importlib.util.spec_from_file_location('audio_detector_test',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module

def test_stale_audio_never_reports_animal_present():
    m=load_audio()
    m.state=dict(detection_ready=True,result_at=99,audio_at=90,dog_present=True,dog_prob=.99)
    with patch.object(m.time,'monotonic',return_value=100):s=m.snapshot()
    assert not s['detection_ready']
    assert 'dog_present' not in s and 'dog_prob' not in s

def test_fresh_audio_preserves_scores_without_internal_timestamps():
    m=load_audio()
    m.state=dict(detection_ready=True,result_at=99,audio_at=98,dog_present=True,dog_prob=.9)
    with patch.object(m.time,'monotonic',return_value=100):s=m.snapshot()
    assert s['detection_ready'] and s['dog_prob']==.9
    assert 'audio_at' not in s and 'result_at' not in s
