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

def load_mic():
    path=Path(__file__).resolve().parents[1]/'scripts'/'microphone_server.py'
    spec=importlib.util.spec_from_file_location('microphone_server_test',path)
    module=importlib.util.module_from_spec(spec)
    with patch('subprocess.Popen',side_effect=OSError('no arecord in tests')),patch('subprocess.run',side_effect=OSError('no arecord in tests')):
        spec.loader.exec_module(module)
    return module

def test_swapped_microphones_are_exchanged_before_anything_downstream_sees_them():
    import struct
    m=load_mic()
    chunk=struct.pack('<6i',1,-1,2,-2,3,-3)  # left mic wired to the right channel: left=[1,2,3] is really the right ear
    out,left,right=m.split_stereo(chunk,swap=True)
    assert left==(-1,-2,-3) and right==(1,2,3)
    assert struct.unpack('<6i',out)==(-1,1,-2,2,-3,3)

def test_unswapped_microphones_pass_through_untouched():
    import struct
    m=load_mic()
    chunk=struct.pack('<6i',1,-1,2,-2,3,-3)
    out,left,right=m.split_stereo(chunk,swap=False)
    assert out==chunk and left==(1,2,3) and right==(-1,-2,-3)

def test_microphones_are_swapped_by_default_and_can_be_switched_off():
    import os
    assert load_mic().SWAP_CHANNELS is True
    with patch.dict(os.environ,{'PAWS_MIC_SWAP':'0'}):
        assert load_mic().SWAP_CHANNELS is False

def test_the_mono_stream_the_classifier_hears_is_the_average_of_both_microphones():
    import struct
    m=load_mic()
    out=m.make_mono((10,-20,2**31-2),(30,-40,2**31-2),source='mix')
    assert struct.unpack('<3i',out)==(20,-30,2**31-2)  # no overflow at full scale

def test_the_mono_stream_can_go_back_to_a_single_microphone():
    import struct
    m=load_mic()
    assert struct.unpack('<2i',m.make_mono((1,2),(3,4),source='left'))==(1,2)
    assert struct.unpack('<2i',m.make_mono((1,2),(3,4),source='right'))==(3,4)

def test_the_mono_stream_defaults_to_the_mix_and_ignores_unknown_settings():
    import os
    assert load_mic().MONO_SOURCE=='mix'
    with patch.dict(os.environ,{'PAWS_MIC_MONO':'Left'}):
        assert load_mic().MONO_SOURCE=='left'
    with patch.dict(os.environ,{'PAWS_MIC_MONO':'banana'}):
        assert load_mic().MONO_SOURCE=='mix'

def test_the_mono_and_stereo_streams_both_follow_the_channel_swap_and_mix_together():
    import struct
    m=load_mic()
    chunk=struct.pack('<4i',100,300,200,400)  # wired swapped: first channel is really the right ear
    out,left,right=m.split_stereo(chunk,swap=True)
    assert left==(300,400) and right==(100,200)
    assert struct.unpack('<2i',m.make_mono(left,right,source='mix'))==(200,300)
    assert struct.unpack('<2i',m.make_mono(left,right,source='left'))==(300,400)
