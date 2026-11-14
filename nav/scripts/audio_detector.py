"""Local audio classification; reuses microphone service, never controls motors."""
import json
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.request import urlopen

import numpy as np

lock = threading.Lock()
chunks = deque(maxlen=500)
captured = 0.
state = {'detection_ready': False, 'detection_error': 'Loading audio models'}


def capture():
    global captured
    while True:
        try:
            with urlopen('http://127.0.0.1:8080/audio', timeout=3) as stream:
                with lock:
                    chunks.clear()
                while True:
                    data = stream.read(1920)
                    if len(data) != 1920:
                        raise RuntimeError('Microphone stream ended')
                    with lock:
                        chunks.append(data)
                        captured = time.monotonic()
        except Exception as error:
            with lock:
                chunks.clear()
                captured = 0.
                state.update(detection_ready=False, detection_error=str(error))
            time.sleep(2)


def classify():
    try:
        from scipy.signal import resample_poly
        import paws_audio_model as model
        while True:
            with lock:
                data = b''.join(chunks)
                at = captured
            if len(data) < 230400 * 4 or time.monotonic()-at > 2:
                with lock:
                    state.update(detection_ready=False, detection_error='Waiting for 4.8 seconds of microphone audio')
                time.sleep(.5)
                continue
            audio = np.frombuffer(data[-230400*4:], dtype='<i4').astype(np.float32)/2147483648.
            waveform = resample_poly(audio, 1, 3).astype(np.float32)
            start = time.monotonic()
            result = model.examine_audio(waveform)
            dog, cat = float(result['dog_prob']), float(result['cat_prob'])
            emotions = {}
            if dog >= .8:
                emotions['dog_negative_prob'] = float(model.get_dog_emotion(result['embeddings'])['dog_negative_prob'])
            if cat >= .8:
                emotions['cat_negative_prob'] = float(model.get_cat_emotion(result['embeddings'])['cat_negative_prob'])
            with lock:
                state.clear()
                state.update(detection_ready=True, detection_error=None, dog_prob=dog,
                             cat_prob=cat, dog_present=dog >= .8, cat_present=cat >= .8,
                             inference_ms=round((time.monotonic()-start)*1000),
                             result_at=time.monotonic(), audio_at=at,
                             rms=float(np.sqrt(np.mean(audio*audio))), **emotions)
            time.sleep(1)
    except Exception as error:
        with lock:
            state.update(detection_ready=False, detection_error=str(error))


def snapshot():
    with lock:
        result = dict(state)
    now = time.monotonic()
    if result.get('detection_ready') and (now-result.get('result_at', 0)>5 or now-result.get('audio_at', 0)>5):
        result.update(detection_ready=False, detection_error='Audio classification stale')
    result.pop('result_at', None)
    result.pop('audio_at', None)
    if not result.get('detection_ready'):
        for key in ('dog_present', 'cat_present', 'dog_prob', 'cat_prob', 'dog_negative_prob', 'cat_negative_prob'):
            result.pop(key, None)
    return result


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path != '/status':
            self.send_error(404)
            return
        data = json.dumps(snapshot(), allow_nan=False).encode()
        self.send_response(200)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, *args):
        pass


if __name__ == '__main__':
    threading.Thread(target=capture, daemon=True).start()
    threading.Thread(target=classify, daemon=True).start()
    ThreadingHTTPServer(('127.0.0.1', 8083), Handler).serve_forever()
