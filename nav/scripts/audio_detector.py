"""Local audio classification; reuses microphone service, never controls motors."""
import json
import os
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.request import urlopen

import numpy as np

lock = threading.Lock()
model_lock = threading.Lock()
chunks = deque(maxlen=500)
captured = 0.
SAMPLE_RATE = 48000
SPEED_OF_SOUND_MPS = 343
# Upper bound until the installed microphone spacing is measured.
MIC_SPACING_M = float(os.getenv('PAWS_MIC_SPACING_M', '0.5'))
STEREO_WINDOW = SAMPLE_RATE // 4
direction = None
direction_at = 0.
direction_metrics = {}
stereo_chunks = deque(maxlen=20)
aligned_scores = None
aligned_at = 0.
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


def estimate_direction(data, spacing_m=MIC_SPACING_M, *, return_lag=False):
    audio = np.frombuffer(data, dtype='<i4').reshape(-1, 2).astype(np.float64)
    audio /= 2147483648.
    audio -= audio.mean(axis=0)
    if np.min(np.sqrt(np.mean(audio**2, axis=0))) < .001:
        return None

    spectra = np.fft.rfft(audio * np.hanning(len(audio))[:, None], axis=0)
    frequencies = np.fft.rfftfreq(len(audio), 1 / SAMPLE_RATE)
    band = (frequencies >= 300) & (frequencies <= 4000)
    cross = spectra[:, 1] * spectra[:, 0].conj()
    weighted = np.zeros_like(cross)
    weighted[band] = cross[band] / np.maximum(np.abs(cross[band]), 1e-12)
    correlation = np.fft.irfft(weighted, n=len(audio))
    max_lag = min(int(np.ceil(spacing_m * SAMPLE_RATE / SPEED_OF_SOUND_MPS)), len(audio) // 2 - 1)
    if max_lag < 1:
        return None
    lags = np.arange(-max_lag, max_lag + 1)
    peaks = correlation[lags]
    best = int(np.argmax(peaks))
    lag = int(lags[best])  # Positive means right arrived later, so sound is from the left.
    alternatives = peaks[np.abs(lags - lag) > 6]
    if alternatives.size and alternatives.max() > .8 * peaks[best]:
        return None

    spectra[~band] = 0
    left, right = np.fft.irfft(spectra, n=len(audio), axis=0).T
    if lag > 0:
        left, right = left[:-lag], right[lag:]
    elif lag < 0:
        left, right = left[-lag:], right[:lag]
    energy = np.linalg.norm(left) * np.linalg.norm(right)
    if not energy or np.dot(left, right) / energy < .45:
        return None
    return lag if return_lag else direction_label(lag)


def direction_label(lag):
    if lag is None:
        return None
    return 'center' if abs(lag) <= 2 else 'left' if lag > 0 else 'right'


def align_stereo(audio, lag):
    if lag > 0:
        return (audio[:-lag, 0] + audio[lag:, 1]) * .5
    if lag < 0:
        return (audio[-lag:, 0] + audio[:lag, 1]) * .5
    return audio.mean(axis=1)


class EventLocalizer:
    def __init__(self, spacing_m):
        from scipy.signal import butter, sosfilt

        self.filter = sosfilt
        self.max_lag = max(1, int(np.ceil(spacing_m * SAMPLE_RATE / SPEED_OF_SOUND_MPS)))
        self.bands = []
        for limits in ((350, 700), (700, 1400), (1400, 2800), (2800, 5000)):
            sos = butter(2, limits, btype='bandpass', fs=SAMPLE_RATE, output='sos')
            self.bands.append((sos, np.zeros((len(sos), 2, 2)), np.zeros(2), np.zeros(2, dtype=bool),
                               (np.empty(0, dtype=int), np.empty(0, dtype=int)),
                               np.zeros(2 * self.max_lag + 1)))
        self.sample = 0

    def update(self, data):
        audio = np.frombuffer(data, dtype='<i4').reshape(-1, 2).astype(np.float64) / 2147483648.
        end = self.sample + len(audio)
        estimates = []
        count = 0
        for index, (sos, zi, floor, previous, tails, votes) in enumerate(self.bands):
            filtered, zi = self.filter(sos, audio, axis=0, zi=zi)
            above = filtered > np.maximum(.0005, 2.5 * floor)
            crossings = above & ~np.vstack((previous, above[:-1]))
            fresh = tuple(np.flatnonzero(crossings[:, ear]) + self.sample for ear in (0, 1))
            count += len(fresh[0]) + len(fresh[1])
            left, right = (np.concatenate((tails[ear], fresh[ear])) for ear in (0, 1))
            votes *= .45
            # Pair each new event with the opposite ear, including events across block boundaries.
            for time_index in fresh[0]:
                nearby = right[np.searchsorted(right, time_index-self.max_lag):np.searchsorted(right, time_index+self.max_lag, side='right')]
                votes[nearby-time_index+self.max_lag] += 1
            for time_index in fresh[1]:
                nearby = tails[0][np.searchsorted(tails[0], time_index-self.max_lag):]
                votes[time_index-nearby+self.max_lag] += 1
            best = int(np.argmax(votes))
            competing = votes[np.abs(np.arange(len(votes)) - best) > 2]
            if votes[best] >= 4 and (not competing.size or competing.max() < .8 * votes[best]):
                estimates.append(best-self.max_lag)
            rms = np.sqrt(np.mean(filtered**2, axis=0))
            floor = np.minimum(.95 * floor + .05 * rms, .003)
            self.bands[index] = (sos, zi, floor, above[-1],
                                 (left[left >= end-self.max_lag], right[right >= end-self.max_lag]), votes)
        self.sample = end
        if not count or len(estimates) < 2:
            return None, count
        lag = int(round(float(np.median(estimates))))
        return (lag if sum(abs(v-lag) <= 2 for v in estimates) >= 2 else None), count


def track_direction():
    global direction, direction_at, direction_metrics
    size = STEREO_WINDOW * 8
    while True:
        try:
            with urlopen('http://127.0.0.1:8080/audio/stereo', timeout=3) as stream:
                localizer = EventLocalizer(MIC_SPACING_M)
                while True:
                    data = stream.read(size)
                    if len(data) != size:
                        raise RuntimeError('Stereo microphone stream ended')
                    start = time.monotonic()
                    event_lag, count = localizer.update(data)
                    event_ms = (time.monotonic()-start)*1000
                    start = time.monotonic()
                    wave_lag = estimate_direction(data, return_lag=True)
                    wave_ms = (time.monotonic()-start)*1000
                    estimate = direction_label(wave_lag)
                    agreed = wave_lag is not None and event_lag is not None and abs(wave_lag-event_lag) <= 2
                    with lock:
                        stereo_chunks.append((data, wave_lag if agreed else None))
                        direction_metrics = dict(waveform=estimate, events=direction_label(event_lag),
                                                 agree=agreed, event_count=count,
                                                 waveform_ms=round(wave_ms, 2), event_ms=round(event_ms, 2))
                        if estimate is not None:
                            direction, direction_at = estimate, time.monotonic()
        except (OSError, RuntimeError):
            with lock:
                direction, direction_at = None, 0.
                direction_metrics = {}
                stereo_chunks.clear()
            time.sleep(2)


def compare_aligned():
    global aligned_scores, aligned_at
    from scipy.signal import resample_poly
    import paws_audio_model as model

    while True:
        with lock:
            blocks = list(stereo_chunks)
        if len(blocks) == stereo_chunks.maxlen:
            delays = [lag for _, lag in blocks[-4:] if lag is not None]
            if delays and max(delays)-min(delays) <= 2:
                lag = delays[-1]
                audio = np.frombuffer(b''.join(data for data, _ in blocks), dtype='<i4').reshape(-1, 2)
                audio = audio[-230400-abs(lag):].astype(np.float32) / 2147483648.
                start = time.monotonic()
                with model_lock:
                    baseline = model.examine_audio(resample_poly(audio[max(0, -lag):max(0, -lag)+230400, 0], 1, 3))
                    mixed = model.examine_audio(resample_poly(align_stereo(audio, lag), 1, 3))
                with lock:
                    aligned_scores = dict(left_dog=float(baseline['dog_prob']), left_cat=float(baseline['cat_prob']),
                                          mixed_dog=float(mixed['dog_prob']), mixed_cat=float(mixed['cat_prob']),
                                          inference_ms=round((time.monotonic()-start)*1000))
                    aligned_at = time.monotonic()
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
            with model_lock:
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
        result['direction_comparison'] = direction_metrics
        result['aligned_comparison'] = aligned_scores if time.monotonic()-aligned_at < 4 and stereo_chunks else None
        result['sound_direction'] = direction if time.monotonic() - direction_at < 3 else None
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
    threading.Thread(target=track_direction, daemon=True).start()
    threading.Thread(target=classify, daemon=True).start()
    if os.getenv('PAWS_COMPARE_ALIGNED') == '1':
        threading.Thread(target=compare_aligned, daemon=True).start()
    ThreadingHTTPServer(('127.0.0.1', 8083), Handler).serve_forever()
