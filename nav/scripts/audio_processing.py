

# put together by john
# Real-time YAMNet inference from Raspberry Pi I2S microphone

import subprocess
import threading

import numpy as np
import resampy


# for use in main code:
#   waveform = audio_capture.get_waveform(4.8)


    # ----------------------------------------------------------#
    #                                                           #
    #                                                           #
    #                       General Setup                       #
    #                                                           #
    #                                                           #
    # ----------------------------------------------------------#


# -----------------------------
# Audio settings
# -----------------------------
MIC_SAMPLE_RATE = 48000
YAMNET_SAMPLE_RATE = 16000
#WINDOW_SECONDS = 0.96 # YAMNet operates on 0.96s windows
HOP_SECONDS = 0.48 # new result every 0.48s
#WINDOW_SAMPLES = int(MIC_SAMPLE_RATE * WINDOW_SECONDS)   # 46080
HOP_SAMPLES = int(MIC_SAMPLE_RATE * HOP_SECONDS)         # 23040

BUFFER_SECONDS = 5.0 # default is 5s
MAX_BUFFER_SAMPLES = int(MIC_SAMPLE_RATE * BUFFER_SECONDS)

ALSA_DEVICE = "plughw:sndrpigooglevoi" # will probably have to change later
GAIN = 1.0 # Normal = 1.0


def read_exact(stream, num_bytes):
    """
    Read exactly num_bytes from arecord.
    """
    data = bytearray()
    while len(data) < num_bytes:
        chunk = stream.read(num_bytes - len(data))
        if not chunk:
            return None
        data.extend(chunk)
    return bytes(data)


    # ----------------------------------------------------------#
    #                                                           #
    #                                                           #
    #                   Audio Setup + Capture                   #
    #                                                           #
    #                                                           #
    # ----------------------------------------------------------#



class audio_capture:

    def __init__(self):

        self.audio_buffer = np.empty(0,dtype=np.float32)

        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.thread = None
        self.mic_process = None

    def start(self):

        if self.thread is not None:
            return

        command = [
            "arecord",
            "-D", ALSA_DEVICE,
            "-c", "1",
            "-r", str(MIC_SAMPLE_RATE),
            "-f", "S32_LE",
            "-t", "raw",
            "-q"
        ]

        self.mic_process = subprocess.Popen(command, stdout=subprocess.PIPE)
        self.thread = threading.Thread(target=self._capture_loop, daemon=True)
        self.thread.start()




        # -----------------------------
        # Process audio
        # -----------------------------
    def _capture_loop(self):

        while not self.stop_event.is_set():

            # Reading 0.48 seconds from microphone
            raw_audio = read_exact(self.mic_process.stdout, HOP_SAMPLES * 4)
            # S32_LE = 4 bytes per sample


            if raw_audio is None:
                #print("Microphone stream ended.")
                break

            # Prepping raw bytes for sampling
            new_audio = np.frombuffer(raw_audio, dtype="<i4")

            # Convert signed 32-bit samples to approximately [-1.0, +1.0]
            new_audio = (new_audio.astype(np.float32) / 2147483648.0)

            # Optional software gain
            new_audio *= GAIN
            new_audio = np.clip(new_audio, -1.0, 1.0)


            with self.lock:

                # Adding samples to rolling buffer
                self.audio_buffer = np.concatenate((self.audio_buffer, new_audio))

                # Need a full 5 seconds before making the first prediction
                if len(self.audio_buffer) > MAX_BUFFER_SAMPLES:
                    self.audio_buffer = self.audio_buffer[-MAX_BUFFER_SAMPLES:]
    
    def get_waveform(self, duration_s):

        requested_samples = int(duration_s * MIC_SAMPLE_RATE)


        with self.lock:
            # Not enough audio captured yet
            if len(self.audio_buffer) < requested_samples:
                return None

            # Copy it so the capture thread can keep modifying the original buffer safely.
            audio = self.audio_buffer[-requested_samples:].copy()

        # 48 kHz -> 16 kHz
        waveform = resampy.resample(audio, MIC_SAMPLE_RATE, YAMNET_SAMPLE_RATE)
        waveform = waveform.astype(np.float32)


        return waveform.astype(np.float32)

        
        def stop(self):

            self.stop_event.set()

            if self.mic_process is not None:
                self.mic_process.terminate()
                try:
                    self.mic_process.wait(timeout=2)

                except subprocess.TimeoutExpired:
                    self.mic_process.kill()

            if self.thread is not None:
                self.thread.join(timeout=2)


            self.thread = None
            self.mic_process = None