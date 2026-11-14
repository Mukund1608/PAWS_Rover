# PAWS Rover source bundle

This is the local rover implementation used in this conversation, with the
camera, audio classification, accelerometer, sonar, navigation and hold-to-run
pump code together. It is a source snapshot, not a fresh read of the live Pi.

| Folder | Contents |
| --- | --- |
| esp32_firmware/ | Classic ESP32 Arduino sketch, partitions and Wi-Fi configuration template |
| nav/scripts/ | Pi dashboard backend, hardware interfaces, camera and audio workers, GPIO flasher |
| nav/paws_nav/ | Route planning, steering and avoidance |
| nav/tests/ | Python tests |
| paws-dashboard/ | Live dashboard HTML and older Flask prototype |

| deploy/systemd/ | Dashboard, microphone and audio service units |
| docs/ | Wiring, sensor, pump and audio notes (some entries describe earlier tests) |

## Start here

- [Complete rover wiring](docs/WIRING_COMPLETE.md) for the Pi 5 and classic 30-pin ESP32.

- The live dashboard is **paws-dashboard/auto-dashboard.html**, served by
  **nav/scripts/rover_dashboard.py**. Run it without hardware flags for simulation:
  `python nav/scripts/rover_dashboard.py --host 127.0.0.1 --port 8082`.
- For Pi hardware, use the units in deploy/systemd. They assume user sdp,
  project directory /home/sdp/paws-rover and venv /home/sdp/paws-venv.
  The venv needs system site packages for Picamera2/libcamera, plus
  nav/requirements-hardware.txt and nav/requirements-audio.txt. The microphone
  service uses ALSA arecord. Set paths for your installation before enabling units.
- Firmware target: classic 30-pin ESP32 Dev Module, Arduino-ESP32 3.3.12,
  DIO / 40 MHz / 4 MB flash, TinyGPSPlus 1.0.3. Copy
  wifi_config.example.h to wifi_config.h and fill in your own values before
  building. See docs/WIRING_ESP32_30PIN.md and esp32_firmware/PROTOCOL.md.
- Run tests from the bundle root with `python -m pytest nav/tests -q`.

Private Wi-Fi settings, old firmware builds, Git metadata and caches are
excluded. The pump button is present in this snapshot; unintended movement
reported during pump operation was not resolved. Keep drive power disconnected
when testing the pump. The last live check after ESP reset showed UART restored,
with no valid sonar distance.

## Model files for hardware use

Model weights are not distributed in this repository. To run the hardware
detectors, copy the models from your local rover bundle:

- Camera: `paws-dashboard/yolov8n.pt` ([Ultralytics licensing](https://www.ultralytics.com/license)).
- Audio: `nav/audio_models/yamnet.tflite` ([Google YAMNet](https://www.kaggle.com/models/google/yamnet/tfLite/tflite/1)),
  plus `paws_audio.tflite`, `paws_emotion_cat.tflite`, and
  `paws_emotion_dog.tflite` from your PAWS model files in the same folder.
