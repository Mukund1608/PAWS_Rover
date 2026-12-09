# Raspberry Pi setup

The deployment uses the sdp account and /home/sdp/paws-rover release link. Service definitions are in deploy/systemd. Keep the system Python ALSA service and the rover virtual environment paths consistent with those definitions. Use a virtual environment with system site packages for Picamera2, libcamera, and the installed Hailo runtime. Install nav/requirements-hardware.txt and nav/requirements-audio.txt in the rover environment.

Enable header UART0 for the ESP32 and uart2-pi5 for the STM32 in /boot/firmware/config.txt. The existing I2S microphone uses the googlevoicehat-soundcard overlay. Check /dev/ttyAMA2 permissions for the service user. Battery telemetry becomes unavailable after three seconds without a fresh sample.

The camera uses a compatible YOLO HEF in /usr/share/hailo-models or the path selected by PAWS_HEF. Camera capture and preprocessing run on the Pi. Inference prefers Hailo, with paws-dashboard/yolov8n.pt as CPU fallback. Check the dashboard camera status to see the active backend.

The microphone capture service uses arecord and supplies status on port 8080. The audio classifier uses the four TFLite files in nav/audio_models and supplies status on port 8083. Check systemctl status and journalctl -u for paws-microphone, paws-audio-detection and paws-rover. The dashboard is on port 8082.

The two microphones are wired the opposite way round, so `microphone_server.py` swaps the left and right channels once, at capture (`PAWS_MIC_SWAP=0` turns that off if the wiring is corrected). The classifier's mono stream is the average of both microphones (`PAWS_MIC_MONO=left` or `right` goes back to one). The stereo stream stays separate for the direction estimate; set `PAWS_MIC_SPACING_M` to the measured distance between the microphones. Restart paws-microphone after changing any of these.

Install deploy/paws-shutdown-request.py at /usr/local/libexec/paws-shutdown-request.py and install the matching systemd unit from deploy/systemd. The service watches the STM32 request on GPIO6 and requests an orderly Pi shutdown. On an existing Pi, check systemctl cat paws-rover for drop-ins that override ExecStart. The active search should use IMU heading, obstacle avoidance, and --speed-mps 0.54.
