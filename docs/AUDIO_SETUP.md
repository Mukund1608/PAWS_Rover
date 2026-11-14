# Live audio classification - October 21, 2026

Source: Mukund1608/PAWS_Rover hardware-deployment, commit
6b3868c99d4d8bd16ee6c70a93f8a43f521357af. Full clean checkout is at
../PAWS_Rover-hardware-deployment. User also supplied the OneDrive checkout.

The source audio classifier and 3 custom TFLite models are integrated into the
running rover snapshot. Missing YAMNet model obtained from Google's distribution:
https://www.kaggle.com/models/google/yamnet/tfLite/tflite/1

paws-audio-detection.service reads localhost:8080/audio from paws-microphone,
so only the existing microphone service owns ALSA. 48kHz signed32 mono converted
to float32 and anti-aliased to16kHz with scipy.signal.resample_poly. Bounded5s
buffer; classify last4.8s, wait1s between predictions; one interpreter thread.
Results on localhost:8083/status proxied by dashboard /api/audio-status.
80% species threshold follows upstream. Emotion runs only for detected species.
Scores are model estimates, not validated assessments of animal emotional state.
Display only; audio does not command motors or override obstacle avoidance.
Stale classification (>5s) becomes unavailable, with no stale presence flags.

Fixes over upstream: absolute model paths, compatible YAMNet tensor access,
reuse live capture, missing-model completion, no None comparisons on warmup,
no sticky species/emotion flags, correct negative-emotion field for cats.
Original upstream audio_capture.stop is incorrectly nested; that capture class
is not used here. Runtime ai-edge-litert2.3.0 installed for Pi Python3.13 aarch64.
Models pass live inference and silence smoke test; dog/cat recording accuracy
has not been validated. Last live inference66-79ms.129 tests pass locally.
Camera and ESP remained connected; Pi throttled0x0; dashboardOff.
