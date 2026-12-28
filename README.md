# ESP32 Camera Rover Prototype

Educational Wi-Fi rover firmware with OV3660 camera, L298N motor control and an on-device dashboard. This October low-latency variant belongs to the camera-equipped rover family, distinct from the earlier Bluetooth/ultrasonic robot board. It serves an MJPEG stream locally and supports WebSocket with HTTP fallback where available. The source defaults to an AI Thinker compatible camera profile, with a WROVER alternative in source. Do not assume the camera or board compatibility without hardware checks.

## Build
Open ESP32_OV3660_L298N_Car/ESP32_OV3660_L298N_Car.ino with Arduino ESP32 core 3.x and select a compatible camera-enabled board. The selected compile target is esp32:esp32:esp32cam. Change demonstration AP credentials before deployment. No images, video recordings, personal data, cloud accounts or private keys are included.

## Limitations
Research/educational rover only. No hardware or camera tests were performed in this preparation pass. Keep camera streams private and use only with permission. Operate in controlled low-speed areas; no collision avoidance or safety certification is claimed. Review motor/camera pin compatibility before device use.

## Build verification
PASS. Arduino ESP32 core 3.3.8, AI Thinker ESP32-CAM target. Flash 1,049,441 bytes (33%); RAM 57,248 bytes (17%). No hardware, camera or motor test performed.

## Browser preview
[Open the live educational browser preview](https://boodybo.github.io/esp32-camera-rover/). [Preview source](docs/index.html). Local mock of original camera rover interface: camera placeholder, direction selection and UI quality mode. No image/video/stream, network calls, camera or motor control. No device commands or telemetry are sent. Local interaction and JavaScript syntax checks passed.
