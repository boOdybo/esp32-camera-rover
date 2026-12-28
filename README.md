# ESP32 Camera Rover

![Technical overview: ESP32 Camera Rover](readme-assets/overview.svg)

**Camera integration + local motor-control dashboard**

An educational ground-rover firmware prototype combining a camera-enabled ESP32 board, OV3660 capture, L298N motor outputs and a local dashboard. The October version separates camera support and motor-control state from transport handling.

[**Open the interactive browser preview →**](https://boodybo.github.io/esp32-camera-rover/) · [Preview source](docs/index.html)

> [!NOTE]
> **Browser preview only.** It does not communicate with physical hardware.

## 01 · System flow

The firmware hosts a camera stream and parses direction messages separately from the dedicated motor task. The online preview uses only local UI mock state.

```mermaid
flowchart LR
    A["OV3660 camera"]:::input
    B["Initialize camera and HTTP stream"]:::logic
    C["Local MJPEG view"]:::output
    D["Local direction command"]:::input
    E["WebSocket / HTTP handler"]:::logic
    F["Motor task and state"]:::logic
    G["L298N motor outputs"]:::output
    H["Offline preview only"]:::guard
    I["Local browser mock"]:::output
    A --> B
    B --> C
    D --> E
    E --> F
    F --> G
    H --> I
    classDef input fill:#123E43,stroke:#2DD4BF,color:#E6FFFB,stroke-width:2px
    classDef logic fill:#173C62,stroke:#60A5FA,color:#EFF6FF,stroke-width:2px
    classDef data fill:#553E20,stroke:#F59E0B,color:#FFF7DB,stroke-width:2px
    classDef output fill:#184A36,stroke:#4ADE80,color:#ECFDF5,stroke-width:2px
    classDef guard fill:#334155,stroke:#94A3B8,color:#F1F5F9,stroke-width:2px
```

**Color key:** Teal = input · Blue = processing · Amber = settings/storage · Green = output · Slate = constraints

**Source files**

- [`ESP32_OV3660_L298N_Car/ESP32_OV3660_L298N_Car.ino`](ESP32_OV3660_L298N_Car/ESP32_OV3660_L298N_Car.ino)

## 02 · What this project demonstrates

- Camera initialization and local MJPEG stream.
- Direction selection and dedicated motor task.
- WebSocket command path with HTTP fallback where available.
- Camera-enabled board profile options in source; no hardware compatibility assumed.

## 03 · Scope and hardware requirements

Educational Wi-Fi rover firmware with OV3660 camera, L298N motor control and an on-device dashboard. This October low-latency variant belongs to the camera-equipped rover family, distinct from the earlier Bluetooth/ultrasonic robot board. It serves an MJPEG stream locally and supports WebSocket with HTTP fallback where available. The source defaults to an AI Thinker compatible camera profile, with a WROVER alternative in source. Do not assume the camera or board compatibility without hardware checks.

## 04 · Build
Open ESP32_OV3660_L298N_Car/ESP32_OV3660_L298N_Car.ino with Arduino ESP32 core 3.x and select a compatible camera-enabled board. The selected compile target is esp32:esp32:esp32cam. Change demonstration AP credentials before deployment. No images, video recordings, personal data, cloud accounts or private keys are included.

## 05 · Limitations
Research/educational rover only. No hardware or camera tests were performed in this preparation pass. Keep camera streams private and use only with permission. Operate in controlled low-speed areas; no collision avoidance or safety certification is claimed. Review motor/camera pin compatibility before device use.

## 06 · Build verification
PASS. Arduino ESP32 core 3.3.8, AI Thinker ESP32-CAM target. Flash 1,049,441 bytes (33%); RAM 57,248 bytes (17%). No hardware, camera or motor test performed.

## 07 · Browser demonstration

Local mock of original camera rover interface: camera placeholder, direction selection and UI quality mode. No image/video/stream, network calls, camera or motor control. No device commands or telemetry are sent. Local interaction and JavaScript syntax checks passed.
