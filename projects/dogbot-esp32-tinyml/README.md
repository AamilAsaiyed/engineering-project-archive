# DogBot: Offline Voice-Controlled Quadruped

An ESP32 prototype that recognizes seven commands plus background noise and actuates a four-servo quadruped without a network connection. The build uses the publicly shared [COBOT mechanical base by LucaDilo](https://www.printables.com/model/1012967-cobot-four-servo-legs-and-distance-sensor-robot); the project contribution is electronics integration, keyword-spotting deployment, firmware and bench validation.

The original COBOT model is licensed CC BY-NC-ND 4.0 on its source listing. Mechanical design credit remains with LucaDilo; no CAD files are redistributed here.

## Project video

[Watch the full project video on my portfolio](https://aamilali.framer.website/projects/dogbot#project-video) · [Current DogBot repository](https://github.com/AamilAsaiyed/dogbot-esp32-tinyml)

## How it works

An I²S microphone feeds an acquisition task on ESP32 Core 0. The inference task on Core 1 copies the shared audio window under a mutex, runs the Edge Impulse classifier, suppresses the noise class, and gates motion by confidence and cooldown. The integrated sketch runs an eight-state motion controller with 15 ms interpolation, calibrated joint ranges, a short-range ultrasonic reflex, and a microphone-dropout response.

| Connection | ESP32 GPIO |
|---|---|
| Front left / right and back left / right servos | 14 / 19 / 18 / 27 |
| I²S microphone WS / SCK / SD | 25 / 26 / 33 |
| Ultrasonic trigger / echo | 32 / 13 |

Power the servos from a regulated supply sized for the load, tie grounds together, and protect ESP32 inputs from 5 V signals.

## Project files

| Path | Contents |
| --- | --- |
| [`firmware/dogbot-final/`](firmware/dogbot-final/) | Integrated microphone, inference, motion and safety firmware |
| [`firmware/esp-mic-final-test/`](firmware/esp-mic-final-test/) | Offline keyword inference bench sketch; does not drive the robot |
| [`firmware/dogbot-servo-home-set/`](firmware/dogbot-servo-home-set/) | Servo calibration sketch |
| [`docs/dogbot-technical-report.pdf`](docs/dogbot-technical-report.pdf) | Full technical report and Edge Impulse evaluation figures |

## Build and run

- Open an individual sketch from `firmware/` in Arduino IDE and select the matching ESP32 board. Install ESP32Servo for actuation and your Edge Impulse Arduino export providing `dogbot_inferencing.h` for inference. The generated model is not bundled here.
- Start with `dogbot-servo-home-set` (115200 baud) and calibrate with the robot supported and ample joint clearance. The standalone `esp-mic-final-test` checks audio and inference without driving the robot.
- Update the home offsets in `dogbot-final`, check wiring/power, then flash and test with the robot clear of obstructions.

## Model evaluation and limitations

| Evaluation | Model | Accuracy | Weighted F1 |
|---|---|---:|---:|
| Validation | INT8 | 99.2% | 0.99 |
| Held-out test | float32 | 97.33% | 0.98 |

Figures are from the project’s Edge Impulse evaluation, not live command success rates. The sets and precisions differ, so the two percentages should not be used as a direct quantization comparison or as ESP32 field accuracy. Short commands such as “down” sometimes overlapped background noise. The 4-DOF chassis uses scripted poses and motions, not dynamic walking or full inverse kinematics. Long-duration audio drop rates have not been benchmarked.

[Download the original technical report](docs/dogbot-technical-report.pdf).
