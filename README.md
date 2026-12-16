# Engineering Project Archive

Project notes and engineering tradeoffs from competition, training and prototype work. These entries are write-ups where original source is not available or has not been verified for publication.

## DogBot · Offline Voice-Controlled Quadruped

[Open the full DogBot project](projects/dogbot-esp32-tinyml/README.md) for the ESP32 firmware, model evaluation, calibration instructions and technical report.

## Self-Balancing Line-Following Robot

Competition build: two-wheel pitch stabilization with a complementary-filtered IMU and a tuned PID loop. IR line sensing supplies steering corrections. The team won first place at LAKSHYA 2.0, LDCE. Tuning depended on battery state, chassis balance and track conditions.

## Autonomous Maze-Solving Robot

A competition differential-drive robot used ultrasonic wall measurements and deterministic junction rules to navigate corridors and dead ends. The team reached the Adani University competition finals. This was reactive navigation, not SLAM or globally optimal planning.

## LEAP Hand Vision Control

IIT Gandhinagar summer school work on a provided LEAP Hand platform. Contribution: motor and joint-range checks, exploration of singular configurations, and an OpenCV vision-to-pose workflow for rock-paper-scissors and finger counting. Some hand configurations were unstable under live camera conditions. Platform electronics and mechanics are not original to this project.

## Multi-Sensor Fire Suppression System

An academic prototype exploring multi-sensor anomaly detection, automatic pump triggering and remote alerts. This is a proof of concept, not a certified fire-safety system.

## AQI 2.0

An ESP32 environmental monitoring prototype hosts a Wi-Fi access point and a live browser dashboard to display local sensor readings without a cloud backend. It does not report certified regulatory AQI measurements.

## Wi-Fi-Controlled Irrigation

An ESP8266 proof of concept controls solenoid valves on a user-configured schedule. It is time-based and open-loop; there were no measured water savings.

## Automated Writing Machine

An early Arduino Uno pen plotter paired X–Y stepper motion with a servo pen lift. Mechanical alignment and pen pressure were central to producing readable output.
