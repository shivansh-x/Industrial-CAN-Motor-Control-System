INDUSTRIDRIVE

STM32 & ESP32 Based Industrial CAN Motor Control System

Project Overview

INDUSTRIDRIVE is an embedded motor control system developed using two microcontrollers: STM32 Nucleo-F446RE and ESP32.

The system uses CAN bus communication for exchanging motor control commands and real-time telemetry data between the two controllers.

STM32 handles motor control, encoder feedback and PID-based speed regulation, while ESP32 handles Wi-Fi connectivity and hosts a web-based dashboard for remote monitoring and control.

System Architecture

The project consists of two main controllers:

1. STM32 Nucleo-F446RE

- Encoder-based RPM measurement
- PID-based closed-loop speed control
- DC motor direction control
- Forward, Reverse and Stop operations
- Angle-based motor positioning
- CAN communication

2. ESP32-WROOM

- CAN communication with STM32
- Wi-Fi hotspot connectivity
- Embedded web server
- Web-based motor control dashboard
- Live RPM and angle monitoring

Key Features

- CAN Bus Communication (500 kbps)
- Encoder Feedback
- Real-Time RPM Measurement
- PID Speed Control
- Forward and Reverse Motor Control
- Motor Stop Command
- Angle-Based Motor Control
- ESP32 Wi-Fi Connectivity
- Browser-Based Dashboard
- Live RPM and Angle Display
- RPM vs Time Graph

Hardware Components

- STM32 Nucleo-F446RE
- ESP32-WROOM
- Encoder DC Motor (6V)
- TB6612FNG Motor Driver
- CAN Transceiver
- XL4015 DC-DC Buck Converter
- 3S Battery with BMS

Software & Technologies

- Embedded C
- C++
- STM32CubeIDE
- STM32CubeMX
- Arduino IDE
- STM32 HAL Library
- CAN Protocol
- PID Control
- Wi-Fi

CAN Communication

The STM32 and ESP32 communicate through the CAN bus.

Parameter| Configuration
CAN Bitrate| 500 kbps
Command CAN ID| 0x200
Telemetry CAN ID| 0x123

Dashboard

The ESP32 hosts a web dashboard accessible through a browser over Wi-Fi.

The dashboard provides:

- Motor direction commands
- Stop command
- Angle control commands
- Live RPM monitoring
- Motor angle monitoring
- RPM vs Time visualization
## Dashboard
![INDUSTRIDRIVE Dashboard](Screenshot%202026-12-27%20152927.png)
## System Architecture

```mermaid
flowchart LR
    A[STM32 Nucleo-F446RE]
    B[TB6612FNG Motor Driver]
    C[Encoder Motor]
    D[CAN Bus]
    E[ESP32]
    F[Wi-Fi]
    G[Web Dashboard]

    A --> B
    B --> C
    C -->|Encoder Feedback| A
    A -->|CAN Communication| D
    D -->|CAN Communication| E
    E -->|Wi-Fi| F
    F -->|Monitoring and Commands| G    
```
## Hardware Components

| Component | Model |
|---|---|
| Main Controller | STM32 Nucleo-F446RE |
| Wireless Controller | ESP32-WROOM |
| Motor Driver | TB6612FNG |
| Motor | 6V Encoder Motor |
| CAN Transceiver | TJA1050 |
| Power Supply | 3S Battery with BMS |
| Buck Converter | XL4015 |

## Communication

- CAN Bus: 500 kbps
- CAN Command ID: 0x200
- CAN Telemetry ID: 0x123
- Wireless Communication: Wi-Fi

 ## Key Features
- STM32-based motor control
- Closed-loop PID speed control
- Encoder-based RPM measurement
- Forward, Reverse and Stop commands
- Angle-based motor control
- CAN communication at 500 kbps
- ESP32-based Wi-Fi connectivity
- Real-time web dashboard
- Live RPM, Angle, PWM and Encoder Count monitoring
- RPM vs Time visualization

## Software & Tools
- STM32CubeIDE
- STM32CubeMX
- Arduino IDE
- Embedded C / C++
- STM32 HAL Library
- ESP32 Arduino Framework
- CAN Protocol
- PID Control
- HTML, CSS and JavaScript
- Git and GitHub

## How It Works
1. User sends motor commands through the web dashboard.
2. ESP32 receives commands over Wi-Fi.
3. ESP32 transmits commands to STM32 through CAN bus.
4. STM32 processes commands and controls the motor using PID.
5. Encoder provides motor feedback to STM32.
6. STM32 sends motor telemetry to ESP32 through CAN.
7. ESP32 updates the live dashboard with motor data.
## Pin Configuration

### STM32 Nucleo-F446RE

| Function | STM32 Pin |
|---|---|
| Motor PWM | PA6 |
| Motor Direction 1 | PB0 |
| Motor Direction 2 | PB1 |
| Motor Driver STBY | PB2 |
| Encoder Channel A | PA0 |
| Encoder Channel B | PA1 |
| CAN RX | PA11 |
| CAN TX | PA12 |

### ESP32

| Function | ESP32 Pin |
|---|---|
| CAN TX | GPIO 21 |
| CAN RX | GPIO 22 | 

Project Objective

The objective of INDUSTRIDRIVE is to develop an embedded motor control platform combining closed-loop motor control, encoder feedback, CAN-based communication and Wi-Fi-based remote monitoring.

Author: shivansh-x

Domain: Embedded Systems & PCB design

Project Name: INDUSTRIDRIVE
