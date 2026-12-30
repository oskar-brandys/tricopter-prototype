# Tricopter Flight Control System

Design and prototyping of a custom tricopter with a flight stabilization system.

<p align="center">
  <img src="assets/tricopter.jpg" width="750" alt="Completed tricopter prototype with three rotors and a tilting rear rotor">
  <br>
  <em>Figure 1. Completed tricopter prototype.</em>
</p>

<p align="center">
  <a href="https://www.youtube.com/watch?v=v_Q-fB2W_t4"><strong>Watch the experimental tests on YouTube</strong></a>
</p>

## Overview

This project covers the design and development of a tricopter with a single tilting rotor. Its scope includes mathematical modeling, mechanical and electrical design, embedded software implementation, control system development and experimental testing.

The project was developed as part of my master's thesis in Automation and Robotics, specializing in Cyber-Physical Systems, at AGH University of Science and Technology in Kraków. The prototype was presented at the 2026 edition of Małopolska Noc Naukowców (Małopolska Researchers' Night) and was subsequently handed over to the university for educational purposes.

## Key Features

- Custom mechanical and electrical design with a direct-drive rear rotor tilting mechanism
- Nonlinear dynamic modeling and actuator parameter identification
- Geometric attitude control, control allocation and rotor speed regulation
- STM32-based control system with onboard state estimation
- Bidirectional wireless communication and telemetry using ESP32
- Numerical simulations and experimental testing using a FANUC industrial robotic arm

## Mechanical and Electrical Design

The mechanical structure was designed in Autodesk Inventor. It consists of carbon fiber arms and custom PETG components manufactured using 3D printing. The CAD assembly includes approximations of electronic and mechanical components with their corresponding masses, allowing the center of mass and inertia properties to be determined. The completed prototype weighs approximately 2 kg.

<p align="center">
  <img src="assets/cad_assembly.png" width="700" alt="Complete Inventor CAD assembly showing the central body, three arms and rear rotor tilting mechanism">
  <br>
  <em>Figure 2. CAD model of the tricopter, including the mechanical structure and modeled components.</em>
</p>

The onboard control system is based on an STM32F446 microcontroller, an ESP32 communication module and an AltIMU-10 v6 sensor module. Three BLDC motors are controlled through a 4-in-1 ESC, while a servomechanism controls the tilt angle of the rear rotor.

<p align="center">
  <img src="assets/system_architecture.png" width="750" alt="System architecture diagram showing the microcontroller, sensors, actuators, communication module and external computer">
  <br>
  <em>Figure 3. Overall system architecture and interconnections between the main subsystems.</em>
</p>

The electrical connections are documented in the [electrical schematic](electric_schematic.pdf).

## Mathematical Modeling and Control

A nonlinear dynamic model with 17 state variables and four control inputs was derived using the Euler–Lagrange formulation. The model includes rigid-body dynamics and actuator dynamics. Its parameters were obtained from the CAD model and experimental actuator identification.

<p align="center">
  <img src="assets/coordinate_frames.png" width="700" alt="Tricopter coordinate systems with rotor positions and the rear rotor tilt axis">
  <br>
  <em>Figure 4. Tricopter configuration and reference frames used in the mathematical model.</em>
</p>

The control system combines geometric attitude feedback, model-based compensation, iterative control allocation and PI rotor speed regulators. Numerical simulations in MATLAB were used to evaluate hover, attitude and position tracking, and recovery from perturbed initial conditions. The controller was evaluated at 10 ms intervals in simulation.

Relevant source files:

- [`tricopter_model.m`](MATLAB/tricopter_model.m) – mathematical model construction
- [`tricopter_controller.m`](MATLAB/tricopter_controller.m) – control system implementation
- [`tricopter_simulation.m`](MATLAB/tricopter_simulation.m) – numerical simulations and test scenarios

## Embedded Software

The STM32 firmware was written in C and developed in STM32CubeIDE. It performs sensor acquisition, complementary-filter-based state estimation, control calculations, actuator communication and safety monitoring.

| Source file | Functionality |
| --- | --- |
| [`main.c`](Firmware/STM32/Core/Src/main.c) | Peripheral initialization and main program loop |
| [`controller.c`](Firmware/STM32/Core/Src/controller.c) | Geometric attitude control, control allocation and rotor speed PI regulators |
| [`controller_config.h`](Firmware/STM32/Core/Inc/controller_config.h) | Model parameters, actuator characteristics, controller gains and limits |
| [`estimator.c`](Firmware/STM32/Core/Src/estimator.c) | State estimation from onboard sensor measurements |
| [`IMU.c`](Firmware/STM32/Core/Src/IMU.c) | Sensor configuration, data acquisition and conversion |
| [`dshot.c`](Firmware/STM32/Core/Src/dshot.c) | DShot600 signal generation using a hardware timer and DMA |
| [`ESC_telemetry.c`](Firmware/STM32/Core/Src/ESC_telemetry.c) | ESC telemetry reception and processing |
| [`UART_TX.c`](Firmware/STM32/Core/Src/UART_TX.c), [`UART_RX.c`](Firmware/STM32/Core/Src/UART_RX.c) | Command and telemetry communication with CRC validation |
| [`safety.c`](Firmware/STM32/Core/Src/safety.c) | Software safety monitoring |

The ESP32 bridges the STM32 UART interface and TCP connections to an external computer. The Python-based remote control tools provide command transmission, telemetry logging, live monitoring and synchronization with the robot program.

## Experimental Validation

The prototype was tested on a FANUC industrial robotic arm using a custom mechanical interface. The experiments were conducted on a constrained test platform, rather than in unconstrained free flight. Thrust scaling was implemented to limit loads on the test stand.

<p align="center">
  <img src="assets/robotic_arm_test.jpg" width="750" alt="Tricopter prototype mounted on a FANUC industrial robotic arm during experimental testing">
  <br>
  <em>Figure 5. Experimental test setup with the tricopter mounted on the robotic arm.</em>
</p>

Recorded actuator commands were compared with controller outputs reconstructed in simulation using the measured states during imposed roll and pitch motion.

<p align="center">
  <img src="Results/Circular_tilt_1_controller_replay.png" width="750" alt="Recorded and reconstructed control signals for all three motors and the rear rotor tilt servo during the circular tilt test">
  <br>
  <em>Figure 6. Comparison of recorded and reconstructed actuator commands during the circular tilt experiment.</em>
</p>

A yaw recovery experiment was also performed to evaluate the rotational response of the prototype. The measured response was compared with closed-loop and recorded-input simulations.

<p align="center">
  <img src="Results/Yaw_recovery_rotational_response.png" width="750" alt="Comparison of measured and simulated yaw rate and unwrapped yaw angle during the yaw recovery test">
  <br>
  <em>Figure 7. Experimental and simulated rotational responses during the yaw recovery experiment.</em>
</p>

For experimental comparisons, the simulated controller was configured to reproduce the actuator calibration used in the firmware at the time of testing, including a known discrepancy in the rotor-speed calibration coefficient.

## Repository Structure

| Directory | Description |
| --- | --- |
| [`CAD/`](CAD/) | Complete Autodesk Inventor assembly and referenced components |
| [`Firmware/STM32/`](Firmware/STM32/) | STM32CubeIDE flight control firmware project |
| [`Firmware/ESP32/`](Firmware/ESP32/) | ESP32 communication firmware |
| [`MATLAB/`](MATLAB/) | Mathematical modeling, control and simulation |
| [`RemoteControl/`](RemoteControl/) | Python command transmission, telemetry and monitoring tools |
| [`assets/`](assets/) | Project photographs, diagrams and selected experimental results |
| [`electric_schematic.pdf`](electric_schematic.pdf) | Electrical schematic |

The main simulation can be run by executing `tricopter_model.m` before `tricopter_simulation.m`. Simulation scenarios, controller parameters and initial conditions are configured in the simulation script.

The STM32 project can be imported into STM32CubeIDE. Before programming the ESP32, configure the local Wi-Fi network in its source code. The PC and ESP32 must be able to communicate over the same local network. Run `RemoteControl/start.bat` to start the PC-side control, logging and monitoring scripts.

## Software Requirements

| Software | Version / notes |
| --- | --- |
| Autodesk Inventor Professional | 2027 or newer |
| MATLAB | R2025b or newer; Symbolic Math Toolbox and Optimization Toolbox. System Identification Toolbox and Curve Fitting Toolbox were also used in the original identification workflow. |
| STM32CubeIDE | 1.19.0 (recommended; later versions may require project migration) |
| Python | 3.14 or newer |
| Arduino IDE | 2.0 or newer, with the ESP32 board package by Espressif Systems |
| AM32 Offline Configurator | 1.94 (optional; for ESC configuration) |

ESP32 board package URL: `https://espressif.github.io/arduino-esp32/package_esp32_index.json`

## Author

**Oskar Brandys**  
M.Sc. in Automation and Robotics – Cyber-Physical Systems  
AGH University of Science and Technology, Kraków, Poland  
2026
