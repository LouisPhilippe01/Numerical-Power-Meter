# Numerical Power Meter
### Design of a Removable, Low-Cost Cycling Power Meter : Integrative School Project | Mechanical Engineering | 2026

## 1. Project Overview

This project focuses on the design of a removable and low-cost cycling power meter mounted on the left crank arm of a bicycle.

The main objective is to develop an accessible and open-source alternative to commercial cycling power meters.

The proposed system uses strain gauges to measure the mechanical deformation of the crank arm. The electrical signal is then processed to estimate the applied torque and cycling power.

## 2. Operating Principle

The proposed design is based on the following components:

- A bicycle crank arm equipped with strain-gauge mounting plates.
- Four strain gauges arranged in a full Wheatstone bridge.
- An HX711 amplifier and 24-bit analog-to-digital converter.
- A Seeed XIAO nRF52840 microcontroller.
- A TMR1348 magnetic sensor for cadence measurement.
- Bluetooth Low Energy (BLE) for wireless data transmission.

The estimated cycling power is calculated from the measured torque and angular velocity.

Since the measurement is performed on the left crank arm only, the total power estimate assumes an equal contribution from both legs.

## 3. Project Development

The project is divided into three main areas:

### Mechanical Design (CAD)

Development of the mechanical concept, including the crank-mounted strain-gauge plates and their geometry.

### Numerical Modeling and Analysis

Development of Python models to simulate the sensor response and evaluate the influence of different sources of uncertainty.

### Embedded Software Concept

Preparation of a proposed firmware architecture for signal acquisition, torque calculation, cadence measurement and BLE communication.

## 4. Numerical Validation

The numerical model is used to investigate:

- Mechanical deformation of the crank arm.
- Strain-gauge response.
- Wheatstone bridge electrical output.
- HX711 signal acquisition limitations.
- Influence of design parameters and measurement uncertainties.
- Estimated power measurement errors under different pedaling scenarios.

The statistical analysis evaluates the distribution of errors across multiple simulated scenarios.

## 5. Project Limitations

This project focuses on numerical design and analysis.

No complete physical prototype was manufactured or experimentally tested. Consequently, the actual sensor calibration, hardware integration, BLE communication and real-world measurement accuracy have not been experimentally validated.

The results presented in this repository should therefore be interpreted as numerical predictions rather than experimental measurements.

## 6. Repository Structure

| Folder | Description |
|---|---|
| `CAD/` | Mechanical design files and 3D models |
| `Documentation/` | Project specifications and final report |
| `Code/` | Python simulation, numerical analysis and proposed firmware |

## 7. Author

**Louis-Philippe Poulin**
2026
