# Code – Numerical Modeling and Analysis

## Overview

This folder contains the Python scripts developed for the numerical modeling and performance analysis of the proposed cycling power meter.

The main objective is to simulate the sensor response, evaluate measurement errors and investigate the influence of different design parameters on the estimated power.

## Main Scripts

- **SIMULATION_FINAL.py:** Simulates the mechanical and electrical response of the proposed sensor and estimates the measured torque and power.
- **ANALYSE_FINAL.py:** Evaluates the influence of different error sources on the sensor response and estimated measurement accuracy.
- **ANALYSE_SCENARIOS.py:** Performs a statistical analysis of multiple simulated scenarios to investigate the distribution of measurement errors.

## Numerical Analysis

The Python models are used to investigate the theoretical performance of the proposed sensor under different operating conditions.

The analyses include the effects of mechanical assumptions, sensor characteristics, signal conversion and measurement uncertainties.

## Limitations

The results are obtained through numerical simulations and are not based on experimental measurements from a physical prototype.

The models therefore provide theoretical performance estimates rather than experimentally validated sensor specifications.

## Embedded Firmware (C++)

This folder contains the proposed embedded software developed for the future physical implementation of the cycling power meter.

The Arduino C++ program is intended to run on the Seeed XIAO nRF52840 microcontroller and is designed to support the main sensor functions:

- Strain gauge signal acquisition through the HX711 module.
- Cadence measurement using a magnetic sensor.
- Torque and power calculations.
- Wireless data transmission using Bluetooth Low Energy (BLE).

The firmware represents a proposed software implementation for a future physical prototype. It has not been integrated or experimentally validated on a complete hardware prototype.
