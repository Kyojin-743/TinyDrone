# TinyDrone [WIP]

## Description

A lightweight Flight Controller using the TM4C mcu

- Custom RTOS
  - Derivitive from lecture course R.T.O.S. @ UT-Arlington by J. Losh
- Custom Hardware
  - Based on the EK-TM4C123GXL Launch-pad Schematics. See [User-Guide](https://www.ti.com/lit/ug/spmu296/spmu296.pdf) here.

## Git-Submodules

This repo references: [TinyDrone-FlightController](https://github.com/Kyojin-743/TinyDrone-FlightController) for the Flight Controller's PCB. </br>

Cloning: `git clone --recurse-submodules https://github.com/Kyojin-743/TinyDrone.git`</br>

**Current HW revision**: v0.4.0

## References

- Mathematical Model of an IMU - nitinjsanket:
  - [madgwick](https://nitinjsanket.github.io/tutorials/attitudeest/madgwick#madgwickfilt)
- Madgwick_Filter - bjohnsonfl:
  - [madgwickFilter.c](https://github.com/bjohnsonfl/Madgwick_Filter/blob/master/madgwickFilter.c)
  - Using for fast-computation of the marg ahrs update
  - see my TM4C-Modules/9dof repo to see my SLOW easier to understand version:
  - [main.c](https://github.com/Kyojin-743/TM4C-Modules/blob/main/9dof/main.c)
