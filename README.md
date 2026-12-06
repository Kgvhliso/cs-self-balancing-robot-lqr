# cs-self-balancing-robot-lqr
MATLAB modelling and LQR control of a two-wheeled self-balancing robot

# Self-Balancing Robot – LQR Control

## Overview

This project focuses on the mathematical modelling, simulation and control of a two-wheeled self-balancing robot using Linear Quadratic Regulator (LQR) control.

The objective is to design a state-feedback controller capable of stabilising the robot around its upright equilibrium position following an initial tilt disturbance.

The controller is designed and tested in MATLAB using a state-space representation of the robot.

## Control System

The robot is modelled using five state variables:

$$
\mathbf{x} =
\begin{bmatrix}
\alpha \\
\dot{\alpha} \\
v \\
\theta \\
\dot{\theta}
\end{bmatrix}
$$

where:

| Variable | Description | Unit |
|:---:|:---|:---:|
| $\alpha$ | Robot tilt angle | rad |
| $\dot{\alpha}$ | Tilt angular velocity | rad/s |
| $v$ | Linear velocity | m/s |
| $\theta$ | Robot heading angle | rad |
| $\dot{\theta}$ | Heading angular velocity | rad/s |

The system is represented by the state-space equation:

$$
\dot{\mathbf{x}} = A\mathbf{x} + B\mathbf{u}
$$

An LQR controller is designed using the state-feedback control law:

$$
\mathbf{u} = -K\mathbf{x}
$$

where $K$ is the optimal feedback gain matrix calculated using MATLAB.## Simulation

The controller is tested using an initial pitch disturbance of -10 degrees.

The objective is to observe how the closed-loop system returns to its upright equilibrium position.

![LQR Pitch Response](Images/lqr_pitch_response.png)

## Technologies Used

- MATLAB
- Control System Toolbox
- Linear System Theory
- State-Space Modelling
- Linear Quadratic Regulator (LQR)

## Future Development

The next development stages include:

- Implementing the controller on an ESP32.
- Integrating a BNO085 IMU for orientation estimation.
- Using quadrature wheel encoders for motion estimation.
- Interfacing the controller with DC motors through an L298N motor driver.
- Testing the controller on the physical robot.

## Project Status

**Current stage:** MATLAB modelling, LQR controller design and simulation.

Physical implementation and hardware testing are planned as subsequent stages.
