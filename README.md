
# ESP32 DC Motor PID Control and Fault Monitoring System

![ESP32](https://img.shields.io/badge/Platform-ESP32-blue)
![C++](https://img.shields.io/badge/Language-C%2B%2B-blue)
![MATLAB](https://img.shields.io/badge/MATLAB-Control%20Systems-orange)
![Python](https://img.shields.io/badge/Python-Simulation-green)
![Status](https://img.shields.io/badge/Validation-Simulation-success)

## Project Overview

An embedded systems engineering project focused on closed-loop DC motor speed regulation using Proportional-Integral-Derivative (PID) control, PWM actuation and rotary encoder feedback.

The project combines ESP32-targeted embedded firmware with MATLAB and Python simulations to investigate motor speed regulation, disturbance rejection, controller behaviour and fault monitoring.

## Project Objectives

- Develop a closed-loop motor speed control algorithm.
- Implement PID-based PWM regulation.
- Design interrupt-driven rotary encoder feedback.
- Investigate motor response under changing speed commands.
- Evaluate controller behaviour under simulated load disturbances.
- Implement tracking-error monitoring.
- Develop ADC acquisition and UART telemetry functionality.

## System Architecture

```mermaid
flowchart TD
    A[Speed Setpoint] --> B[Error Calculation]
    B --> C[PID Controller]
    C --> D[PWM Output]
    D --> E[Motor Driver]
    E --> F[DC Motor]
    F --> G[Rotary Encoder]
    G --> H[Speed Calculation]
    H --> B
    H --> I[Tracking Error Monitoring]
    F --> J[Voltage and Current Sensing]
    J --> K[ADC Acquisition]
    K --> L[UART Telemetry]
    H --> L
```

The architecture represents the intended embedded implementation. The motor dynamics and controller behaviour are evaluated using a mathematical simulation.

## Technologies Used

| Technology | Application |
|---|---|
| ESP32 | Embedded controller target |
| Embedded C/C++ | Firmware development |
| MATLAB | Control system modelling |
| Python | Simulation and numerical analysis |
| NumPy | Numerical computation |
| Matplotlib | Performance visualisation |
| PWM | Motor speed regulation |
| Rotary Encoder | Speed feedback architecture |
| ADC | Electrical telemetry acquisition |
| UART | Serial communication |
| Git and GitHub | Version control |

## PID Control Algorithm

The controller calculates the difference between the requested motor speed and the measured or modelled speed.

$$
e(t) = r(t) - y(t)
$$

The PID controller output is calculated using:

$$
u(t) = K_p e(t) + K_i \int_0^t e(\tau)d\tau + K_d \frac{de(t)}{dt}
$$

Where:

- Kp: Proportional gain
- Ki: Integral gain
- Kd: Derivative gain
- e(t): Speed tracking error
- u(t): Controller output

The simulation incorporates PWM saturation and conditional integral anti-windup to manage controller output limitations.

## Simulation Configuration

| Parameter | Value |
|---|---|
| Simulation duration | 12 seconds |
| Control interval | 50 ms |
| Proportional gain | 0.0012 |
| Integral gain | 0.003 |
| Derivative gain | 0.00005 |
| Motor time constant | 0.35 seconds |
| Model maximum speed | 1800 RPM |
| PWM duty cycle | 0–100% |
| Load disturbance | 140 RPM equivalent |

The parameters are illustrative and are used to investigate closed-loop controller behaviour.

## Simulation Test Scenarios

| Time | Test condition |
|---|---|
| 0–2 seconds | Initial 800 RPM setpoint |
| 2–6 seconds | Increased setpoint to 1200 RPM |
| 4–5 seconds | Applied load disturbance |
| 6–10 seconds | Reduced setpoint to 900 RPM |
| 10–12 seconds | Zero-speed command |

## Simulation Results

### Motor Speed Response

![Motor Speed Response](results/motor_speed_response.png)

The simulation illustrates motor speed tracking, transient response, disturbance rejection and deceleration following a zero-speed command.

### PWM Controller Response

![PWM Response](results/pwm_response.png)

The PWM response illustrates how the controller adjusts its output in response to changes in speed demand and simulated load conditions.

### Generated Dataset

The simulation generates a CSV dataset containing:

- Simulation time
- Target motor speed
- Modelled motor speed
- PWM duty cycle
- Applied load disturbance
- Tracking-error warning status

[View Simulation Dataset](results/motor_response.csv)

## Fault Monitoring

The simulation implements a rule-based tracking-error monitoring mechanism.

A tracking warning is generated when the speed error exceeds 100 RPM continuously for approximately 0.5 seconds while a non-zero speed is requested.

The embedded firmware also provides an architecture for voltage and current acquisition through ADC inputs and serial telemetry through UART.

These features provide a foundation for future condition monitoring and predictive maintenance development.

## Repository Structure

```text
ESP32-PID-Motor-Control-System/
|
|-- firmware/
|   |-- motor_pid_fault_monitor/
|       |-- motor_pid_fault_monitor.ino
|
|-- MATLAB/
|   |-- simulate_pid_motor.m
|
|-- results/
|   |-- motor_response.csv
|   |-- motor_speed_response.png
|   |-- pwm_response.png
|
|-- simulate.py
|-- README.md
```

## Running the Python Simulation

Clone the repository:

```bash
git clone https://github.com/obagregory/ESP32-PID-Motor-Control-System.git
cd ESP32-PID-Motor-Control-System
```

Install the required dependencies:

```bash
pip install numpy matplotlib
```

Run the simulation:

```bash
python simulate.py
```

The script generates the simulation dataset and performance graphs inside the results directory.

## Running the MATLAB Simulation

1. Open MATLAB.
2. Navigate to the MATLAB directory.
3. Open simulate_pid_motor.m.
4. Run the script.
5. Review the generated plots and CSV dataset.

## Verification and Validation

The Python reference simulation was executed with basic automated checks for:

- PWM output remaining within permitted bounds.
- Zero PWM output following the stop command.
- Finite simulated motor speed values.

The MATLAB implementation and ESP32 firmware are included for further development and independent verification.

The generated results represent a mathematical motor model rather than physical motor measurements.

## Future Development

- Physical ESP32 and DC motor integration.
- Experimental PID tuning.
- Encoder and electrical sensor calibration.
- Motor stall and overcurrent protection.
- Hardware-in-the-loop testing.
- Machine learning-based fault classification.
- Real-time motor monitoring dashboard.

## Engineering Skills Demonstrated

- Embedded firmware development
- Closed-loop control systems
- PID controller implementation
- Interrupt-based programming
- PWM motor control
- ADC signal acquisition
- UART communication
- Mathematical modelling
- Numerical simulation
- Engineering data analysis
- Technical documentation
- Version control

## Application Areas

- Industrial automation
- Robotics
- Embedded motor control
- Manufacturing systems
- Intelligent condition monitoring
- Predictive maintenance

## Author

Gregory Oba

BEng Electronics and Computer Engineering

University of Northampton

GitHub: https://github.com/obagregory
