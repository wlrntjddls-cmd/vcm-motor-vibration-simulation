# VCM Motor & Vibration Simulation (MATLAB Simulink)

## Overview

This project provides a MATLAB/Simulink-based simulation of a **Voice Coil Motor (VCM)** and its associated **mechanical vibration dynamics**. VCMs are widely used in hard disk drive (HDD) actuators, autofocus camera modules, and precision positioning systems.

## Project Structure

```
vcm-motor-vibration-simulation/
├── models/
│   ├── vcm_motor_model.slx          # Main VCM motor Simulink model
│   ├── vcm_vibration_model.slx      # Vibration analysis Simulink model
│   └── vcm_full_system.slx          # Combined motor + vibration model
├── scripts/
│   ├── vcm_parameters.m             # Motor, mechanical & PID parameters
│   ├── run_vcm_simulation.m         # Run VCM motor simulation
│   ├── run_vibration_analysis.m     # Run vibration analysis
│   ├── run_full_system.m            # Run full system simulation
│   ├── pid_tuning_analysis.m        # PID tuning comparison & analysis
│   ├── build_vcm_motor_model.m      # Programmatically build VCM Simulink model
│   ├── build_vibration_model.m      # Programmatically build vibration model
│   └── build_full_system_model.m    # Programmatically build full system model
├── results/
│   └── .gitkeep
├── docs/
│   ├── vcm_theory.md                # VCM motor theory & equations
│   ├── model_description.md         # Simulink model description
│   └── pid_control.md               # PID controller design & tuning guide
├── LICENSE
└── README.md
```

## VCM Motor Model

The VCM is modeled using the following governing equations:

### Electrical Domain
```
V(t) = R * i(t) + L * di/dt + Ke * v(t)
```

### Mechanical Domain
```
F(t) = Kf * i(t)
F(t) = m * a(t) + b * v(t) + k * x(t)
```

Where:
- `V(t)`: Applied voltage
- `i(t)`: Coil current
- `R`: Coil resistance
- `L`: Coil inductance
- `Ke`: Back-EMF constant
- `Kf`: Force constant
- `m`: Moving mass
- `b`: Damping coefficient
- `k`: Spring stiffness
- `x(t)`, `v(t)`, `a(t)`: Position, velocity, acceleration

## Vibration Model

The vibration model includes:
- **Single degree-of-freedom (SDOF)** mass-spring-damper system
- **Multi-DOF** system with coupled modes
- **Frequency response** analysis (Bode plots)
- **External disturbance** injection (sinusoidal, random, impulse)

## PID Position Control

The project includes a complete PID control system for VCM position tracking:

### Tuning Presets

| Preset       | Kp   | Ki   | Kd  | Description                     |
|--------------|------|------|-----|---------------------------------|
| Conservative | 20000  | 100000  | 20  | Low overshoot, slower response  |
| Moderate     | 50000  | 500000  | 50  | Balanced (default)              |
| Aggressive   | 150000 | 2000000 | 100 | Fast tracking, more overshoot   |

### Analysis Features
- **Gain sensitivity sweep**: Kp, Ki, Kd independent sweeps with step response
- **Ziegler-Nichols tuning**: Automatic ultimate gain detection
- **MATLAB pidtune**: Auto-tuning at multiple bandwidth targets
- **Disturbance rejection**: Open-loop vs closed-loop comparison
- **Robustness analysis**: Gain/phase margin computation

Run PID analysis:
```matlab
run('scripts/pid_tuning_analysis.m')
```

See [docs/pid_control.md](docs/pid_control.md) for detailed theory and tuning guide.

## Requirements

- MATLAB R2020b or later
- Simulink
- Simscape (optional, for physical modeling)
- Control System Toolbox (for frequency analysis)

## Quick Start

1. Clone this repository
2. Open MATLAB and navigate to the project folder
3. Run parameter initialization:
   ```matlab
   run('scripts/vcm_parameters.m')
   ```
4. Build Simulink models programmatically:
   ```matlab
   run('scripts/build_vcm_motor_model.m')
   run('scripts/build_vibration_model.m')
   run('scripts/build_full_system_model.m')
   ```
5. Run simulations:
   ```matlab
   run('scripts/run_vcm_simulation.m')
   run('scripts/run_vibration_analysis.m')
   run('scripts/run_full_system.m')
   ```

## License

MIT License - see [LICENSE](LICENSE) for details.
