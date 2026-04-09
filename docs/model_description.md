# Simulink Model Descriptions

## 1. VCM Motor Model (`vcm_motor_model.slx`)

### Purpose
Simulates the open-loop VCM electromechanical system response to a voltage step input.

### Architecture
- **Electrical loop**: Voltage input -> Sum (V - Ri - Ke*v) -> 1/L -> Integrator (current)
- **Mechanical loop**: Kf*i -> Sum (F - bv - kx) -> 1/m -> Integrator (velocity) -> Integrator (position)
- **Back-EMF feedback**: Velocity -> Ke gain -> subtracted from electrical sum

### Outputs
- Coil current i(t)
- Velocity v(t)
- Position x(t)

## 2. Vibration Model (`vcm_vibration_model.slx`)

### Purpose
Analyzes the mechanical vibration response under various disturbance types.

### Architecture
- **Disturbance sources**: Sinusoidal, Step, Band-limited white noise
- **Source selector**: Multiport switch to choose disturbance type
- **SDOF subsystem**: Mass-spring-damper with configurable parameters

### Disturbance Types
1. Sinusoidal: Models periodic vibrations (e.g., from rotating machinery)
2. Step/Impulse: Models sudden shock disturbances
3. Random: Models broadband environmental vibrations

## 3. Full System Model (`vcm_full_system.slx`)

### Purpose
Closed-loop position control with vibration disturbance rejection.

### Architecture
- **Reference input**: Step position command
- **PID controller**: Proportional + Integral + Derivative control
- **VCM Plant subsystem**: Full electromechanical model with disturbance input
- **Feedback loop**: Position measurement fed back to error sum

### Controller Tuning
Default PID gains: Kp=50000, Ki=500000, Kd=50
These are tuned for the default VCM parameters and may need adjustment for different motor specifications.
