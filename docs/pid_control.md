# PID Control for VCM Position System

## Overview

The VCM position control uses a PID (Proportional-Integral-Derivative) controller in a closed-loop feedback configuration to achieve precise position tracking and vibration disturbance rejection.

## Control Architecture

```
              +-------+     +-----+     +-----------+
  x_ref --->  | Error | --> | PID | --> | VCM Plant | --+--> x(t)
              | Sum   |     +-----+     +-----------+  |
              +-------+                                |
                  ^                                    |
                  |            Feedback                |
                  +------------------------------------+
```

## PID Controller

The continuous-time PID controller is:

```
u(t) = Kp * e(t) + Ki * integral(e) + Kd * de/dt
```

With derivative filter (to limit high-frequency gain):

```
C(s) = Kp + Ki/s + Kd*s / (Tf*s + 1)
```

Where:
- `Kp`: Proportional gain - drives error toward zero
- `Ki`: Integral gain - eliminates steady-state error
- `Kd`: Derivative gain - provides damping, reduces overshoot
- `Tf`: Derivative filter time constant (prevents noise amplification)

## Tuning Presets

| Preset       | Kp   | Ki   | Kd  | Use Case                          |
|--------------|------|------|-----|-----------------------------------|
| Conservative | 20000  | 100000  | 20  | Low overshoot, slower settling    |
| Moderate     | 50000  | 500000  | 50  | Balanced performance (default)    |
| Aggressive   | 150000 | 2000000 | 100 | Fast tracking, higher overshoot   |

## Tuning Methods

### 1. Manual Gain Sweep
Vary each gain independently while holding others constant to understand the effect:
- **Kp increase**: Faster response, more overshoot, may become unstable
- **Ki increase**: Reduces steady-state error, may cause oscillation
- **Kd increase**: Reduces overshoot, sensitive to noise

### 2. Ziegler-Nichols Method
1. Set Ki=0, Kd=0
2. Increase Kp until sustained oscillation (ultimate gain Ku, period Tu)
3. Apply Z-N formulas:
   - `Kp = 0.6 * Ku`
   - `Ki = Kp / (0.5 * Tu)`
   - `Kd = Kp * 0.125 * Tu`

### 3. MATLAB pidtune
Automated tuning targeting a specific crossover frequency:
```matlab
opts = pidtuneOptions('CrossoverFrequency', 1000);
[C, info] = pidtune(G_plant, 'pidf', opts);
```

## Performance Metrics

- **Rise Time (Tr)**: Time to reach 10%-90% of final value
- **Settling Time (Ts)**: Time to stay within 2% of final value
- **Overshoot (OS)**: Peak deviation above reference (%)
- **Steady-State Error (ess)**: Final tracking error
- **Gain Margin (GM)**: How much gain increase before instability [dB]
- **Phase Margin (PM)**: How much phase lag before instability [deg]

## Disturbance Rejection

The sensitivity function S(s) = 1/(1 + C(s)*G(s)) determines how well the controller rejects disturbances. Lower |S(jw)| at a frequency means better rejection at that frequency.

Key trade-off: Increasing bandwidth improves disturbance rejection at low frequencies but amplifies high-frequency noise (Bode sensitivity integral / waterbed effect).

## Running the Analysis

```matlab
cd scripts
run('pid_tuning_analysis.m')
```

This generates:
- `results/pid_gain_sweep.png` - Individual gain sensitivity plots
- `results/pid_preset_comparison.png` - Preset step response & Bode comparison
- `results/pid_tuning_comparison.png` - Manual vs Z-N vs pidtune
- `results/pid_disturbance_rejection.png` - Disturbance rejection comparison
