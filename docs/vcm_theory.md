# VCM Motor Theory & Governing Equations

## Voice Coil Motor (VCM) Principle

A Voice Coil Motor is a direct-drive electromagnetic actuator that converts electrical energy into linear mechanical motion using the Lorentz force principle. A current-carrying coil in a permanent magnetic field experiences a force proportional to the current.

## Governing Equations

### Electrical Domain

The coil circuit is modeled as:

```
V(t) = R * i(t) + L * di(t)/dt + V_emf(t)
```

Where the back-EMF is:
```
V_emf(t) = Ke * v(t)
```

- V(t): Applied voltage [V]
- R: Coil resistance [Ohm]
- L: Coil inductance [H]
- i(t): Coil current [A]
- Ke: Back-EMF constant [V*s/m]
- v(t): Coil velocity [m/s]

### Mechanical Domain

The Lorentz force drives the mechanical system:

```
F(t) = Kf * i(t)
```

Newton's second law for the moving mass:

```
m * a(t) = F(t) - b * v(t) - k * x(t) + F_ext(t)
```

- Kf: Force constant [N/A]
- m: Moving mass [kg]
- b: Damping coefficient [N*s/m]
- k: Spring stiffness [N/m]
- x(t): Position [m]
- F_ext(t): External force/disturbance [N]

### Coupling

For an ideal VCM: `Kf = Ke` (motor constant reciprocity)

## State-Space Representation

State vector: **x** = [i, v, p]^T

```
d/dt [i]   [-R/L  -Ke/L   0 ] [i]   [1/L]       [0  ]
     [v] = [ Kf/m  -b/m  -k/m] [v] + [ 0 ] V(t) + [1/m] F_ext(t)
     [p]   [ 0      1     0  ] [p]   [ 0 ]       [0  ]
```

## Transfer Functions

### Mechanical: X(s)/F(s)
```
G_mech(s) = 1 / (m*s^2 + b*s + k)
```

### Full system: X(s)/V(s)
```
G(s) = Kf / (L*m*s^3 + (R*m + L*b)*s^2 + (R*b + L*k + Ke*Kf)*s + R*k)
```

## Natural Frequency and Damping

- Natural frequency: `wn = sqrt(k/m)` [rad/s]
- Damping ratio: `zeta = b / (2*sqrt(k*m))`
- Damped natural frequency: `wd = wn * sqrt(1 - zeta^2)` [rad/s]

## Vibration Modes (2-DOF System)

For a coupled 2-DOF system (VCM + load):

```
[m1  0 ] [x1'']   [b1+b2  -b2] [x1']   [k1+k2  -k2] [x1]   [F1]
[0   m2] [x2''] + [-b2    b2 ] [x2'] + [-k2     k2 ] [x2] = [F2]
```

Natural frequencies are found from: `det(K - w^2 * M) = 0`
