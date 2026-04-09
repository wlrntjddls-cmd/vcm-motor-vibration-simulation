%% VCM Motor & Vibration Simulation Parameters
% This script defines all physical parameters for the VCM motor
% and mechanical vibration system.
%
% Usage: Run this script before any simulation to load parameters
%        into the MATLAB workspace.

%% =========================================
%  Electrical Parameters (Voice Coil)
%  =========================================
R  = 5.0;        % Coil resistance [Ohm]
L  = 0.5e-3;     % Coil inductance [H] (0.5 mH)
Ke = 0.1;        % Back-EMF constant [V/(m/s)]
Kf = 0.1;        % Force constant [N/A] (= Ke for ideal motor)

%% =========================================
%  Mechanical Parameters
%  =========================================
m  = 0.005;      % Moving mass [kg] (5 grams)
b  = 0.1;        % Viscous damping coefficient [N*s/m]
k  = 50;         % Spring stiffness [N/m]

%% =========================================
%  Derived Parameters
%  =========================================
wn   = sqrt(k / m);            % Natural frequency [rad/s]
fn   = wn / (2 * pi);          % Natural frequency [Hz]
zeta = b / (2 * sqrt(k * m));  % Damping ratio [-]

fprintf('=== VCM Motor Parameters ===\n');
fprintf('Natural frequency:  %.2f Hz (%.2f rad/s)\n', fn, wn);
fprintf('Damping ratio:      %.4f\n', zeta);
fprintf('Electrical time constant: %.4f ms\n', L/R * 1000);
fprintf('============================\n');

%% =========================================
%  Simulation Parameters
%  =========================================
Ts    = 1e-5;     % Simulation time step [s]
Tsim  = 0.5;      % Total simulation time [s]
V_in  = 5.0;      % Input voltage step amplitude [V]

%% =========================================
%  Vibration Disturbance Parameters
%  =========================================
F_dist_amp  = 0.01;    % Disturbance force amplitude [N]
F_dist_freq = 100;     % Disturbance frequency [Hz]

%% =========================================
%  Multi-DOF Vibration Parameters
%  =========================================
% 2-DOF system: VCM coil (mass1) + load (mass2)
m1 = m;           % VCM moving mass [kg]
m2 = 0.003;       % Load mass [kg] (3 grams)
k1 = k;           % Primary spring stiffness [N/m]
k2 = 100;         % Coupling spring stiffness [N/m]
b1 = b;           % Primary damping [N*s/m]
b2 = 0.05;        % Secondary damping [N*s/m]

% Mass, stiffness, and damping matrices for 2-DOF system
M_mat = [m1, 0; 0, m2];
K_mat = [k1+k2, -k2; -k2, k2];
B_mat = [b1+b2, -b2; -b2, b2];

% Eigenvalue analysis for 2-DOF system
eigenvalues = eig(M_mat \ K_mat);
natural_freqs_2dof = sqrt(eigenvalues) / (2*pi);
fprintf('2-DOF Natural frequencies: %.2f Hz, %.2f Hz\n', ...
    natural_freqs_2dof(1), natural_freqs_2dof(2));

%% =========================================
%  Transfer Function Representation
%  =========================================
% Mechanical TF: X(s)/F(s) = 1/(ms^2 + bs + k)
num_mech = 1;
den_mech = [m, b, k];

fprintf('\nMechanical Transfer Function X(s)/F(s):\n');
fprintf('  G(s) = 1 / (%.4f s^2 + %.4f s + %.4f)\n', m, b, k);

%% =========================================
%  PID Controller Parameters
%  =========================================
% Plant DC gain = Kf/(R*k) = 4e-4 m/V (2.5V for 1mm positioning)
Kp = 5000;        % Proportional gain
Ki = 50000;       % Integral gain
Kd = 20;          % Derivative gain
Tf = 1e-4;        % Derivative filter time constant [s]
N_filter = 1/Tf;  % Derivative filter coefficient

% PID tuning sets for comparison
pid_sets = struct( ...
    'Conservative', struct('Kp', 2000,  'Ki', 10000,  'Kd', 10), ...
    'Moderate',     struct('Kp', 5000,  'Ki', 50000,  'Kd', 20), ...
    'Aggressive',   struct('Kp', 15000, 'Ki', 200000, 'Kd', 50));

% Reference command
x_ref = 0.001;    % Position reference [m] (1 mm)

fprintf('\nPID Gains: Kp=%.0f, Ki=%.0f, Kd=%.1f\n', Kp, Ki, Kd);

%% =========================================
%  State-Space Matrices (for manual simulation)
%  =========================================
% Plant: state = [current; velocity; position]
A_plant = [-R/L,   -Ke/L,  0;
            Kf/m,  -b/m,  -k/m;
            0,      1,     0];

B_plant_v = [1/L; 0; 0];       % Voltage input
B_plant_d = [0; 1/m; 0];       % Disturbance force input
C_plant   = [0, 0, 1];         % Position output

fprintf('Parameters loaded successfully.\n');
