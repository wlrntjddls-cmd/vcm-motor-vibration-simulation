%% Run Full VCM System Simulation (Motor + Controller + Vibration)
% Simulates the closed-loop VCM positioning system with
% PID controller and external vibration disturbance.

clear; clc; close all;

%% Load parameters
run('vcm_parameters.m');

%% =========================================
%  System Setup
%  =========================================
% VCM Plant state-space
A_plant = [-R/L,   -Ke/L,  0;
            Kf/m,  -b/m,  -k/m;
            0,      1,     0];

B_plant = [1/L, 0;    % [Voltage, Disturbance_Force]
           0,   1/m;
           0,   0];

C_plant = [0, 0, 1];  % Position output
D_plant = [0, 0];

plant = ss(A_plant, B_plant, C_plant, D_plant);
plant.InputName  = {'Voltage', 'F_dist'};
plant.OutputName = {'Position'};

%% =========================================
%  PID Controller Design
%  =========================================
Kp = 500;
Ki = 1000;
Kd = 1.0;
Tf = 1e-4;  % Derivative filter time constant

pid_ctrl = pid(Kp, Ki, Kd, Tf);
pid_ctrl.InputName  = 'Error';
pid_ctrl.OutputName = 'Voltage';

fprintf('PID Controller: Kp=%.0f, Ki=%.0f, Kd=%.1f\n', Kp, Ki, Kd);

%% =========================================
%  Closed-Loop System
%  =========================================
% Extract single-input plant for control (voltage input only)
plant_ctrl = ss(A_plant, B_plant(:,1), C_plant, D_plant(:,1));

% Closed-loop transfer function
sys_cl = feedback(pid_ctrl * plant_ctrl, 1);

% Disturbance to output (closed-loop)
plant_dist = ss(A_plant, B_plant(:,2), C_plant, D_plant(:,2));
S = feedback(1, pid_ctrl * plant_ctrl);  % Sensitivity
sys_dist = S * plant_dist;

%% =========================================
%  Step Response (Position Tracking)
%  =========================================
t = 0:Ts:Tsim;
x_ref = 0.001;  % 1 mm step

[y_step, t_step] = step(sys_cl * x_ref, t);

figure('Name', 'Closed-Loop Step Response', 'NumberTitle', 'off', ...
    'Position', [100, 100, 900, 700]);

subplot(2, 1, 1);
plot(t_step * 1000, y_step * 1e6, 'b-', 'LineWidth', 1.5);
hold on;
plot([0 Tsim*1000], [x_ref x_ref] * 1e6, 'r--', 'LineWidth', 1);
xlabel('Time [ms]');
ylabel('Position [um]');
title('Closed-Loop Position Step Response');
legend('Response', 'Reference', 'Location', 'best');
grid on;

% Compute performance metrics
info = stepinfo(sys_cl);
fprintf('\n=== Step Response Metrics ===\n');
fprintf('Rise Time:       %.4f ms\n', info.RiseTime * 1000);
fprintf('Settling Time:   %.4f ms\n', info.SettlingTime * 1000);
fprintf('Overshoot:       %.2f %%\n', info.Overshoot);
fprintf('Steady-State:    %.6f um\n', dcgain(sys_cl) * x_ref * 1e6);
fprintf('============================\n');

%% =========================================
%  Disturbance Rejection
%  =========================================
% Sinusoidal disturbance at resonance
F_dist_signal = F_dist_amp * sin(wn * t);
[y_dist, t_dist] = lsim(sys_dist, F_dist_signal, t);

subplot(2, 1, 2);
plot(t_dist * 1000, y_dist * 1e6, 'b-', 'LineWidth', 1.5);
xlabel('Time [ms]');
ylabel('Position Error [um]');
title(sprintf('Disturbance Rejection (F=%.3f N @ %.1f Hz)', F_dist_amp, fn));
grid on;

sgtitle('VCM Full System - PID Controlled');
saveas(gcf, fullfile('..', 'results', 'full_system_response.png'));

%% =========================================
%  Combined: Tracking + Disturbance
%  =========================================
% Reference step
u_ref = x_ref * ones(size(t));
u_ref(t < 0.005) = 0;

% Simulate both inputs
y_track = lsim(sys_cl, u_ref, t);
y_combined = y_track + y_dist;

figure('Name', 'Combined Response', 'NumberTitle', 'off', ...
    'Position', [100, 100, 900, 500]);

plot(t * 1000, u_ref * 1e6, 'r--', 'LineWidth', 1);
hold on;
plot(t * 1000, y_track * 1e6, 'b-', 'LineWidth', 1.5);
plot(t * 1000, y_combined * 1e6, 'g-', 'LineWidth', 1.2);
xlabel('Time [ms]');
ylabel('Position [um]');
title('Position Tracking with Vibration Disturbance');
legend('Reference', 'Without Disturbance', 'With Disturbance', 'Location', 'best');
grid on;

saveas(gcf, fullfile('..', 'results', 'combined_response.png'));

%% =========================================
%  Frequency Domain Analysis
%  =========================================
figure('Name', 'Sensitivity & Complementary Sensitivity', 'NumberTitle', 'off', ...
    'Position', [100, 100, 900, 500]);

% Sensitivity function (disturbance rejection)
T = feedback(pid_ctrl * plant_ctrl, 1);  % Complementary sensitivity

subplot(1, 2, 1);
bodemag(S, T);
legend('S (Sensitivity)', 'T (Comp. Sensitivity)');
title('Sensitivity Functions');
grid on;

% Loop gain
L_gain = pid_ctrl * plant_ctrl;
subplot(1, 2, 2);
margin(L_gain);
title('Loop Gain');

saveas(gcf, fullfile('..', 'results', 'frequency_analysis.png'));

%% Print stability margins
[Gm, Pm, Wgm, Wpm] = margin(L_gain);
fprintf('\n=== Stability Margins ===\n');
fprintf('Gain Margin:  %.2f dB @ %.2f Hz\n', 20*log10(Gm), Wgm/(2*pi));
fprintf('Phase Margin: %.2f deg @ %.2f Hz\n', Pm, Wpm/(2*pi));
fprintf('=========================\n');

fprintf('\nFull system simulation complete. Results saved to results/ folder.\n');
