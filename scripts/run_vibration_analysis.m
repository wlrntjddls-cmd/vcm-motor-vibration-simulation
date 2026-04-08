%% Run Vibration Analysis
% Analyzes the vibration response of the VCM mechanical system
% including SDOF and 2-DOF models.

clear; clc; close all;

%% Load parameters
run('vcm_parameters.m');

%% =========================================
%  SDOF Free Vibration Response
%  =========================================
t = 0:Ts:Tsim;

% Initial displacement, zero velocity
x0 = 0.001;  % 1 mm initial displacement
v0 = 0;

% Analytical solution for underdamped system
wd = wn * sqrt(1 - zeta^2);  % Damped natural frequency
x_free = x0 * exp(-zeta * wn * t) .* ...
    (cos(wd * t) + (zeta * wn / wd) * sin(wd * t));

figure('Name', 'SDOF Free Vibration', 'NumberTitle', 'off', ...
    'Position', [100, 100, 900, 400]);
plot(t * 1000, x_free * 1e6, 'b-', 'LineWidth', 1.5);
hold on;
plot(t * 1000, x0 * exp(-zeta * wn * t) * 1e6, 'r--', 'LineWidth', 1);
plot(t * 1000, -x0 * exp(-zeta * wn * t) * 1e6, 'r--', 'LineWidth', 1);
xlabel('Time [ms]');
ylabel('Displacement [um]');
title(sprintf('SDOF Free Vibration (f_n=%.1f Hz, \\zeta=%.4f)', fn, zeta));
legend('Response', 'Envelope');
grid on;
saveas(gcf, fullfile('..', 'results', 'sdof_free_vibration.png'));

%% =========================================
%  SDOF Forced Vibration - Frequency Sweep
%  =========================================
freq_range = logspace(0, 4, 500);  % 1 Hz to 10 kHz
omega_range = 2 * pi * freq_range;

% Magnitude of X/F transfer function
H_mag = zeros(size(freq_range));
for idx = 1:length(freq_range)
    w = omega_range(idx);
    H = 1 / (k - m * w^2 + 1j * b * w);
    H_mag(idx) = abs(H);
end

figure('Name', 'SDOF Frequency Response', 'NumberTitle', 'off', ...
    'Position', [100, 100, 900, 500]);

subplot(2, 1, 1);
loglog(freq_range, H_mag * 1e6, 'b-', 'LineWidth', 1.5);
xlabel('Frequency [Hz]');
ylabel('|X/F| [um/N]');
title('SDOF Mechanical Frequency Response');
grid on;
xline(fn, 'r--', sprintf('f_n = %.1f Hz', fn), 'LineWidth', 1);

% Phase
H_phase = zeros(size(freq_range));
for idx = 1:length(freq_range)
    w = omega_range(idx);
    H = 1 / (k - m * w^2 + 1j * b * w);
    H_phase(idx) = angle(H) * 180 / pi;
end

subplot(2, 1, 2);
semilogx(freq_range, H_phase, 'b-', 'LineWidth', 1.5);
xlabel('Frequency [Hz]');
ylabel('Phase [deg]');
grid on;
xline(fn, 'r--', sprintf('f_n = %.1f Hz', fn), 'LineWidth', 1);

saveas(gcf, fullfile('..', 'results', 'sdof_frequency_response.png'));

%% =========================================
%  2-DOF Vibration Analysis
%  =========================================
% Natural frequencies and mode shapes
[V_modes, D_modes] = eig(M_mat \ K_mat);
w_nat = sqrt(diag(D_modes));
f_nat = w_nat / (2 * pi);

fprintf('\n=== 2-DOF System Analysis ===\n');
fprintf('Mode 1: %.2f Hz\n', f_nat(1));
fprintf('Mode 2: %.2f Hz\n', f_nat(2));
fprintf('Mode shapes:\n');
disp(V_modes);

% 2-DOF frequency response (force on mass 1, observe mass 1)
H11 = zeros(size(freq_range));
H12 = zeros(size(freq_range));

for idx = 1:length(freq_range)
    w = omega_range(idx);
    Z = K_mat - w^2 * M_mat + 1j * w * B_mat;
    H_matrix = inv(Z);
    H11(idx) = abs(H_matrix(1,1));
    H12(idx) = abs(H_matrix(2,1));
end

figure('Name', '2-DOF Frequency Response', 'NumberTitle', 'off', ...
    'Position', [100, 100, 900, 500]);

loglog(freq_range, H11 * 1e6, 'b-', 'LineWidth', 1.5);
hold on;
loglog(freq_range, H12 * 1e6, 'r-', 'LineWidth', 1.5);
xlabel('Frequency [Hz]');
ylabel('|X/F| [um/N]');
title('2-DOF Frequency Response');
legend('H_{11} (Drive point)', 'H_{21} (Transfer)', 'Location', 'best');
grid on;
for i = 1:length(f_nat)
    xline(f_nat(i), 'k--', sprintf('f_%d = %.1f Hz', i, f_nat(i)), 'LineWidth', 1);
end

saveas(gcf, fullfile('..', 'results', '2dof_frequency_response.png'));

%% =========================================
%  Time-domain disturbance response
%  =========================================
% State-space for SDOF with disturbance input
A_sdof = [0, 1; -k/m, -b/m];
B_sdof = [0; 1/m];
C_sdof = [1, 0; 0, 1];
D_sdof = [0; 0];

sys_sdof = ss(A_sdof, B_sdof, C_sdof, D_sdof);

% Sinusoidal disturbance at resonance
F_resonance = F_dist_amp * sin(wn * t);
[y_res, ~] = lsim(sys_sdof, F_resonance, t);

% Sinusoidal disturbance at off-resonance
F_off = F_dist_amp * sin(2 * pi * 50 * t);
[y_off, ~] = lsim(sys_sdof, F_off, t);

figure('Name', 'Disturbance Response Comparison', 'NumberTitle', 'off', ...
    'Position', [100, 100, 900, 500]);

subplot(2, 1, 1);
plot(t * 1000, y_res(:,1) * 1e6, 'b-', 'LineWidth', 1.5);
xlabel('Time [ms]');
ylabel('Displacement [um]');
title(sprintf('Response at Resonance (f = %.1f Hz)', fn));
grid on;

subplot(2, 1, 2);
plot(t * 1000, y_off(:,1) * 1e6, 'r-', 'LineWidth', 1.5);
xlabel('Time [ms]');
ylabel('Displacement [um]');
title('Response at Off-Resonance (f = 50 Hz)');
grid on;

saveas(gcf, fullfile('..', 'results', 'disturbance_comparison.png'));

fprintf('\nVibration analysis complete. Results saved to results/ folder.\n');
