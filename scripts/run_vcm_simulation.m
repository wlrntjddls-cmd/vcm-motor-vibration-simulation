%% Run VCM Motor Simulation
% This script runs the VCM motor model and generates analysis plots.
% Uses only base MATLAB (no Control System Toolbox required).

clear; clc; close all;

%% Load parameters
run('vcm_parameters.m');

%% =========================================
%  State-Space Simulation (ode45)
%  =========================================
% State vector: x = [i; v; p] (current, velocity, position)
% dx/dt = A*x + B*u

t_span = [0, Tsim];
x0 = [0; 0; 0];  % Initial state

% ODE function with step input at t=1ms
odefun = @(t, x) A_plant * x + B_plant_v * V_in * (t >= 0.001);

[t_out, y_out] = ode45(odefun, t_span, x0);

i_out = y_out(:, 1);
v_out = y_out(:, 2);
x_out = y_out(:, 3);

%% =========================================
%  Plot Results
%  =========================================
figure('Name', 'VCM Motor Step Response', 'NumberTitle', 'off', ...
    'Position', [100, 100, 900, 700]);

% Current
subplot(3, 1, 1);
plot(t_out * 1000, i_out * 1000, 'b-', 'LineWidth', 1.5);
xlabel('Time [ms]');
ylabel('Current [mA]');
title('Coil Current Response');
grid on;

% Velocity
subplot(3, 1, 2);
plot(t_out * 1000, v_out * 1000, 'r-', 'LineWidth', 1.5);
xlabel('Time [ms]');
ylabel('Velocity [mm/s]');
title('VCM Velocity Response');
grid on;

% Position
subplot(3, 1, 3);
plot(t_out * 1000, x_out * 1e6, 'g-', 'LineWidth', 1.5);
xlabel('Time [ms]');
ylabel('Position [\mum]');
title('VCM Position Response');
grid on;

sgtitle(sprintf('VCM Motor Step Response (V_{in} = %.1f V)', V_in));

% Save figure
saveas(gcf, fullfile('..', 'results', 'vcm_step_response.png'));
fprintf('Step response plot saved.\n');

%% =========================================
%  Frequency Response (Manual Bode Plot)
%  =========================================
% Full system TF: X(s)/V(s)
% Numerator: Kf / L
% Denominator from state-space: det(sI - A)
% G(s) = C * (sI - A)^-1 * B

freq_range = logspace(0, 5, 1000);  % 1 Hz to 100 kHz
omega = 2 * pi * freq_range;
mag_db = zeros(size(omega));
phase_deg = zeros(size(omega));

for idx = 1:length(omega)
    jw = 1j * omega(idx);
    G_jw = C_plant * ((jw * eye(3) - A_plant) \ B_plant_v);
    mag_db(idx) = 20 * log10(abs(G_jw));
    phase_deg(idx) = angle(G_jw) * 180 / pi;
end

figure('Name', 'VCM Bode Plot', 'NumberTitle', 'off', ...
    'Position', [100, 100, 800, 600]);

subplot(2, 1, 1);
semilogx(freq_range, mag_db, 'b-', 'LineWidth', 1.5);
xlabel('Frequency [Hz]');
ylabel('Magnitude [dB]');
title('VCM Position/Voltage Frequency Response');
grid on;

subplot(2, 1, 2);
semilogx(freq_range, phase_deg, 'b-', 'LineWidth', 1.5);
xlabel('Frequency [Hz]');
ylabel('Phase [deg]');
grid on;

sgtitle('VCM Bode Plot (X/V)');
saveas(gcf, fullfile('..', 'results', 'vcm_bode_plot.png'));
fprintf('Bode plot saved.\n');

%% =========================================
%  Pole-Zero Map
%  =========================================
poles = eig(A_plant);

figure('Name', 'VCM Pole-Zero Map', 'NumberTitle', 'off', ...
    'Position', [100, 100, 600, 500]);

plot(real(poles), imag(poles), 'bx', 'MarkerSize', 12, 'LineWidth', 2);
hold on;
xline(0, 'k--');
yline(0, 'k--');
xlabel('Real');
ylabel('Imaginary');
title('VCM System Pole Map');
grid on;
axis equal;

% Annotate poles
for idx = 1:length(poles)
    text(real(poles(idx)) + 50, imag(poles(idx)) + 5, ...
        sprintf('  %.1f%+.1fj', real(poles(idx)), imag(poles(idx))), ...
        'FontSize', 9);
end

saveas(gcf, fullfile('..', 'results', 'vcm_pole_zero.png'));
fprintf('Pole-zero map saved.\n');

%% Print system info
fprintf('\n=== System Analysis ===\n');
fprintf('Poles:\n');
for idx = 1:length(poles)
    fprintf('  p%d = %.4f %+.4fj\n', idx, real(poles(idx)), imag(poles(idx)));
end
% DC gain: G(0) = C * (-A)^-1 * B
dc_gain = C_plant * (-A_plant \ B_plant_v);
fprintf('DC Gain (Position/Voltage): %.6f m/V\n', dc_gain);
fprintf('========================\n');
