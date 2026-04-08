%% Run VCM Motor Simulation
% This script runs the VCM motor model and generates analysis plots.

clear; clc; close all;

%% Load parameters
run('vcm_parameters.m');

%% =========================================
%  Analytical Simulation (without Simulink)
%  =========================================
% State-space representation:
% State vector: x = [i; v; p] (current, velocity, position)
% dx/dt = A*x + B*u

A = [-R/L,   -Ke/L,  0;
      Kf/m,  -b/m,  -k/m;
      0,      1,     0];

B = [1/L; 0; 0];
C = eye(3);        % Output all states
D = zeros(3, 1);

sys = ss(A, B, C, D);
sys.InputName  = {'Voltage'};
sys.OutputName = {'Current', 'Velocity', 'Position'};

%% Step Response
t = 0:Ts:Tsim;
u = V_in * ones(size(t));
u(t < 0.001) = 0;  % Step at t=1ms

[y, t_out] = lsim(sys, u, t);
i_out = y(:, 1);
v_out = y(:, 2);
x_out = y(:, 3);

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
ylabel('Position [um]');
title('VCM Position Response');
grid on;

sgtitle(sprintf('VCM Motor Step Response (V_{in} = %.1f V)', V_in));

% Save figure
saveas(gcf, fullfile('..', 'results', 'vcm_step_response.png'));
fprintf('Step response plot saved.\n');

%% =========================================
%  Frequency Response (Bode Plot)
%  =========================================
figure('Name', 'VCM Bode Plot', 'NumberTitle', 'off', ...
    'Position', [100, 100, 800, 500]);

% Position/Voltage transfer function
[num_pv, den_pv] = ss2tf(A, B, C(3,:), D(3,:));
G_pv = tf(num_pv, den_pv);

bode(G_pv);
grid on;
title('VCM Position/Voltage Frequency Response');

saveas(gcf, fullfile('..', 'results', 'vcm_bode_plot.png'));
fprintf('Bode plot saved.\n');

%% =========================================
%  Pole-Zero Map
%  =========================================
figure('Name', 'VCM Pole-Zero Map', 'NumberTitle', 'off');
pzmap(sys);
grid on;
title('VCM System Pole-Zero Map');

saveas(gcf, fullfile('..', 'results', 'vcm_pole_zero.png'));
fprintf('Pole-zero map saved.\n');

%% Print system info
fprintf('\n=== System Analysis ===\n');
fprintf('Poles:\n');
disp(pole(sys));
fprintf('DC Gain (Position/Voltage): %.6f m/V\n', dcgain(G_pv));
fprintf('Bandwidth (-3dB): ');
try
    bw = bandwidth(G_pv);
    fprintf('%.2f Hz\n', bw/(2*pi));
catch
    fprintf('N/A\n');
end
fprintf('========================\n');
