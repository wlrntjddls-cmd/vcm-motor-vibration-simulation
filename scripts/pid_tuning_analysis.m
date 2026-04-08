%% PID Tuning Analysis for VCM Position Control
% Compares multiple PID tuning strategies:
%   1. Manual gain sweep (Kp, Ki, Kd sensitivity)
%   2. Conservative / Moderate / Aggressive presets
%   3. Ziegler-Nichols tuning method
%   4. MATLAB pidtune auto-tuning
%
% Generates comparison plots for step response, Bode, and robustness.

clear; clc; close all;

%% Load parameters
run('vcm_parameters.m');

%% =========================================
%  Build VCM Plant Transfer Function
%  =========================================
A_plant = [-R/L,   -Ke/L,  0;
            Kf/m,  -b/m,  -k/m;
            0,      1,     0];

B_plant = [1/L; 0; 0];       % Voltage input
C_plant = [0, 0, 1];         % Position output
D_plant = 0;

plant = ss(A_plant, B_plant, C_plant, D_plant);
G_plant = tf(plant);

fprintf('Open-loop plant transfer function (Position/Voltage):\n');
G_plant

%% =========================================
%  1. Proportional Gain (Kp) Sweep
%  =========================================
figure('Name', 'Kp Sweep', 'NumberTitle', 'off', ...
    'Position', [50, 50, 1000, 700]);

Kp_values = [100, 300, 500, 1000, 2000];
colors = lines(length(Kp_values));
t_sim = 0:Ts:Tsim;

subplot(2, 2, 1);
hold on;
for idx = 1:length(Kp_values)
    C_p = pid(Kp_values(idx), Ki, Kd, Tf);
    sys_cl = feedback(C_p * G_plant, 1);
    [y, t_out] = step(sys_cl, t_sim);
    plot(t_out * 1000, y * 1e6 / dcgain(sys_cl) * x_ref * 1e6 / (x_ref*1e6), ...
        'Color', colors(idx,:), 'LineWidth', 1.5);
end
xlabel('Time [ms]'); ylabel('Normalized Position');
title('Kp Sweep (Ki=1000, Kd=1.0)');
legend(arrayfun(@(x) sprintf('Kp=%d', x), Kp_values, 'UniformOutput', false), ...
    'Location', 'best');
grid on;

%% Ki Sweep
subplot(2, 2, 2);
hold on;
Ki_values = [0, 200, 500, 1000, 3000];
for idx = 1:length(Ki_values)
    C_i = pid(Kp, Ki_values(idx), Kd, Tf);
    sys_cl = feedback(C_i * G_plant, 1);
    [y, t_out] = step(sys_cl, t_sim);
    plot(t_out * 1000, y, 'Color', colors(idx,:), 'LineWidth', 1.5);
end
xlabel('Time [ms]'); ylabel('Position [m]');
title('Ki Sweep (Kp=500, Kd=1.0)');
legend(arrayfun(@(x) sprintf('Ki=%d', x), Ki_values, 'UniformOutput', false), ...
    'Location', 'best');
grid on;

%% Kd Sweep
subplot(2, 2, 3);
hold on;
Kd_values = [0, 0.2, 0.5, 1.0, 3.0];
for idx = 1:length(Kd_values)
    C_d = pid(Kp, Ki, Kd_values(idx), Tf);
    sys_cl = feedback(C_d * G_plant, 1);
    [y, t_out] = step(sys_cl, t_sim);
    plot(t_out * 1000, y, 'Color', colors(idx,:), 'LineWidth', 1.5);
end
xlabel('Time [ms]'); ylabel('Position [m]');
title('Kd Sweep (Kp=500, Ki=1000)');
legend(arrayfun(@(x) sprintf('Kd=%.1f', x), Kd_values, 'UniformOutput', false), ...
    'Location', 'best');
grid on;

%% Summary metrics table
subplot(2, 2, 4);
axis off;
text(0.1, 0.9, 'PID Gain Sensitivity Summary', 'FontSize', 12, 'FontWeight', 'bold');
text(0.1, 0.75, 'Kp \uparrow : Faster response, more overshoot', 'FontSize', 10);
text(0.1, 0.60, 'Ki \uparrow : Eliminates steady-state error, may oscillate', 'FontSize', 10);
text(0.1, 0.45, 'Kd \uparrow : Reduces overshoot, adds noise sensitivity', 'FontSize', 10);
text(0.1, 0.25, sprintf('Plant natural freq: %.1f Hz', fn), 'FontSize', 10);
text(0.1, 0.10, sprintf('Plant damping ratio: %.4f', zeta), 'FontSize', 10);

sgtitle('PID Gain Sensitivity Analysis');
saveas(gcf, fullfile('..', 'results', 'pid_gain_sweep.png'));
fprintf('Gain sweep plot saved.\n');

%% =========================================
%  2. Preset Comparison (Conservative / Moderate / Aggressive)
%  =========================================
figure('Name', 'PID Preset Comparison', 'NumberTitle', 'off', ...
    'Position', [50, 50, 1000, 800]);

preset_names = fieldnames(pid_sets);
n_presets = length(preset_names);
colors_preset = [0 0.4 0.8; 0 0.6 0.3; 0.8 0.2 0];

% Step response comparison
subplot(2, 2, 1);
hold on;
metrics = struct();
for idx = 1:n_presets
    name = preset_names{idx};
    gains = pid_sets.(name);
    C_pid = pid(gains.Kp, gains.Ki, gains.Kd, Tf);
    sys_cl = feedback(C_pid * G_plant, 1);

    [y, t_out] = step(sys_cl * x_ref, t_sim);
    plot(t_out * 1000, y * 1e6, 'Color', colors_preset(idx,:), 'LineWidth', 1.5);

    info = stepinfo(sys_cl);
    metrics.(name).RiseTime = info.RiseTime * 1000;
    metrics.(name).SettlingTime = info.SettlingTime * 1000;
    metrics.(name).Overshoot = info.Overshoot;
    metrics.(name).SSError = abs(1 - dcgain(sys_cl)) * 100;
end
plot([0 Tsim*1000], [x_ref x_ref]*1e6, 'k--', 'LineWidth', 1);
xlabel('Time [ms]'); ylabel('Position [um]');
title('Step Response Comparison');
legend([preset_names; {'Reference'}], 'Location', 'best');
grid on;

% Bode plot comparison
subplot(2, 2, 2);
hold on;
for idx = 1:n_presets
    name = preset_names{idx};
    gains = pid_sets.(name);
    C_pid = pid(gains.Kp, gains.Ki, gains.Kd, Tf);
    L_gain = C_pid * G_plant;
    [mag, ~, w] = bode(L_gain);
    semilogx(w/(2*pi), 20*log10(squeeze(mag)), ...
        'Color', colors_preset(idx,:), 'LineWidth', 1.5);
end
xlabel('Frequency [Hz]'); ylabel('Magnitude [dB]');
title('Open-Loop Gain');
legend(preset_names, 'Location', 'best');
grid on;

% Sensitivity function comparison
subplot(2, 2, 3);
hold on;
for idx = 1:n_presets
    name = preset_names{idx};
    gains = pid_sets.(name);
    C_pid = pid(gains.Kp, gains.Ki, gains.Kd, Tf);
    S = feedback(1, C_pid * G_plant);
    [mag, ~, w] = bode(S);
    semilogx(w/(2*pi), 20*log10(squeeze(mag)), ...
        'Color', colors_preset(idx,:), 'LineWidth', 1.5);
end
xlabel('Frequency [Hz]'); ylabel('|S| [dB]');
title('Sensitivity Function (Disturbance Rejection)');
legend(preset_names, 'Location', 'best');
grid on;
yline(0, 'k--');

% Metrics table
subplot(2, 2, 4);
axis off;
text(0.05, 0.95, 'Performance Metrics', 'FontSize', 12, 'FontWeight', 'bold');
header = sprintf('%-14s %6s %8s %7s %6s', 'Preset', 'Tr[ms]', 'Ts[ms]', 'OS[%]', 'ess[%]');
text(0.05, 0.82, header, 'FontSize', 9, 'FontName', 'FixedWidth');
for idx = 1:n_presets
    name = preset_names{idx};
    m = metrics.(name);
    row = sprintf('%-14s %6.3f %8.3f %7.2f %6.2f', ...
        name, m.RiseTime, m.SettlingTime, m.Overshoot, m.SSError);
    text(0.05, 0.82 - idx*0.15, row, 'FontSize', 9, 'FontName', 'FixedWidth', ...
        'Color', colors_preset(idx,:));
end

sgtitle('PID Tuning Preset Comparison');
saveas(gcf, fullfile('..', 'results', 'pid_preset_comparison.png'));
fprintf('Preset comparison plot saved.\n');

%% =========================================
%  3. Ziegler-Nichols Tuning Method
%  =========================================
fprintf('\n=== Ziegler-Nichols Tuning ===\n');

% Find ultimate gain Ku and period Tu using root locus
% Increase proportional gain until system is marginally stable
Ku_found = false;
Kp_test = 1;
while ~Ku_found && Kp_test < 1e6
    C_test = pid(Kp_test, 0, 0);
    sys_test = feedback(C_test * G_plant, 1);
    p = pole(sys_test);
    % Check if any pole pair crosses imaginary axis
    if any(real(p) > 0)
        Ku = Kp_test;
        % Find the imaginary part for Tu
        imag_parts = abs(imag(p(real(p) > -0.1 & abs(imag(p)) > 0)));
        if ~isempty(imag_parts)
            wu = max(imag_parts);
            Tu = 2 * pi / wu;
        else
            Tu = 0.01;  % fallback
        end
        Ku_found = true;
    end
    Kp_test = Kp_test * 1.1;
end

if Ku_found
    fprintf('Ultimate gain Ku = %.2f\n', Ku);
    fprintf('Ultimate period Tu = %.4f s (%.1f Hz)\n', Tu, 1/Tu);

    % Ziegler-Nichols PID formula
    Kp_zn = 0.6 * Ku;
    Ki_zn = Kp_zn / (0.5 * Tu);
    Kd_zn = Kp_zn * 0.125 * Tu;

    fprintf('Z-N PID: Kp=%.2f, Ki=%.2f, Kd=%.4f\n', Kp_zn, Ki_zn, Kd_zn);
else
    fprintf('Could not find ultimate gain. Using default PID gains.\n');
    Kp_zn = Kp; Ki_zn = Ki; Kd_zn = Kd;
end

%% =========================================
%  4. MATLAB Auto-Tuning (pidtune)
%  =========================================
fprintf('\n=== MATLAB pidtune Auto-Tuning ===\n');

% Tune for different bandwidth targets
bw_targets = [500, 1000, 2000];  % rad/s
auto_pids = cell(1, length(bw_targets));

for idx = 1:length(bw_targets)
    opts = pidtuneOptions('CrossoverFrequency', bw_targets(idx));
    [C_auto, info_auto] = pidtune(G_plant, 'pidf', opts);
    auto_pids{idx} = C_auto;
    fprintf('BW=%.0f rad/s: Kp=%.2f, Ki=%.2f, Kd=%.4f (PM=%.1f deg)\n', ...
        bw_targets(idx), C_auto.Kp, C_auto.Ki, C_auto.Kd, info_auto.PhaseMargin);
end

%% =========================================
%  5. Grand Comparison: Manual vs Z-N vs Auto
%  =========================================
figure('Name', 'Tuning Method Comparison', 'NumberTitle', 'off', ...
    'Position', [50, 50, 1000, 600]);

% Controllers to compare
controllers = {};
ctrl_names = {};

% Manual (Moderate)
controllers{end+1} = pid(Kp, Ki, Kd, Tf);
ctrl_names{end+1} = 'Manual (Moderate)';

% Ziegler-Nichols
controllers{end+1} = pid(Kp_zn, Ki_zn, Kd_zn, Tf);
ctrl_names{end+1} = 'Ziegler-Nichols';

% Auto-tuned (middle bandwidth)
controllers{end+1} = auto_pids{2};
ctrl_names{end+1} = sprintf('pidtune (wc=%d)', bw_targets(2));

n_ctrl = length(controllers);
colors_comp = lines(n_ctrl);

% Step response
subplot(1, 2, 1);
hold on;
for idx = 1:n_ctrl
    sys_cl = feedback(controllers{idx} * G_plant, 1);
    [y, t_out] = step(sys_cl * x_ref, t_sim);
    plot(t_out * 1000, y * 1e6, 'Color', colors_comp(idx,:), 'LineWidth', 1.5);

    info = stepinfo(sys_cl);
    fprintf('%s: Tr=%.3f ms, Ts=%.3f ms, OS=%.1f%%\n', ...
        ctrl_names{idx}, info.RiseTime*1000, info.SettlingTime*1000, info.Overshoot);
end
plot([0 Tsim*1000], [x_ref x_ref]*1e6, 'k--', 'LineWidth', 1);
xlabel('Time [ms]'); ylabel('Position [um]');
title('Step Response');
legend([ctrl_names, {'Reference'}], 'Location', 'best');
grid on;

% Stability margins
subplot(1, 2, 2);
hold on;
for idx = 1:n_ctrl
    L = controllers{idx} * G_plant;
    [mag, ~, w] = bode(L);
    semilogx(w/(2*pi), 20*log10(squeeze(mag)), ...
        'Color', colors_comp(idx,:), 'LineWidth', 1.5);
end
yline(0, 'k--');
xlabel('Frequency [Hz]'); ylabel('Loop Gain [dB]');
title('Open-Loop Bode (Magnitude)');
legend(ctrl_names, 'Location', 'best');
grid on;

sgtitle('PID Tuning Method Comparison');
saveas(gcf, fullfile('..', 'results', 'pid_tuning_comparison.png'));
fprintf('\nTuning comparison plot saved.\n');

%% =========================================
%  6. Disturbance Rejection with PID
%  =========================================
figure('Name', 'PID Disturbance Rejection', 'NumberTitle', 'off', ...
    'Position', [50, 50, 1000, 500]);

% Build plant with disturbance input
B_dist = [0; 1/m; 0];
plant_dist = ss(A_plant, B_dist, C_plant, 0);

% Disturbance signal
F_dist_signal = F_dist_amp * sin(2*pi*F_dist_freq * t_sim);

subplot(1, 2, 1);
hold on;
% Open loop disturbance response
[y_ol, ~] = lsim(plant_dist, F_dist_signal, t_sim);
plot(t_sim * 1000, y_ol * 1e6, 'k-', 'LineWidth', 1);

for idx = 1:n_ctrl
    S = feedback(1, controllers{idx} * G_plant);
    sys_dist_cl = S * plant_dist;
    [y_cl, ~] = lsim(sys_dist_cl, F_dist_signal, t_sim);
    plot(t_sim * 1000, y_cl * 1e6, 'Color', colors_comp(idx,:), 'LineWidth', 1.5);
end
xlabel('Time [ms]'); ylabel('Position Error [um]');
title(sprintf('Disturbance Response (F=%.3fN @ %dHz)', F_dist_amp, F_dist_freq));
legend(['Open Loop', ctrl_names], 'Location', 'best');
grid on;

% Sensitivity magnitude comparison
subplot(1, 2, 2);
hold on;
for idx = 1:n_ctrl
    S = feedback(1, controllers{idx} * G_plant);
    [mag, ~, w] = bode(S);
    semilogx(w/(2*pi), 20*log10(squeeze(mag)), ...
        'Color', colors_comp(idx,:), 'LineWidth', 1.5);
end
yline(0, 'k--');
xlabel('Frequency [Hz]'); ylabel('|S(jw)| [dB]');
title('Sensitivity Function');
legend(ctrl_names, 'Location', 'best');
grid on;

sgtitle('PID Disturbance Rejection Analysis');
saveas(gcf, fullfile('..', 'results', 'pid_disturbance_rejection.png'));
fprintf('Disturbance rejection plot saved.\n');

%% =========================================
%  7. Robustness Analysis (Gain/Phase Margins)
%  =========================================
fprintf('\n=== Robustness Analysis ===\n');
fprintf('%-25s %10s %10s %10s %10s\n', 'Controller', 'GM [dB]', 'PM [deg]', 'Wgm [Hz]', 'Wpm [Hz]');
fprintf('%s\n', repmat('-', 1, 65));
for idx = 1:n_ctrl
    L = controllers{idx} * G_plant;
    [Gm, Pm, Wgm, Wpm] = margin(L);
    fprintf('%-25s %10.2f %10.2f %10.1f %10.1f\n', ...
        ctrl_names{idx}, 20*log10(Gm), Pm, Wgm/(2*pi), Wpm/(2*pi));
end
fprintf('\n');

%% =========================================
%  Print recommended gains
%  =========================================
fprintf('=== Recommended PID Gains ===\n');
fprintf('For general use:     Kp=500,  Ki=1000, Kd=1.0 (Moderate)\n');
fprintf('For low overshoot:   Kp=200,  Ki=400,  Kd=0.5 (Conservative)\n');
fprintf('For fast tracking:   Kp=1500, Ki=5000, Kd=2.0 (Aggressive)\n');
fprintf('Ziegler-Nichols:     Kp=%.1f, Ki=%.1f, Kd=%.3f\n', Kp_zn, Ki_zn, Kd_zn);
fprintf('=============================\n');

fprintf('\nPID tuning analysis complete. All results saved to results/ folder.\n');
