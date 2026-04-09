%% PID Tuning Analysis for VCM Position Control
% Compares multiple PID tuning strategies:
%   1. Manual gain sweep (Kp, Ki, Kd sensitivity)
%   2. Conservative / Moderate / Aggressive presets
%   3. Ziegler-Nichols tuning method
%
% Uses only base MATLAB (no Control System Toolbox required).

clear; clc; close all;

%% Load parameters
run('vcm_parameters.m');

%% Helper: simulate closed-loop PID step response
% Returns time, position, and error vectors
simulate_pid = @(Kp_v, Ki_v, Kd_v) sim_pid_step(A_plant, B_plant_v, C_plant, ...
    Kp_v, Ki_v, Kd_v, N_filter, x_ref, Ts, Tsim, R, L, Ke, Kf, m, b, k);

%% Helper: compute loop gain frequency response
compute_loop = @(Kp_v, Ki_v, Kd_v, omega) loop_freq_resp(A_plant, B_plant_v, C_plant, ...
    Kp_v, Ki_v, Kd_v, N_filter, omega);

%% =========================================
%  1. Proportional Gain (Kp) Sweep
%  =========================================
figure('Name', 'Kp Sweep', 'NumberTitle', 'off', ...
    'Position', [50, 50, 1000, 700]);

Kp_values = [1000, 3000, 5000, 10000, 20000];
colors = lines(length(Kp_values));

subplot(2, 2, 1);
hold on;
for idx = 1:length(Kp_values)
    [t_out, pos_out] = simulate_pid(Kp_values(idx), Ki, Kd);
    plot(t_out * 1000, pos_out * 1e6, 'Color', colors(idx,:), 'LineWidth', 1.5);
end
plot([0 Tsim*1000], [x_ref x_ref]*1e6, 'k--');
xlabel('Time [ms]'); ylabel('Position [\mum]');
title('Kp Sweep (Ki=1000, Kd=1.0)');
legend([arrayfun(@(x) sprintf('Kp=%d', x), Kp_values, 'UniformOutput', false), {'Ref'}], ...
    'Location', 'best', 'FontSize', 7);
grid on;

%% Ki Sweep
subplot(2, 2, 2);
hold on;
Ki_values = [0, 10000, 30000, 50000, 100000];
for idx = 1:length(Ki_values)
    [t_out, pos_out] = simulate_pid(Kp, Ki_values(idx), Kd);
    plot(t_out * 1000, pos_out * 1e6, 'Color', colors(idx,:), 'LineWidth', 1.5);
end
plot([0 Tsim*1000], [x_ref x_ref]*1e6, 'k--');
xlabel('Time [ms]'); ylabel('Position [\mum]');
title('Ki Sweep (Kp=500, Kd=1.0)');
legend([arrayfun(@(x) sprintf('Ki=%d', x), Ki_values, 'UniformOutput', false), {'Ref'}], ...
    'Location', 'best', 'FontSize', 7);
grid on;

%% Kd Sweep
subplot(2, 2, 3);
hold on;
Kd_values = [0, 5, 10, 20, 50];
for idx = 1:length(Kd_values)
    [t_out, pos_out] = simulate_pid(Kp, Ki, Kd_values(idx));
    plot(t_out * 1000, pos_out * 1e6, 'Color', colors(idx,:), 'LineWidth', 1.5);
end
plot([0 Tsim*1000], [x_ref x_ref]*1e6, 'k--');
xlabel('Time [ms]'); ylabel('Position [\mum]');
title('Kd Sweep (Kp=500, Ki=1000)');
legend([arrayfun(@(x) sprintf('Kd=%.1f', x), Kd_values, 'UniformOutput', false), {'Ref'}], ...
    'Location', 'best', 'FontSize', 7);
grid on;

%% Summary text
subplot(2, 2, 4);
axis off;
text(0.1, 0.90, 'PID Gain Sensitivity Summary', 'FontSize', 12, 'FontWeight', 'bold');
text(0.1, 0.72, 'Kp \uparrow : Faster response, more overshoot', 'FontSize', 10);
text(0.1, 0.56, 'Ki \uparrow : Eliminates SS error, may oscillate', 'FontSize', 10);
text(0.1, 0.40, 'Kd \uparrow : Reduces overshoot, noise sensitive', 'FontSize', 10);
text(0.1, 0.20, sprintf('Plant natural freq: %.1f Hz', fn), 'FontSize', 10);
text(0.1, 0.05, sprintf('Plant damping ratio: %.4f', zeta), 'FontSize', 10);

sgtitle('PID Gain Sensitivity Analysis');
saveas(gcf, fullfile('..', 'results', 'pid_gain_sweep.png'));
fprintf('Gain sweep plot saved.\n');

%% =========================================
%  2. Preset Comparison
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
    [t_out, pos_out] = simulate_pid(gains.Kp, gains.Ki, gains.Kd);
    plot(t_out * 1000, pos_out * 1e6, 'Color', colors_preset(idx,:), 'LineWidth', 1.5);

    % Compute metrics
    step_start = find(t_out >= 0.005, 1);
    pos_step = pos_out(step_start:end);
    t_step = t_out(step_start:end) - t_out(step_start);

    % Rise time
    i10 = find(pos_step >= 0.1*x_ref, 1);
    i90 = find(pos_step >= 0.9*x_ref, 1);
    if ~isempty(i10) && ~isempty(i90)
        metrics.(name).RiseTime = (t_step(i90) - t_step(i10)) * 1000;
    else
        metrics.(name).RiseTime = NaN;
    end

    % Overshoot
    metrics.(name).Overshoot = (max(pos_step) - x_ref) / x_ref * 100;

    % Settling time
    settled = abs(pos_step - x_ref) <= 0.02 * x_ref;
    last_unsettle = find(~settled, 1, 'last');
    if isempty(last_unsettle)
        metrics.(name).SettlingTime = 0;
    elseif last_unsettle < length(t_step)
        metrics.(name).SettlingTime = t_step(last_unsettle+1) * 1000;
    else
        metrics.(name).SettlingTime = NaN;
    end
end
plot([0 Tsim*1000], [x_ref x_ref]*1e6, 'k--', 'LineWidth', 1);
xlabel('Time [ms]'); ylabel('Position [\mum]');
title('Step Response Comparison');
legend([preset_names; {'Reference'}], 'Location', 'best');
grid on;

% Open-loop Bode comparison
freq_bode = logspace(-1, 5, 1000);
omega_bode = 2 * pi * freq_bode;

subplot(2, 2, 2);
hold on;
for idx = 1:n_presets
    name = preset_names{idx};
    gains = pid_sets.(name);
    [L_mag, ~] = compute_loop(gains.Kp, gains.Ki, gains.Kd, omega_bode);
    semilogx(freq_bode, 20*log10(L_mag), ...
        'Color', colors_preset(idx,:), 'LineWidth', 1.5);
end
yline(0, 'k--');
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
    [L_mag_v, ~] = compute_loop(gains.Kp, gains.Ki, gains.Kd, omega_bode);
    % Sensitivity: S = 1 / (1 + L)
    % Need complex L for this
    L_complex = zeros(size(omega_bode));
    for jj = 1:length(omega_bode)
        jw = 1j * omega_bode(jj);
        G_jw = C_plant * ((jw * eye(3) - A_plant) \ B_plant_v);
        C_jw = gains.Kp + gains.Ki/jw + gains.Kd * jw * N_filter / (jw + N_filter);
        L_complex(jj) = C_jw * G_jw;
    end
    S_mag = abs(1 ./ (1 + L_complex));
    semilogx(freq_bode, 20*log10(S_mag), ...
        'Color', colors_preset(idx,:), 'LineWidth', 1.5);
end
yline(0, 'k--');
xlabel('Frequency [Hz]'); ylabel('|S| [dB]');
title('Sensitivity Function (Disturbance Rejection)');
legend(preset_names, 'Location', 'best');
grid on;

% Metrics table
subplot(2, 2, 4);
axis off;
text(0.02, 0.95, 'Performance Metrics', 'FontSize', 12, 'FontWeight', 'bold');
header = sprintf('%-14s %7s %8s %7s', 'Preset', 'Tr[ms]', 'Ts[ms]', 'OS[%]');
text(0.02, 0.78, header, 'FontSize', 9, 'FontName', 'FixedWidth');
for idx = 1:n_presets
    name = preset_names{idx};
    m_val = metrics.(name);
    row = sprintf('%-14s %7.3f %8.3f %7.2f', ...
        name, m_val.RiseTime, m_val.SettlingTime, m_val.Overshoot);
    text(0.02, 0.78 - idx*0.18, row, 'FontSize', 9, 'FontName', 'FixedWidth', ...
        'Color', colors_preset(idx,:));
end

sgtitle('PID Tuning Preset Comparison');
saveas(gcf, fullfile('..', 'results', 'pid_preset_comparison.png'));
fprintf('Preset comparison plot saved.\n');

%% =========================================
%  3. Ziegler-Nichols Tuning Method
%  =========================================
fprintf('\n=== Ziegler-Nichols Tuning ===\n');

% Find ultimate gain Ku: increase Kp (P-only) until closed-loop is unstable
Ku_found = false;
Kp_test = 1;
while ~Ku_found && Kp_test < 1e6
    % Closed-loop A matrix with P-only control: u = Kp*(x_ref - pos)
    % Augmented: A_cl = A_plant + B_plant_v * [-Kp * C_plant]
    % But we need the full CL: u = Kp*e => state eq changes
    A_cl = A_plant - B_plant_v * Kp_test * C_plant;
    p = eig(A_cl);
    if any(real(p) > 0)
        Ku = Kp_test;
        imag_parts = abs(imag(p(real(p) > -1 & abs(imag(p)) > 0)));
        if ~isempty(imag_parts)
            wu = max(imag_parts);
            Tu = 2 * pi / wu;
        else
            Tu = 0.01;
        end
        Ku_found = true;
    end
    Kp_test = Kp_test * 1.05;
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
    fprintf('Could not find ultimate gain.\n');
    Kp_zn = Kp; Ki_zn = Ki; Kd_zn = Kd;
end

%% =========================================
%  4. Grand Comparison: Manual vs Z-N
%  =========================================
figure('Name', 'Tuning Method Comparison', 'NumberTitle', 'off', ...
    'Position', [50, 50, 1000, 600]);

ctrl_gains = {[Kp, Ki, Kd], [Kp_zn, Ki_zn, Kd_zn]};
ctrl_names = {'Manual (Moderate)', 'Ziegler-Nichols'};
n_ctrl = length(ctrl_gains);
colors_comp = lines(n_ctrl);

% Step response
subplot(1, 2, 1);
hold on;
for idx = 1:n_ctrl
    g = ctrl_gains{idx};
    [t_out, pos_out] = simulate_pid(g(1), g(2), g(3));
    plot(t_out * 1000, pos_out * 1e6, 'Color', colors_comp(idx,:), 'LineWidth', 1.5);

    % Print metrics
    step_start = find(t_out >= 0.005, 1);
    pos_step = pos_out(step_start:end);
    t_step_v = t_out(step_start:end) - t_out(step_start);
    i10 = find(pos_step >= 0.1*x_ref, 1);
    i90 = find(pos_step >= 0.9*x_ref, 1);
    if ~isempty(i10) && ~isempty(i90)
        tr = (t_step_v(i90) - t_step_v(i10)) * 1000;
    else
        tr = NaN;
    end
    os = (max(pos_step) - x_ref) / x_ref * 100;
    fprintf('%s: Tr=%.3f ms, OS=%.1f%%\n', ctrl_names{idx}, tr, os);
end
plot([0 Tsim*1000], [x_ref x_ref]*1e6, 'k--', 'LineWidth', 1);
xlabel('Time [ms]'); ylabel('Position [\mum]');
title('Step Response');
legend([ctrl_names, {'Reference'}], 'Location', 'best');
grid on;

% Loop gain Bode
subplot(1, 2, 2);
hold on;
for idx = 1:n_ctrl
    g = ctrl_gains{idx};
    [L_mag, ~] = compute_loop(g(1), g(2), g(3), omega_bode);
    semilogx(freq_bode, 20*log10(L_mag), ...
        'Color', colors_comp(idx,:), 'LineWidth', 1.5);
end
yline(0, 'k--');
xlabel('Frequency [Hz]'); ylabel('Loop Gain [dB]');
title('Open-Loop Bode (Magnitude)');
legend(ctrl_names, 'Location', 'best');
grid on;

sgtitle('PID Tuning Method Comparison');
saveas(gcf, fullfile('..', 'results', 'pid_tuning_comparison.png'));
fprintf('Tuning comparison plot saved.\n');

%% =========================================
%  5. Disturbance Rejection with PID
%  =========================================
figure('Name', 'PID Disturbance Rejection', 'NumberTitle', 'off', ...
    'Position', [50, 50, 1000, 500]);

t_dist = 0:Ts:Tsim;
F_dist_sig = F_dist_amp * sin(2*pi*F_dist_freq * t_dist);

% Open-loop disturbance response (no controller)
odefun_ol = @(t_v, x) [0, 1; -k/m, -b/m] * x + [0; 1/m] * F_dist_amp * sin(2*pi*F_dist_freq*t_v);
[~, y_ol] = ode45(odefun_ol, [0 Tsim], [0; 0]);
t_ol = linspace(0, Tsim, size(y_ol, 1));

subplot(1, 2, 1);
hold on;
plot(t_ol * 1000, y_ol(:,1) * 1e6, 'k-', 'LineWidth', 1);

% Closed-loop disturbance response (reference=0, disturbance on)
for idx = 1:n_ctrl
    g = ctrl_gains{idx};
    [t_out, pos_out] = sim_pid_disturbance(A_plant, B_plant_v, B_plant_d, C_plant, ...
        g(1), g(2), g(3), N_filter, Ts, Tsim, F_dist_amp, F_dist_freq, R, L, Ke, Kf, m, b, k);
    plot(t_out * 1000, pos_out * 1e6, 'Color', colors_comp(idx,:), 'LineWidth', 1.5);
end
xlabel('Time [ms]'); ylabel('Position [\mum]');
title(sprintf('Disturbance Response (F=%.3fN @ %dHz)', F_dist_amp, F_dist_freq));
legend(['Open Loop', ctrl_names], 'Location', 'best');
grid on;

% Sensitivity magnitude comparison
subplot(1, 2, 2);
hold on;
for idx = 1:n_ctrl
    g = ctrl_gains{idx};
    L_complex = zeros(size(omega_bode));
    for jj = 1:length(omega_bode)
        jw = 1j * omega_bode(jj);
        G_jw = C_plant * ((jw * eye(3) - A_plant) \ B_plant_v);
        C_jw = g(1) + g(2)/jw + g(3) * jw * N_filter / (jw + N_filter);
        L_complex(jj) = C_jw * G_jw;
    end
    S_mag = abs(1 ./ (1 + L_complex));
    semilogx(freq_bode, 20*log10(S_mag), ...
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
%  6. Robustness Analysis
%  =========================================
fprintf('\n=== Robustness Analysis ===\n');
fprintf('%-25s %10s %10s\n', 'Controller', 'GM [dB]', 'PM [deg]');
fprintf('%s\n', repmat('-', 1, 47));
for idx = 1:n_ctrl
    g = ctrl_gains{idx};
    [L_mag, L_ph] = compute_loop(g(1), g(2), g(3), omega_bode);
    L_ph_uw = unwrap(L_ph * pi/180) * 180/pi;

    % Gain margin
    idx_180 = find(L_ph_uw(1:end-1) > -180 & L_ph_uw(2:end) <= -180, 1);
    if ~isempty(idx_180)
        gm = -20*log10(L_mag(idx_180));
    else
        gm = Inf;
    end

    % Phase margin
    idx_0db = find(L_mag(1:end-1) >= 1 & L_mag(2:end) < 1, 1);
    if ~isempty(idx_0db)
        pm = 180 + L_ph_uw(idx_0db);
    else
        pm = Inf;
    end

    fprintf('%-25s %10.2f %10.2f\n', ctrl_names{idx}, gm, pm);
end

fprintf('\n=== Recommended PID Gains ===\n');
fprintf('For general use:     Kp=5000,  Ki=50000,  Kd=20  (Moderate)\n');
fprintf('For low overshoot:   Kp=2000,  Ki=10000,  Kd=10  (Conservative)\n');
fprintf('For fast tracking:   Kp=15000, Ki=200000, Kd=50  (Aggressive)\n');
if Ku_found
    fprintf('Ziegler-Nichols:     Kp=%.1f, Ki=%.1f, Kd=%.3f\n', Kp_zn, Ki_zn, Kd_zn);
end
fprintf('=============================\n');
fprintf('\nPID tuning analysis complete. All results saved to results/ folder.\n');

%% =========================================
%  LOCAL FUNCTIONS
%  =========================================

function [t_out, pos_out] = sim_pid_step(A, Bv, C, Kp_v, Ki_v, Kd_v, N, x_ref, Ts, Tsim, R, L, Ke, Kf, m, b, k)
    t_out = 0:Ts:Tsim;
    n = length(t_out);
    states = zeros(5, n);  % [i; v; pos; int_err; deriv_filt]
    ref = x_ref * (t_out >= 0.005);

    for ii = 1:n-1
        pos = states(3, ii);
        e = ref(ii) - pos;
        u = Kp_v * e + Ki_v * states(4, ii) + Kd_v * N * (e - states(5, ii));
        u = max(min(u, 24), -24);

        cur = states(1, ii); vel = states(2, ii);
        states(1, ii+1) = cur + Ts * ((u - R*cur - Ke*vel) / L);
        states(2, ii+1) = vel + Ts * ((Kf*cur - b*vel - k*pos) / m);
        states(3, ii+1) = pos + Ts * vel;
        states(4, ii+1) = states(4, ii) + Ts * e;
        states(5, ii+1) = states(5, ii) + Ts * N * (e - states(5, ii));
    end
    pos_out = states(3, :);
end

function [t_out, pos_out] = sim_pid_disturbance(A, Bv, Bd, C, Kp_v, Ki_v, Kd_v, N, Ts, Tsim, Famp, Ffreq, R, L, Ke, Kf, m, b, k)
    t_out = 0:Ts:Tsim;
    n = length(t_out);
    states = zeros(5, n);

    for ii = 1:n-1
        pos = states(3, ii);
        e = 0 - pos;  % Reference = 0
        u = Kp_v * e + Ki_v * states(4, ii) + Kd_v * N * (e - states(5, ii));
        u = max(min(u, 24), -24);
        F_d = Famp * sin(2*pi*Ffreq * t_out(ii));

        cur = states(1, ii); vel = states(2, ii);
        states(1, ii+1) = cur + Ts * ((u - R*cur - Ke*vel) / L);
        states(2, ii+1) = vel + Ts * ((Kf*cur - b*vel - k*pos + F_d) / m);
        states(3, ii+1) = pos + Ts * vel;
        states(4, ii+1) = states(4, ii) + Ts * e;
        states(5, ii+1) = states(5, ii) + Ts * N * (e - states(5, ii));
    end
    pos_out = states(3, :);
end

function [L_mag, L_phase] = loop_freq_resp(A, B, C, Kp_v, Ki_v, Kd_v, N, omega)
    L_mag = zeros(size(omega));
    L_phase = zeros(size(omega));
    I3 = eye(size(A));
    for ii = 1:length(omega)
        jw = 1j * omega(ii);
        G_jw = C * ((jw * I3 - A) \ B);
        C_jw = Kp_v + Ki_v/jw + Kd_v * jw * N / (jw + N);
        L_jw = C_jw * G_jw;
        L_mag(ii) = abs(L_jw);
        L_phase(ii) = angle(L_jw) * 180 / pi;
    end
end
