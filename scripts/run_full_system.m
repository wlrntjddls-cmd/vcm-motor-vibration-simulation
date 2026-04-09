%% Run Full VCM System Simulation (Motor + PID Controller + Vibration)
% Simulates the closed-loop VCM positioning system with
% PID controller and external vibration disturbance.
% Uses only base MATLAB (no Control System Toolbox required).

clear; clc; close all;

%% Load parameters
run('vcm_parameters.m');

fprintf('PID Controller: Kp=%.0f, Ki=%.0f, Kd=%.1f\n', Kp, Ki, Kd);

%% =========================================
%  Closed-Loop Simulation with PID
%  =========================================
% Augmented state: [current; velocity; position; integral_error; filtered_deriv]
% PID: u = Kp*e + Ki*integral(e) + Kd*d_filtered
% where e = x_ref - position

t = 0:Ts:Tsim;
n_steps = length(t);

% Preallocate
states = zeros(5, n_steps);  % [i; v; pos; int_err; deriv_filt]
u_ctrl = zeros(1, n_steps);  % Control voltage
e_sig  = zeros(1, n_steps);  % Error signal

% Reference: step at t=5ms
ref_signal = x_ref * (t >= 0.005);

% Disturbance: sinusoidal vibration
F_dist_signal = F_dist_amp * sin(2*pi*F_dist_freq * t);

for idx = 1:n_steps-1
    pos = states(3, idx);
    int_err = states(4, idx);
    deriv_filt = states(5, idx);

    % Error
    e = ref_signal(idx) - pos;
    e_sig(idx) = e;

    % PID output: u = Kp*e + Ki*integral(e) + Kd*N*(e - x_f)
    % where x_f is filtered error, derivative term = Kd*N*s/(s+N)*E(s)
    u = Kp * e + Ki * int_err + Kd * N_filter * (e - deriv_filt);

    % Saturate voltage to realistic range [-24V, 24V]
    u = max(min(u, 24), -24);
    u_ctrl(idx) = u;

    % State derivatives
    cur = states(1, idx);
    vel = states(2, idx);

    di_dt = (u - R*cur - Ke*vel) / L;
    dv_dt = (Kf*cur - b*vel - k*pos + F_dist_signal(idx)) / m;
    dp_dt = vel;
    dint_dt = e;
    dderiv_dt = N_filter * (e - deriv_filt);  % Filter state: x_f tracks e

    % Euler integration
    states(1, idx+1) = cur + Ts * di_dt;
    states(2, idx+1) = vel + Ts * dv_dt;
    states(3, idx+1) = pos + Ts * dp_dt;
    states(4, idx+1) = int_err + Ts * dint_dt;
    states(5, idx+1) = deriv_filt + Ts * dderiv_dt;
end
e_sig(end) = ref_signal(end) - states(3, end);
u_ctrl(end) = u_ctrl(end-1);

pos_out = states(3, :);
cur_out = states(1, :);
vel_out = states(2, :);

%% =========================================
%  Plot Step Response
%  =========================================
figure('Name', 'Closed-Loop Step Response', 'NumberTitle', 'off', ...
    'Position', [100, 100, 900, 700]);

subplot(2, 2, 1);
plot(t * 1000, pos_out * 1e6, 'b-', 'LineWidth', 1.5);
hold on;
plot(t * 1000, ref_signal * 1e6, 'r--', 'LineWidth', 1);
xlabel('Time [ms]');
ylabel('Position [\mum]');
title('Position Tracking');
legend('Response', 'Reference', 'Location', 'best');
grid on;

subplot(2, 2, 2);
plot(t * 1000, e_sig * 1e6, 'b-', 'LineWidth', 1.5);
xlabel('Time [ms]');
ylabel('Error [\mum]');
title('Tracking Error');
grid on;

subplot(2, 2, 3);
plot(t * 1000, cur_out * 1000, 'b-', 'LineWidth', 1.5);
xlabel('Time [ms]');
ylabel('Current [mA]');
title('Coil Current');
grid on;

subplot(2, 2, 4);
plot(t * 1000, u_ctrl, 'b-', 'LineWidth', 1.5);
xlabel('Time [ms]');
ylabel('Voltage [V]');
title('Control Signal');
grid on;

sgtitle(sprintf('VCM PID Control (Kp=%d, Ki=%d, Kd=%.1f) with Disturbance', Kp, Ki, Kd));
saveas(gcf, fullfile('..', 'results', 'full_system_response.png'));
fprintf('Full system response saved.\n');

%% =========================================
%  Performance Metrics
%  =========================================
% Find step region (after t=5ms)
step_idx = find(t >= 0.005, 1);
pos_step = pos_out(step_idx:end);
t_step = t(step_idx:end) - t(step_idx);

% Rise time (10% to 90%)
target_10 = 0.1 * x_ref;
target_90 = 0.9 * x_ref;
idx_10 = find(pos_step >= target_10, 1);
idx_90 = find(pos_step >= target_90, 1);
if ~isempty(idx_10) && ~isempty(idx_90)
    rise_time = t_step(idx_90) - t_step(idx_10);
else
    rise_time = NaN;
end

% Overshoot
peak_val = max(pos_step);
overshoot = (peak_val - x_ref) / x_ref * 100;

% Settling time (2% band)
settle_band = 0.02 * x_ref;
settled = abs(pos_step - x_ref) <= settle_band;
% Find last time it leaves the band
settle_idx = find(~settled, 1, 'last');
if isempty(settle_idx)
    settling_time = 0;
elseif settle_idx < length(t_step)
    settling_time = t_step(settle_idx + 1);
else
    settling_time = NaN;
end

% Steady-state error
ss_error = abs(x_ref - mean(pos_out(end-100:end)));

fprintf('\n=== Step Response Metrics ===\n');
fprintf('Rise Time (10-90%%):  %.4f ms\n', rise_time * 1000);
fprintf('Settling Time (2%%):  %.4f ms\n', settling_time * 1000);
fprintf('Overshoot:           %.2f %%\n', overshoot);
fprintf('Steady-State Error:  %.4f um\n', ss_error * 1e6);
fprintf('============================\n');

%% =========================================
%  Simulation WITHOUT disturbance (for comparison)
%  =========================================
states_nd = zeros(5, n_steps);
for idx = 1:n_steps-1
    pos = states_nd(3, idx);
    int_err = states_nd(4, idx);
    deriv_filt = states_nd(5, idx);

    e = ref_signal(idx) - pos;
    u = Kp * e + Ki * int_err + Kd * N_filter * (e - deriv_filt);
    u = max(min(u, 24), -24);

    cur = states_nd(1, idx);
    vel = states_nd(2, idx);

    states_nd(1, idx+1) = cur + Ts * ((u - R*cur - Ke*vel) / L);
    states_nd(2, idx+1) = vel + Ts * ((Kf*cur - b*vel - k*pos) / m);
    states_nd(3, idx+1) = pos + Ts * vel;
    states_nd(4, idx+1) = int_err + Ts * e;
    states_nd(5, idx+1) = deriv_filt + Ts * N_filter * (e - deriv_filt);
end

figure('Name', 'Combined Response', 'NumberTitle', 'off', ...
    'Position', [100, 100, 900, 500]);

plot(t * 1000, ref_signal * 1e6, 'r--', 'LineWidth', 1);
hold on;
plot(t * 1000, states_nd(3,:) * 1e6, 'b-', 'LineWidth', 1.5);
plot(t * 1000, pos_out * 1e6, 'g-', 'LineWidth', 1.2);
xlabel('Time [ms]');
ylabel('Position [\mum]');
title('Position Tracking with Vibration Disturbance');
legend('Reference', 'Without Disturbance', 'With Disturbance', 'Location', 'best');
grid on;

saveas(gcf, fullfile('..', 'results', 'combined_response.png'));
fprintf('Combined response saved.\n');

%% =========================================
%  Open-Loop Frequency Response & Stability
%  =========================================
% Loop gain L(jw) = C(jw) * G(jw)
% C(jw) = Kp + Ki/(jw) + Kd*jw*N/(jw+N)
% G(jw) = C_plant * (jwI - A_plant)^-1 * B_plant_v

freq_range = logspace(-1, 5, 2000);
omega = 2 * pi * freq_range;
L_mag = zeros(size(omega));
L_phase = zeros(size(omega));

for idx = 1:length(omega)
    jw = 1j * omega(idx);

    % Plant
    G_jw = C_plant * ((jw * eye(3) - A_plant) \ B_plant_v);

    % PID controller
    C_jw = Kp + Ki/jw + Kd * jw * N_filter / (jw + N_filter);

    % Loop gain
    L_jw = C_jw * G_jw;
    L_mag(idx) = abs(L_jw);
    L_phase(idx) = angle(L_jw) * 180 / pi;
end

% Unwrap phase
L_phase = unwrap(L_phase * pi / 180) * 180 / pi;

figure('Name', 'Loop Gain & Stability', 'NumberTitle', 'off', ...
    'Position', [100, 100, 900, 600]);

subplot(2, 1, 1);
semilogx(freq_range, 20*log10(L_mag), 'b-', 'LineWidth', 1.5);
xlabel('Frequency [Hz]');
ylabel('|L(jw)| [dB]');
title('Open-Loop Gain (Bode)');
grid on;
yline(0, 'k--', '0 dB');

subplot(2, 1, 2);
semilogx(freq_range, L_phase, 'b-', 'LineWidth', 1.5);
xlabel('Frequency [Hz]');
ylabel('Phase [deg]');
grid on;
yline(-180, 'k--', '-180 deg');

sgtitle('Loop Gain Analysis');
saveas(gcf, fullfile('..', 'results', 'frequency_analysis.png'));
fprintf('Frequency analysis saved.\n');

%% Compute stability margins
% Gain margin: |L| at phase = -180 deg
idx_180 = find(L_phase(1:end-1) > -180 & L_phase(2:end) <= -180, 1);
if ~isempty(idx_180)
    w_gm = omega(idx_180);
    gm_db = -20*log10(L_mag(idx_180));
    fprintf('\n=== Stability Margins ===\n');
    fprintf('Gain Margin:  %.2f dB @ %.2f Hz\n', gm_db, w_gm/(2*pi));
else
    fprintf('\nGain margin: Inf (phase never crosses -180 deg)\n');
end

% Phase margin: phase at |L| = 1 (0 dB)
idx_0db = find(L_mag(1:end-1) >= 1 & L_mag(2:end) < 1, 1);
if ~isempty(idx_0db)
    w_pm = omega(idx_0db);
    pm_deg = 180 + L_phase(idx_0db);
    fprintf('Phase Margin: %.2f deg @ %.2f Hz\n', pm_deg, w_pm/(2*pi));
else
    fprintf('Phase margin: N/A\n');
end
fprintf('=========================\n');

fprintf('\nFull system simulation complete. Results saved to results/ folder.\n');
