%% Build Full VCM System Simulink Model (Motor + Vibration)
% This script creates a combined model with:
% - VCM motor (electrical + mechanical)
% - External vibration disturbance
% - PID position controller
%
% Closed-loop: Controller -> VCM Motor -> Position feedback

% Load parameters
run('vcm_parameters.m');

%% Create new Simulink model
modelName = 'vcm_full_system';
modelPath = fullfile('..', 'models', [modelName, '.slx']);

if bdIsLoaded(modelName)
    close_system(modelName, 0);
end

new_system(modelName);
open_system(modelName);

%% =========================================
%  Reference Input
%  =========================================
add_block('simulink/Sources/Step', [modelName '/Position_Ref'], ...
    'Position', [30, 195, 70, 225], ...
    'Time', '0.005', ...
    'After', '0.001');  % 1 mm step reference

%% =========================================
%  PID Controller
%  =========================================
add_block('simulink/Math Operations/Sum', [modelName '/Error_Sum'], ...
    'Position', [120, 195, 150, 225], ...
    'Inputs', '+-');

% PID gains (tuned for VCM system)
Kp = 5000;     % Proportional gain
Ki = 50000;    % Integral gain
Kd = 20;       % Derivative gain

add_block('simulink/Continuous/PID Controller', [modelName '/PID'], ...
    'Position', [200, 190, 270, 230], ...
    'P', num2str(Kp), ...
    'I', num2str(Ki), ...
    'D', num2str(Kd));

%% =========================================
%  VCM Plant (Electrical + Mechanical)
%  =========================================
% Create VCM Plant subsystem
add_block('simulink/Ports & Subsystems/Subsystem', [modelName '/VCM_Plant']);
delete_line([modelName '/VCM_Plant'], 'In1/1', 'Out1/1');
delete_block([modelName '/VCM_Plant/In1']);
delete_block([modelName '/VCM_Plant/Out1']);

plant = [modelName '/VCM_Plant'];

% Input port (voltage)
add_block('simulink/Sources/Inport', [plant '/V_in'], ...
    'Position', [30, 150, 60, 170]);

% Disturbance input port
add_block('simulink/Sources/Inport', [plant '/F_dist'], ...
    'Position', [30, 250, 60, 270], ...
    'Port', '2');

% Electrical: di/dt = (V - R*i - Ke*v) / L
add_block('simulink/Math Operations/Sum', [plant '/Elec_Sum'], ...
    'Position', [120, 145, 150, 185], ...
    'Inputs', '+--');

add_block('simulink/Math Operations/Gain', [plant '/1_L'], ...
    'Position', [190, 147, 230, 183], ...
    'Gain', num2str(1/L));

add_block('simulink/Continuous/Integrator', [plant '/I_int'], ...
    'Position', [270, 150, 310, 180]);

add_block('simulink/Math Operations/Gain', [plant '/R_gain'], ...
    'Position', [250, 70, 290, 100], ...
    'Gain', num2str(R), ...
    'Orientation', 'left');

add_block('simulink/Math Operations/Gain', [plant '/Ke_gain'], ...
    'Position', [250, 280, 290, 310], ...
    'Gain', num2str(Ke), ...
    'Orientation', 'left');

% Mechanical: dv/dt = (Kf*i + F_dist - b*v - k*x) / m
add_block('simulink/Math Operations/Gain', [plant '/Kf_gain'], ...
    'Position', [360, 147, 400, 183], ...
    'Gain', num2str(Kf));

add_block('simulink/Math Operations/Sum', [plant '/Mech_Sum'], ...
    'Position', [460, 140, 490, 200], ...
    'Inputs', '++--');

add_block('simulink/Math Operations/Gain', [plant '/1_m'], ...
    'Position', [530, 152, 570, 188], ...
    'Gain', num2str(1/m));

add_block('simulink/Continuous/Integrator', [plant '/V_int'], ...
    'Position', [610, 155, 650, 185]);

add_block('simulink/Continuous/Integrator', [plant '/X_int'], ...
    'Position', [700, 155, 740, 185]);

add_block('simulink/Math Operations/Gain', [plant '/b_gain'], ...
    'Position', [610, 70, 650, 100], ...
    'Gain', num2str(b), ...
    'Orientation', 'left');

add_block('simulink/Math Operations/Gain', [plant '/k_gain'], ...
    'Position', [700, 70, 740, 100], ...
    'Gain', num2str(k), ...
    'Orientation', 'left');

% Output ports
add_block('simulink/Sources/Outport', [plant '/Position'], ...
    'Position', [800, 160, 830, 180]);

add_block('simulink/Sources/Outport', [plant '/Current'], ...
    'Position', [350, 50, 380, 70], ...
    'Port', '2');

add_block('simulink/Sources/Outport', [plant '/Velocity'], ...
    'Position', [700, 210, 730, 230], ...
    'Port', '3');

% Connect electrical subsystem
add_line(plant, 'V_in/1', 'Elec_Sum/1');
add_line(plant, 'Elec_Sum/1', '1_L/1');
add_line(plant, '1_L/1', 'I_int/1');
add_line(plant, 'I_int/1', 'R_gain/1');
add_line(plant, 'R_gain/1', 'Elec_Sum/2');

% Connect mechanical subsystem
add_line(plant, 'I_int/1', 'Kf_gain/1');
add_line(plant, 'Kf_gain/1', 'Mech_Sum/1');
add_line(plant, 'F_dist/1', 'Mech_Sum/2');
add_line(plant, 'Mech_Sum/1', '1_m/1');
add_line(plant, '1_m/1', 'V_int/1');
add_line(plant, 'V_int/1', 'X_int/1');
add_line(plant, 'V_int/1', 'b_gain/1');
add_line(plant, 'b_gain/1', 'Mech_Sum/3');
add_line(plant, 'X_int/1', 'k_gain/1');
add_line(plant, 'k_gain/1', 'Mech_Sum/4');

% Back-EMF feedback
add_line(plant, 'V_int/1', 'Ke_gain/1');
add_line(plant, 'Ke_gain/1', 'Elec_Sum/3');

% Connect outputs
add_line(plant, 'X_int/1', 'Position/1');
add_line(plant, 'I_int/1', 'Current/1');
add_line(plant, 'V_int/1', 'Velocity/1');

set_param([modelName '/VCM_Plant'], 'Position', [350, 170, 550, 260]);

%% =========================================
%  Disturbance Source
%  =========================================
add_block('simulink/Sources/Sine Wave', [modelName '/Vibration_Disturbance'], ...
    'Position', [250, 280, 300, 310], ...
    'Amplitude', num2str(F_dist_amp), ...
    'Frequency', num2str(2*pi*F_dist_freq));

%% =========================================
%  Connect Main System
%  =========================================
add_line(modelName, 'Position_Ref/1', 'Error_Sum/1');
add_line(modelName, 'Error_Sum/1', 'PID/1');
add_line(modelName, 'PID/1', 'VCM_Plant/1');
add_line(modelName, 'Vibration_Disturbance/1', 'VCM_Plant/2');

% Position feedback
add_line(modelName, 'VCM_Plant/1', 'Error_Sum/2');

%% =========================================
%  Scopes and Data Export
%  =========================================
add_block('simulink/Sinks/Scope', [modelName '/Position_Scope'], ...
    'Position', [650, 170, 680, 200]);

add_block('simulink/Sinks/Scope', [modelName '/Current_Scope'], ...
    'Position', [650, 220, 680, 250]);

add_block('simulink/Sinks/To Workspace', [modelName '/Pos_WS'], ...
    'Position', [650, 100, 710, 130], ...
    'VariableName', 'sys_position', ...
    'SaveFormat', 'Timeseries');

add_block('simulink/Sinks/To Workspace', [modelName '/Cur_WS'], ...
    'Position', [650, 280, 710, 310], ...
    'VariableName', 'sys_current', ...
    'SaveFormat', 'Timeseries');

add_block('simulink/Sinks/To Workspace', [modelName '/Vel_WS'], ...
    'Position', [650, 330, 710, 360], ...
    'VariableName', 'sys_velocity', ...
    'SaveFormat', 'Timeseries');

add_line(modelName, 'VCM_Plant/1', 'Position_Scope/1');
add_line(modelName, 'VCM_Plant/1', 'Pos_WS/1');
add_line(modelName, 'VCM_Plant/2', 'Current_Scope/1');
add_line(modelName, 'VCM_Plant/2', 'Cur_WS/1');
add_line(modelName, 'VCM_Plant/3', 'Vel_WS/1');

%% Set simulation parameters
set_param(modelName, 'StopTime', num2str(Tsim));
set_param(modelName, 'SolverType', 'Variable-step');
set_param(modelName, 'Solver', 'ode45');
set_param(modelName, 'MaxStep', num2str(Ts));

%% Save model
save_system(modelName, modelPath);
fprintf('Full system model saved to: %s\n', modelPath);
