%% Build Vibration Analysis Simulink Model Programmatically
% This script creates the vibration analysis Simulink model.
% Includes SDOF and 2-DOF mass-spring-damper systems with
% external disturbance inputs.
%
% SDOF: m*x'' + b*x' + k*x = F_ext(t)
% 2-DOF: M*X'' + B*X' + K*X = F_ext(t)

% Load parameters
run('vcm_parameters.m');

%% Create new Simulink model
modelName = 'vcm_vibration_model';
modelPath = fullfile('..', 'models', [modelName, '.slx']);

if bdIsLoaded(modelName)
    close_system(modelName, 0);
end

new_system(modelName);
open_system(modelName);

%% =========================================
%  SDOF Vibration Subsystem
%  =========================================

% Create SDOF subsystem
add_block('simulink/Ports & Subsystems/Subsystem', [modelName '/SDOF_System']);
% Delete default content
delete_line([modelName '/SDOF_System'], 'In1/1', 'Out1/1');
delete_block([modelName '/SDOF_System/In1']);
delete_block([modelName '/SDOF_System/Out1']);

% Add blocks inside SDOF subsystem
subsys = [modelName '/SDOF_System'];

add_block('simulink/Sources/Inport', [subsys '/Force_In'], ...
    'Position', [50, 150, 80, 170]);

add_block('simulink/Math Operations/Sum', [subsys '/Sum1'], ...
    'Position', [150, 145, 180, 185], ...
    'Inputs', '+--');

add_block('simulink/Math Operations/Gain', [subsys '/1_over_m'], ...
    'Position', [220, 147, 270, 183], ...
    'Gain', num2str(1/m));

add_block('simulink/Continuous/Integrator', [subsys '/Vel_Int'], ...
    'Position', [310, 150, 350, 180]);

add_block('simulink/Continuous/Integrator', [subsys '/Pos_Int'], ...
    'Position', [400, 150, 440, 180]);

add_block('simulink/Math Operations/Gain', [subsys '/Damping'], ...
    'Position', [310, 60, 350, 90], ...
    'Gain', num2str(b), ...
    'Orientation', 'left');

add_block('simulink/Math Operations/Gain', [subsys '/Stiffness'], ...
    'Position', [400, 60, 440, 90], ...
    'Gain', num2str(k), ...
    'Orientation', 'left');

add_block('simulink/Sources/Outport', [subsys '/Pos_Out'], ...
    'Position', [500, 155, 530, 175]);

add_block('simulink/Sources/Outport', [subsys '/Vel_Out'], ...
    'Position', [500, 105, 530, 125], ...
    'Port', '2');

% Connect SDOF subsystem
add_line(subsys, 'Force_In/1', 'Sum1/1');
add_line(subsys, 'Sum1/1', '1_over_m/1');
add_line(subsys, '1_over_m/1', 'Vel_Int/1');
add_line(subsys, 'Vel_Int/1', 'Pos_Int/1');
add_line(subsys, 'Vel_Int/1', 'Damping/1');
add_line(subsys, 'Damping/1', 'Sum1/2');
add_line(subsys, 'Pos_Int/1', 'Stiffness/1');
add_line(subsys, 'Stiffness/1', 'Sum1/3');
add_line(subsys, 'Pos_Int/1', 'Pos_Out/1');
add_line(subsys, 'Vel_Int/1', 'Vel_Out/1');

set_param([modelName '/SDOF_System'], 'Position', [250, 130, 400, 200]);

%% =========================================
%  Disturbance Sources
%  =========================================

% Sinusoidal disturbance
add_block('simulink/Sources/Sine Wave', [modelName '/Sine_Disturbance'], ...
    'Position', [50, 90, 100, 120], ...
    'Amplitude', num2str(F_dist_amp), ...
    'Frequency', num2str(2*pi*F_dist_freq));

% Step disturbance (impulse-like)
add_block('simulink/Sources/Step', [modelName '/Step_Disturbance'], ...
    'Position', [50, 150, 100, 180], ...
    'Time', '0.01', ...
    'After', num2str(F_dist_amp));

% Random noise disturbance
add_block('simulink/Sources/Band-Limited White Noise', [modelName '/Random_Disturbance'], ...
    'Position', [50, 210, 100, 240], ...
    'Cov', num2str(F_dist_amp^2), ...
    'Ts', num2str(Ts));

% Source selector (Manual Switch for choosing disturbance type)
add_block('simulink/Signal Routing/Multiport Switch', [modelName '/Disturbance_Selector'], ...
    'Position', [160, 135, 200, 205], ...
    'Inputs', '3');

add_block('simulink/Sources/Constant', [modelName '/Select_Source'], ...
    'Position', [100, 45, 140, 65], ...
    'Value', '1');

%% Connect disturbance sources
add_line(modelName, 'Select_Source/1', 'Disturbance_Selector/1');
add_line(modelName, 'Sine_Disturbance/1', 'Disturbance_Selector/2');
add_line(modelName, 'Step_Disturbance/1', 'Disturbance_Selector/3');
add_line(modelName, 'Random_Disturbance/1', 'Disturbance_Selector/4');
add_line(modelName, 'Disturbance_Selector/1', 'SDOF_System/1');

%% =========================================
%  Output & Visualization
%  =========================================
add_block('simulink/Sinks/Scope', [modelName '/Position_Scope'], ...
    'Position', [480, 130, 510, 160]);

add_block('simulink/Sinks/Scope', [modelName '/Velocity_Scope'], ...
    'Position', [480, 180, 510, 210]);

add_block('simulink/Sinks/To Workspace', [modelName '/Position_WS'], ...
    'Position', [480, 250, 540, 280], ...
    'VariableName', 'vib_position', ...
    'SaveFormat', 'Timeseries');

add_block('simulink/Sinks/To Workspace', [modelName '/Velocity_WS'], ...
    'Position', [480, 300, 540, 330], ...
    'VariableName', 'vib_velocity', ...
    'SaveFormat', 'Timeseries');

%% Connect outputs
add_line(modelName, 'SDOF_System/1', 'Position_Scope/1');
add_line(modelName, 'SDOF_System/2', 'Velocity_Scope/1');
add_line(modelName, 'SDOF_System/1', 'Position_WS/1');
add_line(modelName, 'SDOF_System/2', 'Velocity_WS/1');

%% Set simulation parameters
set_param(modelName, 'StopTime', num2str(Tsim));
set_param(modelName, 'SolverType', 'Variable-step');
set_param(modelName, 'Solver', 'ode45');
set_param(modelName, 'MaxStep', num2str(Ts));

%% Save model
save_system(modelName, modelPath);
fprintf('Vibration model saved to: %s\n', modelPath);
