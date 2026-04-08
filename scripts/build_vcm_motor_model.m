%% Build VCM Motor Simulink Model Programmatically
% This script creates the VCM motor Simulink model using MATLAB commands.
% The model implements the electromechanical equations of the VCM.
%
% Electrical: V = R*i + L*di/dt + Ke*v
% Mechanical: Kf*i = m*dv/dt + b*v + k*x

% Load parameters
run('vcm_parameters.m');

%% Create new Simulink model
modelName = 'vcm_motor_model';
modelPath = fullfile('..', 'models', [modelName, '.slx']);

% Close model if open
if bdIsLoaded(modelName)
    close_system(modelName, 0);
end

new_system(modelName);
open_system(modelName);

%% Add Blocks - Input
add_block('simulink/Sources/Step', [modelName '/Voltage_Input'], ...
    'Position', [50, 150, 100, 180], ...
    'Time', '0.001', ...
    'After', num2str(V_in), ...
    'SampleTime', '0');

%% Electrical Subsystem
% V - R*i - Ke*v = L*di/dt  =>  di/dt = (V - R*i - Ke*v) / L
add_block('simulink/Math Operations/Sum', [modelName '/Elec_Sum'], ...
    'Position', [200, 145, 230, 185], ...
    'Inputs', '+--');

add_block('simulink/Math Operations/Gain', [modelName '/Resistance'], ...
    'Position', [300, 60, 340, 90], ...
    'Gain', num2str(R), ...
    'Orientation', 'left');

add_block('simulink/Math Operations/Gain', [modelName '/BackEMF_Gain'], ...
    'Position', [300, 250, 340, 280], ...
    'Gain', num2str(Ke), ...
    'Orientation', 'left');

add_block('simulink/Math Operations/Gain', [modelName '/Inductance_Inv'], ...
    'Position', [280, 147, 330, 183], ...
    'Gain', num2str(1/L));

add_block('simulink/Continuous/Integrator', [modelName '/Current_Integrator'], ...
    'Position', [380, 150, 420, 180]);

%% Mechanical Subsystem
% Kf*i - b*v - k*x = m*dv/dt  =>  dv/dt = (Kf*i - b*v - k*x) / m
add_block('simulink/Math Operations/Gain', [modelName '/Force_Constant'], ...
    'Position', [480, 147, 530, 183], ...
    'Gain', num2str(Kf));

add_block('simulink/Math Operations/Sum', [modelName '/Mech_Sum'], ...
    'Position', [580, 145, 610, 185], ...
    'Inputs', '+--');

add_block('simulink/Math Operations/Gain', [modelName '/Mass_Inv'], ...
    'Position', [650, 147, 700, 183], ...
    'Gain', num2str(1/m));

add_block('simulink/Continuous/Integrator', [modelName '/Velocity_Integrator'], ...
    'Position', [740, 150, 780, 180]);

add_block('simulink/Continuous/Integrator', [modelName '/Position_Integrator'], ...
    'Position', [840, 150, 880, 180]);

add_block('simulink/Math Operations/Gain', [modelName '/Damping'], ...
    'Position', [700, 60, 740, 90], ...
    'Gain', num2str(b), ...
    'Orientation', 'left');

add_block('simulink/Math Operations/Gain', [modelName '/Spring'], ...
    'Position', [700, 250, 740, 280], ...
    'Gain', num2str(k), ...
    'Orientation', 'left');

%% Output Scopes
add_block('simulink/Sinks/Scope', [modelName '/Current_Scope'], ...
    'Position', [480, 50, 510, 80]);

add_block('simulink/Sinks/Scope', [modelName '/Velocity_Scope'], ...
    'Position', [840, 50, 870, 80]);

add_block('simulink/Sinks/Scope', [modelName '/Position_Scope'], ...
    'Position', [940, 147, 970, 183]);

%% To Workspace blocks for data export
add_block('simulink/Sinks/To Workspace', [modelName '/Current_Out'], ...
    'Position', [480, 220, 540, 250], ...
    'VariableName', 'current_data', ...
    'SaveFormat', 'Timeseries');

add_block('simulink/Sinks/To Workspace', [modelName '/Velocity_Out'], ...
    'Position', [840, 220, 900, 250], ...
    'VariableName', 'velocity_data', ...
    'SaveFormat', 'Timeseries');

add_block('simulink/Sinks/To Workspace', [modelName '/Position_Out'], ...
    'Position', [940, 220, 1000, 250], ...
    'VariableName', 'position_data', ...
    'SaveFormat', 'Timeseries');

%% Connect Blocks - Electrical
add_line(modelName, 'Voltage_Input/1', 'Elec_Sum/1');
add_line(modelName, 'Elec_Sum/1', 'Inductance_Inv/1');
add_line(modelName, 'Inductance_Inv/1', 'Current_Integrator/1');
add_line(modelName, 'Current_Integrator/1', 'Resistance/1');
add_line(modelName, 'Resistance/1', 'Elec_Sum/2');

%% Connect Blocks - Mechanical
add_line(modelName, 'Current_Integrator/1', 'Force_Constant/1');
add_line(modelName, 'Force_Constant/1', 'Mech_Sum/1');
add_line(modelName, 'Mech_Sum/1', 'Mass_Inv/1');
add_line(modelName, 'Mass_Inv/1', 'Velocity_Integrator/1');
add_line(modelName, 'Velocity_Integrator/1', 'Position_Integrator/1');
add_line(modelName, 'Velocity_Integrator/1', 'Damping/1');
add_line(modelName, 'Damping/1', 'Mech_Sum/2');
add_line(modelName, 'Position_Integrator/1', 'Spring/1');
add_line(modelName, 'Spring/1', 'Mech_Sum/3');

%% Connect Back-EMF feedback
add_line(modelName, 'Velocity_Integrator/1', 'BackEMF_Gain/1');
add_line(modelName, 'BackEMF_Gain/1', 'Elec_Sum/3');

%% Connect Scopes and Outputs
add_line(modelName, 'Current_Integrator/1', 'Current_Scope/1');
add_line(modelName, 'Current_Integrator/1', 'Current_Out/1');
add_line(modelName, 'Velocity_Integrator/1', 'Velocity_Scope/1');
add_line(modelName, 'Velocity_Integrator/1', 'Velocity_Out/1');
add_line(modelName, 'Position_Integrator/1', 'Position_Scope/1');
add_line(modelName, 'Position_Integrator/1', 'Position_Out/1');

%% Set simulation parameters
set_param(modelName, 'StopTime', num2str(Tsim));
set_param(modelName, 'SolverType', 'Variable-step');
set_param(modelName, 'Solver', 'ode45');
set_param(modelName, 'MaxStep', num2str(Ts));

%% Save model
save_system(modelName, modelPath);
fprintf('VCM Motor model saved to: %s\n', modelPath);
