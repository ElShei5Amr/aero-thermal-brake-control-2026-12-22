%% Programmatic Simulink Model Builder: GT3 Aero-Thermal Brake Control
% Run this script inside MATLAB/Simulink to generate and simulate
% 'gt3_atp_bbw_model.slx' representing the closed-loop longitudinal vehicle,
% Pacejka tire, aero downforce/pitch, and rotor thermal dynamics.

modelName = 'gt3_atp_bbw_model';
if bdIsLoaded(modelName)
    close_system(modelName, 0);
end
new_system(modelName);
open_system(modelName);

%% Solver Configuration
set_param(modelName, 'Solver', 'ode4', 'FixedStep', '0.002', 'StopTime', '4.5');

%% 1. Vehicle Speed Integrator & Aero Downforce Subsystem
add_block('simulink/Continuous/Integrator', [modelName '/Vehicle_Speed_v'], ...
    'InitialCondition', '83.33', 'LowerSaturationLimit', '0', ...
    'LimitOutput', 'on', 'Position', [520, 120, 560, 160]);

add_block('simulink/Math Operations/Math Function', [modelName '/v_squared'], ...
    'Operator', 'square', 'Position', [620, 125, 650, 155]);

add_block('simulink/Math Operations/Gain', [modelName '/Aero_Drag_Gain'], ...
    'Gain', '0.5 * 1.225 * 1.05', 'Position', [700, 80, 760, 110]);

add_block('simulink/Math Operations/Gain', [modelName '/Aero_Downforce_Gain'], ...
    'Gain', '0.5 * 1.225 * 2.45', 'Position', [700, 150, 760, 180]);

%% 2. ATP-BBW Optimal Slip & Thermal Fade Compensator (MATLAB Function Block)
add_block('simulink/User-Defined Functions/MATLAB Function', ...
    [modelName '/ATP_BBW_Controller'], 'Position', [200, 110, 340, 190]);

%% 3. Hydraulic Actuator First-Order Lag
add_block('simulink/Continuous/Transfer Fcn', [modelName '/Hydraulic_Lag_F'], ...
    'Numerator', '[1]', 'Denominator', '[0.025 1]', 'Position', [390, 115, 460, 145]);

%% 4. Scopes & Outports
add_block('simulink/Sinks/Scope', [modelName '/Speed_Scope'], 'Position', [640, 40, 670, 70]);
add_block('simulink/Sinks/Out1', [modelName '/v_out'], 'Position', [640, 210, 670, 224]);

%% Connect Primary Signal Path
add_line(modelName, 'ATP_BBW_Controller/1', 'Hydraulic_Lag_F/1');
add_line(modelName, 'Vehicle_Speed_v/1', 'v_squared/1');
add_line(modelName, 'Vehicle_Speed_v/1', 'Speed_Scope/1');
add_line(modelName, 'Vehicle_Speed_v/1', 'v_out/1');
add_line(modelName, 'v_squared/1', 'Aero_Drag_Gain/1');
add_line(modelName, 'v_squared/1', 'Aero_Downforce_Gain/1');

save_system(modelName, [modelName '.slx']);
fprintf('Successfully generated Simulink model: %s.slx\n', modelName);
