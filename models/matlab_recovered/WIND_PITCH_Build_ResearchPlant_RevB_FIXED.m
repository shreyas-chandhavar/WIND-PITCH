%% WIND-PITCH | Research Plant Rev B (fixed filter wiring)
% Output: WIND_PITCH_ResearchPlant_RevB_Fixed_Auto.slx (or numbered copy)
%
% NREL 5-MW reference turbine, with selectable constant-power or constant-torque
% Region 3 generator strategy. Test: uniform wind 15 -> 15.5 m/s at t=2s.
% Pitch fixed at its 15m/s equilibrium; actuator dynamics remain in the loop.
% Adds speed measurement lag, domain checks, power and torque logging.
% This is NOT a complete aeroelastic or experimentally validated turbine model.
% No speed PI controller is installed yet.
%
% HOW TO USE IN MATLAB ONLINE (R2026b):
%   1) Put this .m file in MATLAB Drive, alongside
%      WIND_PITCH_AeroData_v01.mat (already generated in Phase 1B).
%   2) Open this script and click Run.
%   3) It creates, saves, and simulates a genuine editable .slx file.
%
% Source for Cq aerodynamic data:
% https://github.com/NatLabRockies/ROSCO/blob/main/Examples/Test_Cases/NREL-5MW/Cp_Ct_Cq.NREL5MW.txt
% Model architecture: single rigid drivetrain, ideal gearbox,
% selectable Region-3 constant mechanical power / constant torque generator,
% uniform wind input, and bounded collective pitch actuator.

%% 1. Reference data and physical assumptions
fprintf('\nWIND-PITCH | Research Plant Rev B builder\n');

if isfile('WIND_PITCH_AeroData_v01.mat')
    data = load('WIND_PITCH_AeroData_v01.mat', 'Cq', 'TSR', 'pitch_deg');
    Cq = data.Cq;
    TSR = data.TSR(:)';
    pitch_deg = data.pitch_deg(:)';
    fprintf('Loaded existing WIND_PITCH_AeroData_v01.mat\n');
elseif isfile('Cp_Ct_Cq.NREL5MW.txt')
    [Cq, TSR, pitch_deg] = readCqTable('Cp_Ct_Cq.NREL5MW.txt');
    fprintf('Loaded raw Cp_Ct_Cq.NREL5MW.txt\n');
else
    error(['Aerodynamic reference data are missing. Place ' ...
        'WIND_PITCH_AeroData_v01.mat or Cp_Ct_Cq.NREL5MW.txt ' ...
        'in the same MATLAB Drive folder as this script.']);
end

assert(isequal(size(Cq), [26 36]), 'Expected Cq table size 26 x 36.');
assert(numel(TSR)==26 && numel(pitch_deg)==36, 'Aerodynamic axes do not match table.');
assert(all(isfinite(Cq(:))), 'Non-finite aerodynamic coefficient.');
assert(all(diff(TSR)>0) && all(diff(pitch_deg)>0), 'Breakpoints must increase.');

% Reference quantities, explicitly low-/high-speed shaft consistent
R = 63;                      % Rotor radius [m]
rho = 1.225;                 % Air density [kg/m^3]
N = 97;                      % Gearbox high-speed / low-speed ratio [-]
J_rotor_LSS = 38759228;      % Rotor inertia about low-speed shaft [kg*m^2]
J_gen_HSS = 534.116;         % Generator inertia about high-speed shaft [kg*m^2]
J_eq_LSS = J_rotor_LSS + N^2*J_gen_HSS;
omega_rated_rpm = 12.1;      % Rated rotor speed [rpm]
omega_rated = omega_rated_rpm*2*pi/60; % [rad/s]
T_gen_rated_HSS = 43093.55;  % Generator resisting torque at HSS [N*m]
eta_gen = 0.944;             % Electrical efficiency assumption [-]

% Research wind-disturbance case: uniform wind step, a modelling simplification
U_initial = 15;              % [m/s]
U_final = 15.5;             % [m/s]
wind_step_time = 2;          % [s]

% Obtain fixed pitch from torque equilibrium at U=15 m/s
lambda0 = omega_rated*R/U_initial;
Cq_required = (N*T_gen_rated_HSS)/ ...
    (0.5*rho*pi*R^3*U_initial^2);
Cq_fun = @(beta) interp2(pitch_deg,TSR,Cq,beta,lambda0,'linear');
assert((Cq_fun(10)-Cq_required)*(Cq_fun(11)-Cq_required) <= 0, ...
    'Equilibrium pitch is not bracketed between 10 and 11 degrees.');
beta_eq = fzero(@(b) Cq_fun(b)-Cq_required,[10 11]);

fprintf('Wind step %.2f -> %.2f m/s at t = %.2f s\n',U_initial,U_final,wind_step_time);
fprintf('Equivalent LSS inertia: %.3f kg*m^2\n',J_eq_LSS);
fprintf('Equilibrium pitch: %.6f deg; initial TSR: %.6f\n',beta_eq,lambda0);
fprintf('Torque coefficient at equilibrium: %.8f\n',Cq_fun(beta_eq));


%% Actuator capability retained from Phase 2A
% NREL reference: collective pitch absolute rate <=8 deg/s, angle 0..90 deg.
% tau_act_s = 0.30 s is HYPOTHETICAL for sensitivity testing; not a
% measured or NREL-specified pitch-actuator response time.
tau_act_s = 0.30;                   % [s], hypothetical
pitch_max_rate_deg_s = 8.0;         % [deg/s], NREL reference limit
pitch_min_deg = 0;                  % [deg], NREL reference
pitch_max_deg = 90;                 % [deg], NREL reference
pitch_step_time = 2.0;              % [s], hypothetical test command
pitch_step_deg = 0.0;               % [deg], hold equilibrium pitch for wind test
pitch_command_initial = beta_eq;
pitch_command_final = beta_eq + pitch_step_deg;
assert(pitch_command_final <= pitch_max_deg, ...
    'Requested test pitch exceeds actuator angle limit.');
fprintf('Pitch command: %.4f -> %.4f deg at t=%.2f s\n', ...
    pitch_command_initial,pitch_command_final,pitch_step_time);
fprintf('Actuator: tau=%.3f s [hypothetical]; rate=+/-%.1f deg/s\n', ...
    tau_act_s,pitch_max_rate_deg_s);

%% Revised reference inputs and assumptions
% Rated mechanical power (through ideal gearbox) used by Region 3 power law.
P_mech_rated_W = T_gen_rated_HSS*N*omega_rated;
generator_mode = 1;         % 1 = constant mechanical power, 0 = constant HSS torque
% Upper torque limit: NREL baseline generator 110% of rated high-speed torque.
% This is included as a torque ceiling, NOT yet the reference slew-rate model.
T_gen_max_HSS = 1.10*T_gen_rated_HSS;
% Numerical guard protects 1/omega near zero. Domain below this point is NOT VALID.
omega_guard_gen_rad_s = 0.70*N*omega_rated;
% Sensor first-order lag: hypothetical, not the NREL filter specification.
tau_meas_s = 0.20;          % [s], hypothetical plant study input
fprintf('Generator Region 3 mode: %d (1 constant power, 0 constant torque)\n',generator_mode);
fprintf('Mechanical power setpoint: %.6f MW\n',P_mech_rated_W/1e6);
fprintf('Speed measurement filter: tau %.3f s [hypothetical, state-space]\n',tau_meas_s);

%% 2. Choose a new filename (never overwrite an existing model)
base = 'WIND_PITCH_ResearchPlant_RevB_Fixed_Auto';
mdl = base;
copyIndex = 1;
while bdIsLoaded(mdl) || isfile([mdl '.slx'])
    mdl = sprintf('%s_%02d',base,copyIndex);
    copyIndex = copyIndex+1;
end

new_system(mdl, 'Model');
set_param(mdl, 'Solver','ode45', 'StartTime','0', ...
    'StopTime','10', 'MaxStep','0.05', ...
    'RelTol','1e-7','AbsTol','1e-9', ...
    'ReturnWorkspaceOutputs','on');

% Use the MODEL WORKSPACE so the .slx is standalone after saving.
% No need to run another script every time the model is opened.
mws = get_param(mdl,'ModelWorkspace');
parameters = {
    'Cq',Cq; 'TSR',TSR; 'pitch_deg',pitch_deg;
    'R',R; 'rho',rho; 'N',N; 'J_eq_LSS',J_eq_LSS;
    'T_gen_rated_HSS',T_gen_rated_HSS;
    'omega_rated',omega_rated; 'omega_rated_rpm',omega_rated_rpm;
    'U_initial',U_initial; 'U_final',U_final;
    'wind_step_time',wind_step_time; 'beta_eq',beta_eq;
    'tau_act_s',tau_act_s; 'pitch_max_rate_deg_s',pitch_max_rate_deg_s;
    'pitch_min_deg',pitch_min_deg; 'pitch_max_deg',pitch_max_deg;
    'pitch_step_time',pitch_step_time;
    'pitch_command_initial',pitch_command_initial;
    'pitch_command_final',pitch_command_final;
    'eta_gen',eta_gen; 'P_mech_rated_W',P_mech_rated_W;
    'generator_mode',generator_mode; 'T_gen_max_HSS',T_gen_max_HSS;
    'omega_guard_gen_rad_s',omega_guard_gen_rad_s; 'tau_meas_s',tau_meas_s};
for k=1:size(parameters,1)
    assignin(mws,parameters{k,1},parameters{k,2});
end

%% 3. Main model: same verified NREL Cq drivetrain + new actuator
% Separate self-contained .slx; does not modify earlier verified v04 model.
add_block('simulink/Sources/Step',[mdl '/Wind_Step_mps'], ...
    'Position',[75 160 160 205], 'Time','wind_step_time', ...
    'Before','U_initial','After','U_final');
add_block('simulink/Sources/Step',[mdl '/Pitch_Command_Step_deg'], ...
    'Position',[75 360 160 405], ...
    'Time','pitch_step_time', ...
    'Before','pitch_command_initial','After','pitch_command_final');

add_block('simulink/Ports & Subsystems/Subsystem', ...
    [mdl '/Collective_Pitch_Actuator'], 'Position',[270 315 500 470]);
add_block('simulink/Ports & Subsystems/Subsystem', ...
    [mdl '/Aerodynamic_Cq_Torque'], 'Position',[610 150 810 310]);

add_block('simulink/Ports & Subsystems/Subsystem',[mdl '/Generator_Region3'], ...
    'Position',[605 520 815 615]);
add_block('simulink/Math Operations/Gain',[mdl '/Gearbox_N'], ...
    'Position',[850 530 920 575], 'Gain','N');
add_block('simulink/Math Operations/Sum',[mdl '/Torque_Balance'], ...
    'Position',[925 295 973 357], 'Inputs','+-');
add_block('simulink/Math Operations/Gain',[mdl '/Inverse_Inertia'], ...
    'Position',[1020 300 1120 352], 'Gain','1/J_eq_LSS');
add_block('simulink/Continuous/Integrator',[mdl '/Rotor_Speed_rad_s'], ...
    'Position',[1180 300 1240 352], 'InitialCondition','omega_rated');
add_block('simulink/Math Operations/Gain',[mdl '/rad_s_to_rpm'], ...
    'Position',[1310 300 1390 352], 'Gain','60/(2*pi)');
add_block('simulink/Sinks/Scope',[mdl '/Rotor_Speed_Scope'], ...
    'Position',[1490 294 1545 354]);
add_block('simulink/Sinks/Display',[mdl '/Cq_Display'], ...
    'Position',[850 150 935 185]);
add_block('simulink/Sinks/To Workspace',[mdl '/RotorSpeed_Log'], ...
    'Position',[1455 405 1640 440], ...
    'VariableName','WIND_PITCH_rotor_rpm','SaveFormat','Timeseries');
add_block('simulink/Ports & Subsystems/Subsystem',[mdl '/Speed_Measurement_Filter'], ...
    'Position',[1320 145 1530 225]);
add_block('simulink/Sinks/To Workspace',[mdl '/Measured_Speed_Log'], ...
    'Position',[1580 150 1780 185], ...
    'VariableName','WIND_PITCH_omega_measured_rad_s','SaveFormat','Timeseries');
add_block('simulink/Sinks/To Workspace',[mdl '/GenPower_Log'], ...
    'Position',[1060 600 1260 635], ...
    'VariableName','WIND_PITCH_generator_electric_power_W','SaveFormat','Timeseries');
add_block('simulink/Sinks/To Workspace',[mdl '/GenTorque_Log'], ...
    'Position',[1020 680 1210 715], ...
    'VariableName','WIND_PITCH_gen_torque_HSS_Nm','SaveFormat','Timeseries');
add_block('simulink/Sinks/To Workspace',[mdl '/TSR_Log'], ...
    'Position',[880 105 1060 140], ...
    'VariableName','WIND_PITCH_TSR','SaveFormat','Timeseries');
add_block('simulink/Sinks/To Workspace',[mdl '/Wind_Log'], ...
    'Position',[230 180 420 215], ...
    'VariableName','WIND_PITCH_wind_mps','SaveFormat','Timeseries');


% Track command, actual pitch, and actual pitch rate separately.
add_block('simulink/Signal Routing/Mux',[mdl '/Pitch_Overlay_Mux'], ...
    'Position',[670 365 678 427], 'Inputs','2');
add_block('simulink/Sinks/Scope',[mdl '/Command_vs_Actual_Pitch_Scope'], ...
    'Position',[785 365 835 425]);
add_block('simulink/Sinks/Scope',[mdl '/Pitch_Rate_Scope'], ...
    'Position',[785 450 835 500]);
add_block('simulink/Sinks/To Workspace',[mdl '/Pitch_Command_Log'], ...
    'Position',[830 605 1010 640], ...
    'VariableName','WIND_PITCH_pitch_command_deg','SaveFormat','Timeseries');
add_block('simulink/Sinks/To Workspace',[mdl '/Pitch_Actual_Log'], ...
    'Position',[830 660 1010 695], ...
    'VariableName','WIND_PITCH_pitch_actual_deg','SaveFormat','Timeseries');
add_block('simulink/Sinks/To Workspace',[mdl '/Pitch_Rate_Log'], ...
    'Position',[830 715 1010 750], ...
    'VariableName','WIND_PITCH_pitch_rate_deg_s','SaveFormat','Timeseries');
add_block('simulink/Sinks/To Workspace',[mdl '/Pitch_Rate_Unlimited_Log'], ...
    'Position',[830 770 1035 805], ...
    'VariableName','WIND_PITCH_pitch_unlimited_rate_deg_s', ...
    'SaveFormat','Timeseries');

%% 4. Build the aerodynamic subsystem (correct Cq and shaft units)
sub = [mdl '/Aerodynamic_Cq_Torque'];
% A fresh Subsystem may contain default In1/Out1 blocks; remove them.
old = find_system(sub,'SearchDepth',1,'Type','Block');
for k=1:numel(old)
    if ~strcmp(old{k},sub)
        delete_block(old{k});
    end
end

add_block('simulink/Ports & Subsystems/In1',[sub '/Omega_rad_s'], ...
    'Position',[35 65 65 85],'Port','1');
add_block('simulink/Ports & Subsystems/In1',[sub '/Wind_U_mps'], ...
    'Position',[35 195 65 215],'Port','2');
add_block('simulink/Ports & Subsystems/In1',[sub '/Pitch_deg'], ...
    'Position',[35 328 65 348],'Port','3');

add_block('simulink/Math Operations/Gain',[sub '/Rotor_Tip_Speed'], ...
    'Position',[125 55 205 100],'Gain','R');
add_block('simulink/Math Operations/Product',[sub '/Compute_TSR'], ...
    'Position',[258 83 301 151],'Inputs','*/');
add_block('simulink/Lookup Tables/2-D Lookup Table',[sub '/Cq_Lookup'], ...
    'Position',[396 110 544 265], ...
    'Table','Cq', ...
    'BreakpointsForDimension1','TSR', ...
    'BreakpointsForDimension2','pitch_deg', ...
    'InterpMethod','Linear point-slope', ...
    'ExtrapMethod','Clip');
add_block('simulink/Math Operations/Product',[sub '/Cq_times_U2'], ...
    'Position',[630 156 678 248],'Inputs','***');
add_block('simulink/Math Operations/Gain',[sub '/Torque_Factor'], ...
    'Position',[747 174 858 228],'Gain','0.5*rho*pi*R^3');

add_block('simulink/Ports & Subsystems/Out1',[sub '/T_aero_Nm'], ...
    'Position',[935 190 965 210],'Port','1');
add_block('simulink/Ports & Subsystems/Out1',[sub '/Cq_value'], ...
    'Position',[935 295 965 315],'Port','2');
add_block('simulink/Ports & Subsystems/Out1',[sub '/TSR_value'], ...
    'Position',[935 370 965 390],'Port','3');

% Explicit order: TSR input u1 = Omega*R/U ; pitch input u2 = degrees.
connectLine(sub,'Omega_rad_s/1','Rotor_Tip_Speed/1');
connectLine(sub,'Rotor_Tip_Speed/1','Compute_TSR/1');
connectLine(sub,'Wind_U_mps/1','Compute_TSR/2');
connectLine(sub,'Compute_TSR/1','Cq_Lookup/1');
connectLine(sub,'Pitch_deg/1','Cq_Lookup/2');

connectLine(sub,'Cq_Lookup/1','Cq_times_U2/1');
connectLine(sub,'Wind_U_mps/1','Cq_times_U2/2');
connectLine(sub,'Wind_U_mps/1','Cq_times_U2/3');
connectLine(sub,'Cq_times_U2/1','Torque_Factor/1');
connectLine(sub,'Torque_Factor/1','T_aero_Nm/1');
connectLine(sub,'Cq_Lookup/1','Cq_value/1');
connectLine(sub,'Compute_TSR/1','TSR_value/1');

%% 5. Actuator: bounded command -> lag-based rate demand -> rate
% saturation -> limited integrator for actual pitch angle (all degrees).
% This structure enforces the rate limit on the STATE derivative, not
% downstream of a first-order Transfer Fcn. This is important for future
% anti-windup and physically interpretable rate limiting.
act = [mdl '/Collective_Pitch_Actuator'];
old = find_system(act,'SearchDepth',1,'Type','Block');
for k=1:numel(old)
    if ~strcmp(old{k},act)
        delete_block(old{k});
    end
end
add_block('simulink/Ports & Subsystems/In1',[act '/Pitch_Command_deg'], ...
    'Position',[35 125 65 145], 'Port','1');
add_block('simulink/Discontinuities/Saturation',[act '/Command_Angle_Limits'], ...
    'Position',[110 109 185 161], ...
    'UpperLimit','pitch_max_deg','LowerLimit','pitch_min_deg');
add_block('simulink/Math Operations/Sum',[act '/Pitch_Error'], ...
    'Position',[235 117 279 163],'Inputs','+-');
add_block('simulink/Math Operations/Gain',[act '/Inverse_Time_Constant'], ...
    'Position',[330 115 410 165],'Gain','1/tau_act_s');
add_block('simulink/Discontinuities/Saturation',[act '/Pitch_Rate_Limits'], ...
    'Position',[460 115 535 165], ...
    'UpperLimit','pitch_max_rate_deg_s', ...
    'LowerLimit','-pitch_max_rate_deg_s');
add_block('simulink/Continuous/Integrator',[act '/Actual_Pitch_Integrator'], ...
    'Position',[590 115 640 165], ...
    'InitialCondition','beta_eq', ...
    'LimitOutput','on', ...
    'UpperSaturationLimit','pitch_max_deg', ...
    'LowerSaturationLimit','pitch_min_deg');
add_block('simulink/Ports & Subsystems/Out1',[act '/Actual_Pitch_deg'], ...
    'Position',[735 125 765 145],'Port','1');
add_block('simulink/Ports & Subsystems/Out1',[act '/Actual_Rate_deg_s'], ...
    'Position',[735 235 765 255],'Port','2');
add_block('simulink/Ports & Subsystems/Out1',[act '/Raw_Rate_Demand_deg_s'], ...
    'Position',[735 330 765 350],'Port','3');

connectLine(act,'Pitch_Command_deg/1','Command_Angle_Limits/1');
connectLine(act,'Command_Angle_Limits/1','Pitch_Error/1');
connectLine(act,'Actual_Pitch_Integrator/1','Pitch_Error/2');
connectLine(act,'Pitch_Error/1','Inverse_Time_Constant/1');
connectLine(act,'Inverse_Time_Constant/1','Pitch_Rate_Limits/1');
connectLine(act,'Pitch_Rate_Limits/1','Actual_Pitch_Integrator/1');
connectLine(act,'Actual_Pitch_Integrator/1','Actual_Pitch_deg/1');
connectLine(act,'Pitch_Rate_Limits/1','Actual_Rate_deg_s/1');
connectLine(act,'Inverse_Time_Constant/1','Raw_Rate_Demand_deg_s/1');

%% 6. Generator Region 3 submodel: constant-power or constant-torque
% Constant power follows T_HSS=P_mech_rated/(N*omega_r).
% Low-speed operation below the numerical denominator guard is prohibited
% by later operating domain assertions. Do not treat the guard as region logic.
gen = [mdl '/Generator_Region3'];
old = find_system(gen,'SearchDepth',1,'Type','Block');
for k=1:numel(old)
    if ~strcmp(old{k},gen), delete_block(old{k}); end
end
add_block('simulink/Ports & Subsystems/In1',[gen '/Rotor_Omega_rad_s'], ...
    'Position',[40 55 70 75],'Port','1');
add_block('simulink/Math Operations/Gain',[gen '/GearRatio_speed'], ...
    'Position',[120 45 190 85],'Gain','N');
add_block('simulink/Discontinuities/Saturation',[gen '/Guard_Generator_Speed'], ...
    'Position',[230 45 315 85],'LowerLimit','omega_guard_gen_rad_s', ...
    'UpperLimit','inf');
add_block('simulink/Sources/Constant',[gen '/Rated_Mechanical_Power'], ...
    'Position',[235 140 325 175],'Value','P_mech_rated_W');
add_block('simulink/Math Operations/Product',[gen '/ConstPower_Torque'], ...
    'Position',[390 80 430 145],'Inputs','*/');
add_block('simulink/Sources/Constant',[gen '/Rated_Torque'], ...
    'Position',[385 225 470 260],'Value','T_gen_rated_HSS');
add_block('simulink/Sources/Constant',[gen '/Generator_Mode'], ...
    'Position',[490 175 565 210],'Value','generator_mode');
add_block('simulink/Signal Routing/Switch',[gen '/Select_Region3_Strategy'], ...
    'Position',[630 100 690 235], 'Criteria','u2 >= Threshold','Threshold','0.5');
add_block('simulink/Discontinuities/Saturation',[gen '/Generator_Torque_Cap'], ...
    'Position',[745 140 825 195],'LowerLimit','0', ...
    'UpperLimit','T_gen_max_HSS');
add_block('simulink/Math Operations/Product',[gen '/Mechanical_Power'], ...
    'Position',[880 195 930 255], 'Inputs','**');
add_block('simulink/Math Operations/Gain',[gen '/Electrical_Efficiency'], ...
    'Position',[985 195 1065 255],'Gain','eta_gen');
add_block('simulink/Ports & Subsystems/Out1',[gen '/T_gen_HSS_Nm'], ...
    'Position',[1125 140 1155 160], 'Port','1');
add_block('simulink/Ports & Subsystems/Out1',[gen '/Electric_Power_W'], ...
    'Position',[1125 220 1155 240], 'Port','2');
connectLine(gen,'Rotor_Omega_rad_s/1','GearRatio_speed/1');
connectLine(gen,'GearRatio_speed/1','Guard_Generator_Speed/1');
connectLine(gen,'Rated_Mechanical_Power/1','ConstPower_Torque/1');
connectLine(gen,'Guard_Generator_Speed/1','ConstPower_Torque/2');
connectLine(gen,'ConstPower_Torque/1','Select_Region3_Strategy/1');
connectLine(gen,'Generator_Mode/1','Select_Region3_Strategy/2');
connectLine(gen,'Rated_Torque/1','Select_Region3_Strategy/3');
connectLine(gen,'Select_Region3_Strategy/1','Generator_Torque_Cap/1');
connectLine(gen,'Generator_Torque_Cap/1','T_gen_HSS_Nm/1');
connectLine(gen,'Generator_Torque_Cap/1','Mechanical_Power/1');
connectLine(gen,'GearRatio_speed/1','Mechanical_Power/2');
connectLine(gen,'Mechanical_Power/1','Electrical_Efficiency/1');
connectLine(gen,'Electrical_Efficiency/1','Electric_Power_W/1');

%% 7. Explicit speed-measurement filter (available for later controller)
% Physical first-order sensor model:
%   d(omega_filtered)/dt = (omega_actual-omega_filtered)/tau_meas_s
% Implemented as a 1-state State-Space block. This is mathematically
% equivalent to Sum -> Gain -> Integrator with feedback, but avoids
% ambiguous automatic wiring of the feedback loop during model creation.
% State x = filtered rotor speed [rad/s], initialized at rated speed.
filt = [mdl '/Speed_Measurement_Filter'];
old = find_system(filt,'SearchDepth',1,'Type','Block');
for k=1:numel(old)
    if ~strcmp(old{k},filt), delete_block(old{k}); end
end
add_block('simulink/Ports & Subsystems/In1',[filt '/Omega_Actual'], ...
    'Position',[40 95 70 115],'Port','1');
add_block('simulink/Continuous/State-Space',[filt '/First_Order_Speed_Filter'], ...
    'Position',[160 78 325 132], ...
    'A','-1/tau_meas_s', ...
    'B','1/tau_meas_s', ...
    'C','1', ...
    'D','0', ...
    'InitialCondition','omega_rated');
add_block('simulink/Ports & Subsystems/Out1',[filt '/Omega_Filtered'], ...
    'Position',[425 95 455 115],'Port','1');
connectLine(filt,'Omega_Actual/1','First_Order_Speed_Filter/1');
connectLine(filt,'First_Order_Speed_Filter/1','Omega_Filtered/1');

%% 8. Connect revised plant (aero +, generator -)
connectLine(mdl,'Wind_Step_mps/1','Aerodynamic_Cq_Torque/2');
connectLine(mdl,'Wind_Step_mps/1','Wind_Log/1');
connectLine(mdl,'Pitch_Command_Step_deg/1','Collective_Pitch_Actuator/1');
connectLine(mdl,'Collective_Pitch_Actuator/1','Aerodynamic_Cq_Torque/3');
connectLine(mdl,'Rotor_Speed_rad_s/1','Aerodynamic_Cq_Torque/1');
connectLine(mdl,'Aerodynamic_Cq_Torque/1','Torque_Balance/1');
connectLine(mdl,'Rotor_Speed_rad_s/1','Generator_Region3/1');
connectLine(mdl,'Generator_Region3/1','Gearbox_N/1');
connectLine(mdl,'Generator_Region3/1','GenTorque_Log/1');
connectLine(mdl,'Generator_Region3/2','GenPower_Log/1');
connectLine(mdl,'Rotor_Speed_rad_s/1','Speed_Measurement_Filter/1');
connectLine(mdl,'Speed_Measurement_Filter/1','Measured_Speed_Log/1');
connectLine(mdl,'Aerodynamic_Cq_Torque/3','TSR_Log/1');
connectLine(mdl,'Gearbox_N/1','Torque_Balance/2');
connectLine(mdl,'Torque_Balance/1','Inverse_Inertia/1');
connectLine(mdl,'Inverse_Inertia/1','Rotor_Speed_rad_s/1');
connectLine(mdl,'Rotor_Speed_rad_s/1','rad_s_to_rpm/1');
connectLine(mdl,'rad_s_to_rpm/1','Rotor_Speed_Scope/1');
connectLine(mdl,'rad_s_to_rpm/1','RotorSpeed_Log/1');
connectLine(mdl,'Aerodynamic_Cq_Torque/2','Cq_Display/1');
connectLine(mdl,'Pitch_Command_Step_deg/1','Pitch_Overlay_Mux/1');
connectLine(mdl,'Collective_Pitch_Actuator/1','Pitch_Overlay_Mux/2');
connectLine(mdl,'Pitch_Overlay_Mux/1','Command_vs_Actual_Pitch_Scope/1');
connectLine(mdl,'Collective_Pitch_Actuator/2','Pitch_Rate_Scope/1');
connectLine(mdl,'Pitch_Command_Step_deg/1','Pitch_Command_Log/1');
connectLine(mdl,'Collective_Pitch_Actuator/1','Pitch_Actual_Log/1');
connectLine(mdl,'Collective_Pitch_Actuator/2','Pitch_Rate_Log/1');
connectLine(mdl,'Collective_Pitch_Actuator/3','Pitch_Rate_Unlimited_Log/1');

%% 9. Save, compile and run the research-plant acceptance test
save_system(mdl,[mdl '.slx']);
open_system(mdl);
fprintf('\nCreated editable Simulink file: %s.slx\n',mdl);
try
    set_param(mdl,'SimulationCommand','update');
    out = sim(mdl);
    v = out.get('WIND_PITCH_rotor_rpm');
    w = out.get('WIND_PITCH_wind_mps');
    b = out.get('WIND_PITCH_pitch_actual_deg');
    c = out.get('WIND_PITCH_pitch_command_deg');
    r = out.get('WIND_PITCH_pitch_rate_deg_s');
    elec = out.get('WIND_PITCH_generator_electric_power_W');
    genT = out.get('WIND_PITCH_gen_torque_HSS_Nm');
    tsr = out.get('WIND_PITCH_TSR');
    wf = out.get('WIND_PITCH_omega_measured_rad_s');
    rpm = v.Data(:);
    pitch = b.Data(:);
    wind = w.Data(:);
    power = elec.Data(:);
    tsr_values = tsr.Data(:);
    fprintf('\n--- Research Plant Rev B | Initial Smoke Test ---\n');
    fprintf('Wind initial/final: %.4f / %.4f m/s\n',wind(1),wind(end));
    fprintf('Rotor speed initial/final: %.6f / %.6f rpm\n',rpm(1),rpm(end));
    fprintf('Pitch actual initial/final: %.5f / %.5f deg\n',pitch(1),pitch(end));
    fprintf('Generator torque initial/final: %.2f / %.2f N*m (HSS)\n', ...
       genT.Data(1),genT.Data(end));
    fprintf('Generator electric power initial/final: %.6f / %.6f MW\n', ...
       power(1)/1e6,power(end)/1e6);
    fprintf('Peak speed: %.6f rpm (%.4f%% relative to rated)\n', ...
       max(rpm),100*(max(rpm)/omega_rated_rpm-1));
    fprintf('Filtered rotor speed at t=10s: %.6f rad/s\n',wf.Data(end));
    assert(all(isfinite(wf.Data(:))) && wf.Data(1) > 0, ...
       'Speed measurement filter produced invalid data.');
    assert(abs(wind(1)-15)<1e-10 && abs(wind(end)-15.5)<1e-10, ...
       'Wind step mismatch.');
    assert(abs(rpm(1)-omega_rated_rpm)<1e-5, ...
       'Initial operating point mismatch.');
    assert(abs(c.Data(end)-beta_eq)<1e-5 && ...
       max(abs(pitch-beta_eq))<1e-4, 'Pitch is not held at equilibrium.');
    assert(max(abs(r.Data(:)))<=pitch_max_rate_deg_s+1e-6, ...
       'Pitch rate limit violated.');
    assert(min(pitch)>=pitch_min_deg-1e-6 && ...
       max(pitch)<=pitch_max_deg+1e-6, 'Pitch angle limits violated.');
    assert(all(isfinite(rpm)) && all(isfinite(power)), ...
       'Non-finite speed or power.');
    assert(rpm(end)>rpm(1), ...
       'Expected rotor acceleration after positive wind step.');
    assert(max(abs(power-eta_gen*P_mech_rated_W))<1e4, ...
       'Constant-power electrical output deviated by >10 kW.');
    assert(all(tsr_values >= min(TSR)) && all(tsr_values <= max(TSR)), ...
       'TSR exceeds Cq table domain.');
    assert(all(pitch >= min(pitch_deg)) && all(pitch <= max(pitch_deg)), ...
       'Pitch exceeds Cq table domain.');
    assert(all(rpm > 0.90*omega_rated_rpm), ...
       'Outside above-rated speed window: stop and review operating regime.');
    fprintf('REV B INITIAL NUMERICAL CHECKS: PASSED\n');
    fprintf('NOT YET VALIDATED: controller, aeroelastic loads, sensor noise, actuator hardware.\n');
    open_system([mdl '/Rotor_Speed_Scope']);
catch ME
    fprintf(2,'Saved, but the MATLAB/Simulink validation run failed: %s\n', ME.message);
    rethrow(ME);
end
fprintf('Rev B model saved as a self-contained editable MATLAB Online .slx.\n');

%% Local functions (MATLAB R2026b supports functions at the end of scripts)
function connectLine(sys,source,destination)
    add_line(sys,source,destination,'autorouting','smart');
end

function [Cq,TSR,pitch_deg] = readCqTable(filename)
    txt = splitlines(string(fileread(filename)));
    clean = strtrim(txt);
    ip = find(startsWith(clean,'# Pitch angle vector'),1);
    it = find(startsWith(clean,'# TSR vector'),1);
    iq = find(startsWith(clean,'# Torque coefficient'),1);
    assert(~isempty(ip) && ~isempty(it) && ~isempty(iq), ...
        'Unexpected NREL ROSCO table headers.');
    pitch_deg = sscanf(char(txt(ip+1)),'%f').';
    TSR = sscanf(char(txt(it+1)),'%f').';
    Cq = zeros(numel(TSR),numel(pitch_deg));
    row = 0;
    for k=iq+1:numel(txt)
        t = strtrim(txt(k));
        if strlength(t)==0 || startsWith(t,'#')
            continue;
        end
        values = sscanf(char(t),'%f').';
        assert(numel(values)==numel(pitch_deg),'Unexpected Cq row width.');
        row = row+1;
        Cq(row,:) = values;
        if row==numel(TSR)
            break;
        end
    end
    assert(row==numel(TSR),'Incomplete Cq table.');
end
