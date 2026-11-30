%% WIND-PITCH | Automatically generate Phase 2A Simulink pitch-actuator model
% Output: WIND_PITCH_PitchActuator_v01_Auto.slx (or a numbered copy)
%
% NREL 5-MW reference turbine; fixed rated-generator-torque assumption.
% Test: constant wind 15 m/s, pitch command +3 deg at t = 2 s.
% Actuator rate-limited first-order dynamics. No PI controller yet.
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
% constant generator torque, uniform wind, bounded collective pitch actuator.

%% 1. Reference data and physical assumptions
fprintf('\nWIND-PITCH | Phase 2A Pitch-Actuator Model Builder\n');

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

% Phase 2A actuator characterization: a hypothetical command, not an actual wind event
U_initial = 15;              % [m/s]
U_final = 15;                % [m/s]
wind_step_time = 2;          % [s]

% Obtain fixed pitch from torque equilibrium at U=15 m/s
lambda0 = omega_rated*R/U_initial;
Cq_required = (N*T_gen_rated_HSS)/ ...
    (0.5*rho*pi*R^3*U_initial^2);
Cq_fun = @(beta) interp2(pitch_deg,TSR,Cq,beta,lambda0,'linear');
assert((Cq_fun(10)-Cq_required)*(Cq_fun(11)-Cq_required) <= 0, ...
    'Equilibrium pitch is not bracketed between 10 and 11 degrees.');
beta_eq = fzero(@(b) Cq_fun(b)-Cq_required,[10 11]);

fprintf('Wind fixed at %.2f m/s for isolated actuator test\n',U_initial);
fprintf('Equivalent LSS inertia: %.3f kg*m^2\n',J_eq_LSS);
fprintf('Equilibrium pitch: %.6f deg; initial TSR: %.6f\n',beta_eq,lambda0);
fprintf('Torque coefficient at equilibrium: %.8f\n',Cq_fun(beta_eq));


%% Phase 2A actuator setup
% NREL reference: collective pitch absolute rate <=8 deg/s, angle 0..90 deg.
% tau_act_s = 0.30 s is HYPOTHETICAL for sensitivity testing; not a
% measured or NREL-specified pitch-actuator response time.
tau_act_s = 0.30;                   % [s], hypothetical
pitch_max_rate_deg_s = 8.0;         % [deg/s], NREL reference limit
pitch_min_deg = 0;                  % [deg], NREL reference
pitch_max_deg = 90;                 % [deg], NREL reference
pitch_step_time = 2.0;              % [s], hypothetical test command
pitch_step_deg = 3.0;               % [deg], hypothetical test command
pitch_command_initial = beta_eq;
pitch_command_final = beta_eq + pitch_step_deg;
assert(pitch_command_final <= pitch_max_deg, ...
    'Requested test pitch exceeds actuator angle limit.');
fprintf('Pitch command: %.4f -> %.4f deg at t=%.2f s\n', ...
    pitch_command_initial,pitch_command_final,pitch_step_time);
fprintf('Actuator: tau=%.3f s [hypothetical]; rate=+/-%.1f deg/s\n', ...
    tau_act_s,pitch_max_rate_deg_s);

%% 2. Choose a new filename (never overwrite an existing model)
base = 'WIND_PITCH_PitchActuator_v01_Auto';
mdl = base;
copyIndex = 1;
while bdIsLoaded(mdl) || isfile([mdl '.slx'])
    mdl = sprintf('%s_%02d',base,copyIndex);
    copyIndex = copyIndex+1;
end

new_system(mdl, 'Model');
set_param(mdl, 'Solver','ode45', 'StartTime','0', ...
    'StopTime','10', 'MaxStep','0.05', ...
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
    'eta_gen',eta_gen};
for k=1:size(parameters,1)
    assignin(mws,parameters{k,1},parameters{k,2});
end

%% 3. Main model: same verified NREL Cq drivetrain + new actuator
% Separate self-contained .slx; does not modify earlier verified v04 model.
add_block('simulink/Sources/Constant',[mdl '/Wind_Constant_mps'], ...
    'Position',[75 160 160 205], 'Value','U_initial');
add_block('simulink/Sources/Step',[mdl '/Pitch_Command_Step_deg'], ...
    'Position',[75 360 160 405], ...
    'Time','pitch_step_time', ...
    'Before','pitch_command_initial','After','pitch_command_final');

add_block('simulink/Ports & Subsystems/Subsystem', ...
    [mdl '/Collective_Pitch_Actuator'], 'Position',[270 315 500 470]);
add_block('simulink/Ports & Subsystems/Subsystem', ...
    [mdl '/Aerodynamic_Cq_Torque'], 'Position',[610 150 810 310]);

add_block('simulink/Sources/Constant',[mdl '/Generator_Torque_HSS'], ...
    'Position',[600 530 715 575], 'Value','T_gen_rated_HSS');
add_block('simulink/Math Operations/Gain',[mdl '/Gearbox_N'], ...
    'Position',[765 530 835 575], 'Gain','N');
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

%% 6. Connect plant and actuator (aero +, generator -)
connectLine(mdl,'Wind_Constant_mps/1','Aerodynamic_Cq_Torque/2');
connectLine(mdl,'Pitch_Command_Step_deg/1','Collective_Pitch_Actuator/1');
connectLine(mdl,'Collective_Pitch_Actuator/1','Aerodynamic_Cq_Torque/3');
connectLine(mdl,'Rotor_Speed_rad_s/1','Aerodynamic_Cq_Torque/1');
connectLine(mdl,'Aerodynamic_Cq_Torque/1','Torque_Balance/1');
connectLine(mdl,'Generator_Torque_HSS/1','Gearbox_N/1');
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

%% 7. Save, compile and run Phase 2A unit test
save_system(mdl,[mdl '.slx']);
open_system(mdl);
fprintf('\nCreated editable Simulink file: %s.slx\n',mdl);
try
    set_param(mdl,'SimulationCommand','update');
    out = sim(mdl);
    c = out.get('WIND_PITCH_pitch_command_deg');
    b = out.get('WIND_PITCH_pitch_actual_deg');
    r = out.get('WIND_PITCH_pitch_rate_deg_s');
    r0 = out.get('WIND_PITCH_pitch_unlimited_rate_deg_s');
    v = out.get('WIND_PITCH_rotor_rpm');
    betaStart = b.Data(1);
    betaEnd = b.Data(end);
    maxRate = max(abs(r.Data(:)));
    maxRawRate = max(abs(r0.Data(:)));
    speedStart = v.Data(1);
    speedEnd = v.Data(end);
    fprintf('\n--- Phase 2A Actuator Unit Test ---\n');
    fprintf('Pitch command (final):     %.5f deg\n',c.Data(end));
    fprintf('Actual pitch start/end:   %.5f / %.5f deg\n',betaStart,betaEnd);
    fprintf('Max actuator rate:        %.6f deg/s\n',maxRate);
    fprintf('Max UNLIMITED rate demand: %.6f deg/s\n',maxRawRate);
    fprintf('Rotor speed start/end:    %.5f / %.5f rpm\n',speedStart,speedEnd);
    assert(abs(betaStart-beta_eq)<1e-5,'Actuator initial condition not at equilibrium.');
    assert(abs(betaEnd-pitch_command_final)<0.002, ...
        'Actuator has not tracked the commanded pitch by t=10 s.');
    assert(maxRate <= pitch_max_rate_deg_s+1e-7, ...
        'Actual pitch rate exceeds configured limit.');
    assert(maxRawRate >= pitch_max_rate_deg_s+0.1, ...
        'This command did not exercise actuator rate saturation.');
    assert(all(b.Data(:)>=pitch_min_deg-1e-7) && ...
        all(b.Data(:)<=pitch_max_deg+1e-7), ...
        'Actual blade pitch violated angle limits.');
    assert(speedEnd < speedStart, ...
        'Pitch increase did not slow the rotor under fixed wind.');
    fprintf('PHASE 2A ACTUATOR CHECK: PASSED\n');
    open_system([mdl '/Command_vs_Actual_Pitch_Scope']);
catch ME
    fprintf(2,'Model file saved, but simulation/verification failed: %s\n',ME.message);
    rethrow(ME);
end
fprintf('Saved model is editable and self-contained in MATLAB Drive.\n');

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
