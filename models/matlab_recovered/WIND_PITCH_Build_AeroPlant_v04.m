%% WIND-PITCH | Automatically generate the Phase 1F Simulink model
% Output: WIND_PITCH_AeroPlant_v04_Auto.slx (or a numbered copy)
%
% NREL 5-MW reference turbine; fixed rated-generator-torque assumption.
% Test: wind speed 15 -> 15.5 m/s at t = 2 s, blade pitch held fixed.
% No PI controller or pitch actuator is included yet.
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
% constant generator torque, uniform wind, fixed collective pitch.

%% 1. Reference data and physical assumptions
fprintf('\nWIND-PITCH | Automatic Simulink Model Builder\n');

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

% Test disturbance; not a measured gust or real actuator trajectory
U_initial = 15;              % [m/s]
U_final = 15.5;              % [m/s]
wind_step_time = 2;          % [s]

% Obtain fixed pitch from torque equilibrium at U=15 m/s
lambda0 = omega_rated*R/U_initial;
Cq_required = (N*T_gen_rated_HSS)/ ...
    (0.5*rho*pi*R^3*U_initial^2);
Cq_fun = @(beta) interp2(pitch_deg,TSR,Cq,beta,lambda0,'linear');
assert((Cq_fun(10)-Cq_required)*(Cq_fun(11)-Cq_required) <= 0, ...
    'Equilibrium pitch is not bracketed between 10 and 11 degrees.');
beta_eq = fzero(@(b) Cq_fun(b)-Cq_required,[10 11]);

fprintf('Initial wind: %.2f m/s; step wind: %.2f m/s at %.2f s\n', ...
    U_initial,U_final,wind_step_time);
fprintf('Equivalent LSS inertia: %.3f kg*m^2\n',J_eq_LSS);
fprintf('Equilibrium pitch: %.6f deg; initial TSR: %.6f\n',beta_eq,lambda0);
fprintf('Torque coefficient at equilibrium: %.8f\n',Cq_fun(beta_eq));

%% 2. Choose a new filename (never overwrite an existing model)
base = 'WIND_PITCH_AeroPlant_v04_Auto';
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
    'eta_gen',eta_gen};
for k=1:size(parameters,1)
    assignin(mws,parameters{k,1},parameters{k,2});
end

%% 3. Main-model blocks: compact, left-to-right architecture
add_block('simulink/Sources/Step',[mdl '/Wind_Step_mps'], ...
    'Position',[70 140 145 184], ...
    'Time','wind_step_time','Before','U_initial','After','U_final');

add_block('simulink/Sources/Constant',[mdl '/Fixed_Pitch_deg'], ...
    'Position',[70 240 145 284], 'Value','beta_eq');

add_block('simulink/Ports & Subsystems/Subsystem', ...
    [mdl '/Aerodynamic_Cq_Torque'], 'Position',[325 140 535 300]);

add_block('simulink/Sources/Constant',[mdl '/Generator_Torque_HSS'], ...
    'Position',[410 385 505 430],'Value','T_gen_rated_HSS');
add_block('simulink/Math Operations/Gain',[mdl '/Gearbox_N'], ...
    'Position',[570 385 645 430],'Gain','N');

add_block('simulink/Math Operations/Sum',[mdl '/Torque_Balance'], ...
    'Position',[725 225 765 279], 'Inputs','+-');
add_block('simulink/Math Operations/Gain',[mdl '/Inverse_Inertia'], ...
    'Position',[825 226 920 278], 'Gain','1/J_eq_LSS');
add_block('simulink/Continuous/Integrator',[mdl '/Rotor_Speed_rad_s'], ...
    'Position',[1000 226 1058 278],'InitialCondition','omega_rated');
add_block('simulink/Math Operations/Gain',[mdl '/rad_s_to_rpm'], ...
    'Position',[1160 226 1250 278],'Gain','60/(2*pi)');
add_block('simulink/Sinks/Scope',[mdl '/Rotor_Speed_Scope'], ...
    'Position',[1335 222 1390 282]);
add_block('simulink/Sinks/Display',[mdl '/Cq_Display'], ...
    'Position',[645 125 735 159]);
add_block('simulink/Sinks/To Workspace',[mdl '/RotorSpeed_Log'], ...
    'Position',[1330 335 1475 380], ...
    'VariableName','WIND_PITCH_rotor_rpm','SaveFormat','Timeseries');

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

%% 5. Connect the complete plant (positive aero torque, negative generator)
connectLine(mdl,'Wind_Step_mps/1','Aerodynamic_Cq_Torque/2');
connectLine(mdl,'Fixed_Pitch_deg/1','Aerodynamic_Cq_Torque/3');
connectLine(mdl,'Rotor_Speed_rad_s/1','Aerodynamic_Cq_Torque/1');

connectLine(mdl,'Aerodynamic_Cq_Torque/1','Torque_Balance/1'); % + aero
connectLine(mdl,'Generator_Torque_HSS/1','Gearbox_N/1');
connectLine(mdl,'Gearbox_N/1','Torque_Balance/2');            % - gen
connectLine(mdl,'Torque_Balance/1','Inverse_Inertia/1');
connectLine(mdl,'Inverse_Inertia/1','Rotor_Speed_rad_s/1');
connectLine(mdl,'Rotor_Speed_rad_s/1','rad_s_to_rpm/1');
connectLine(mdl,'rad_s_to_rpm/1','Rotor_Speed_Scope/1');
connectLine(mdl,'rad_s_to_rpm/1','RotorSpeed_Log/1');
connectLine(mdl,'Aerodynamic_Cq_Torque/2','Cq_Display/1');

%% 6. Save real .slx, compile and run an engineering sanity test
save_system(mdl, [mdl '.slx']);
open_system(mdl);
fprintf('\nCreated actual Simulink model: %s.slx\n',mdl);

try
    set_param(mdl,'SimulationCommand','update');
    fprintf('Simulink model update: PASSED\n');

    output = sim(mdl);
    rpm_ts = output.get('WIND_PITCH_rotor_rpm');
    final_rpm = rpm_ts.Data(end);
    initial_rpm = rpm_ts.Data(1);

    fprintf('Initial rotor speed: %.6f rpm\n',initial_rpm);
    fprintf('Final rotor speed:   %.6f rpm\n',final_rpm);
    assert(isfinite(final_rpm),'Simulated speed is non-finite.');
    assert(abs(initial_rpm - omega_rated_rpm) < 1e-4, ...
        'Initial rotor speed is not rated.');
    assert(final_rpm > initial_rpm, ...
        'Rotor speed did not rise after the wind-speed increase.');
    fprintf('PASS: 15 -> 15.5 m/s raises rotor speed at fixed pitch.\n');
    open_system([mdl '/Rotor_Speed_Scope']);
catch ME
    fprintf(2,'Model saved, but simulation/verification needs attention:\n%s\n',ME.message);
    fprintf(2,'Inspect model: %s.slx\n',mdl);
    rethrow(ME);
end

fprintf('\nYour editable .slx file is in MATLAB Drive.\n');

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
