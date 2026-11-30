
%% WIND-PITCH | PHASE 5B-3C
% RESEARCH PLANT REV C - GENERATOR FIDELITY UPGRADE
%
% Builds a NEW Simulink model from Phase 4B.
% Preserves existing PI controller and pitch actuator.
%
% Generator improvements:
% 1. Filtered generator speed for torque demand
% 2. Reference generator torque magnitude limit
% 3. Reference generator torque-rate limit
% 4. Electrical power from REALIZED torque
%
% Does not overwrite the original model.
% Does not rerun the 144 Phase 5A cases.

clc;

fprintf('\n=======================================\n');
fprintf(' WIND-PITCH | PHASE 5B-3C\n');
fprintf(' RESEARCH PLANT REV C BUILDER\n');
fprintf('=======================================\n');

%% 1. MODEL CONFIGURATION

base = 'WIND_PITCH_Phase4B_GainScheduledPI_Auto_01';

rev = 'WIND_PITCH_ResearchPlant_RevC_Generator_02';

assert(isfile([base '.slx']), ...
    'Original Phase 4B model not found.');

assert(~isfile([rev '.slx']), ...
    ['Rev C already exists. Do not overwrite it. ' ...
     'Use a different revision name.']);

load_system(base);

%% 2. CREATE INDEPENDENT MODEL COPY

save_system(base,rev);
load_system(rev);

sub = [rev '/Generator_Region3'];

assert(getSimulinkBlockHandle(sub)>0, ...
    'Generator subsystem not found.');

mws = get_param(rev,'ModelWorkspace');

%% 3. VERIFY REQUIRED PARAMETERS

parameterNames = { ...
    'N', ...
    'eta_gen', ...
    'P_mech_rated_W', ...
    'T_gen_rated_HSS', ...
    'T_gen_max_HSS', ...
    'omega_guard_gen_rad_s', ...
    'generator_mode'};

for k = 1:numel(parameterNames)

    name = parameterNames{k};

    try
        v = evalin(mws,name);
    catch
        error('Required model parameter missing: %s',name);
    end

    assert(isnumeric(v) && isscalar(v) && ...
        isfinite(v), ...
        'Invalid model parameter: %s',name);

end

N = double(evalin(mws,'N'));
eta = double(evalin(mws,'eta_gen'));
P0 = double(evalin(mws,'P_mech_rated_W'));
T0 = double(evalin(mws,'T_gen_rated_HSS'));
Tmax = double(evalin(mws,'T_gen_max_HSS'));
mode = double(evalin(mws,'generator_mode'));

omega0 = 12.1*2*pi/60;
omegaGen0 = omega0*N;

assert(N>0 && eta>0 && eta<=1);
assert(P0>0 && T0>0 && Tmax>=T0);
assert(mode==0 || mode==1, ...
    'Expected generator mode 0 or 1.');

fprintf('\nVerified existing model parameters.\n');

fprintf('Rated generator torque: %.2f Nm\n',T0);
fprintf('Generator torque cap: %.2f Nm\n',Tmax);

%% 4. REFERENCE GENERATOR PARAMETERS

filterFrequency_Hz = 0.25;

tauGen = 1/(2*pi*filterFrequency_Hz);

torqueRateLimit = 15000; % Nm/s

assert(abs(Tmax-47402.91)<1, ...
    'Existing torque cap differs from NREL reference.');

fprintf('\nReference generator filter: %.6f s\n', ...
    tauGen);

fprintf('Torque-rate limit: +/-%.0f Nm/s\n', ...
    torqueRateLimit);


%% 5. REMOVE OLD GENERATOR INTERNAL LOGIC
%
% IMPORTANT:
% Clear inherited signal lines BEFORE deleting blocks.
% Work only inside the NEW Rev C generator subsystem.
% External connections and original model are preserved.

fprintf('\nCleaning inherited generator wiring...\n');

% Delete all signal lines inside this subsystem.
while true

    oldLines = find_system(sub, ...
        'FindAll','on', ...
        'SearchDepth',1, ...
        'Type','line');

    if isempty(oldLines)
        break;
    end

    delete_line(oldLines(1));

end

fprintf('Existing internal lines removed.\n');

% Identify existing blocks at subsystem level.
children = find_system(sub, ...
    'SearchDepth',1,'Type','Block');

% Delete old internal logic while retaining interface.
for k = numel(children):-1:1

    blk = children{k};

    if strcmp(blk,sub)
        continue;
    end

    typ = get_param(blk,'BlockType');

    if ~ismember(typ,{'Inport','Outport'})
        delete_block(blk);
    end

end

% Verify existing interface is preserved.
assert(getSimulinkBlockHandle( ...
    [sub '/Rotor_Omega_rad_s'])>0, ...
    'Generator input port missing.');

assert(getSimulinkBlockHandle( ...
    [sub '/T_gen_HSS_Nm'])>0, ...
    'Generator torque output missing.');

assert(getSimulinkBlockHandle( ...
    [sub '/Electric_Power_W'])>0, ...
    'Electrical power output missing.');

fprintf('Generator interface preserved.\n');
fprintf('Generator subsystem ready for Rev C blocks.\n');


%% 6. ARRANGE EXISTING PORTS

set_param([sub '/Rotor_Omega_rad_s'], ...
    'Position',[35 205 65 225]);

set_param([sub '/T_gen_HSS_Nm'], ...
    'Position',[960 175 990 195]);

set_param([sub '/Electric_Power_W'], ...
    'Position',[960 370 990 390]);

%% 7. ACTUAL GENERATOR SPEED

add_block('simulink/Math Operations/Gain', ...
    [sub '/GearRatio_speed'], ...
    'Gain','N', ...
    'Position',[110 195 165 235]);

%% 8. GENERATOR-SPEED FILTER

% State-space representation:
%
% dx/dt = -x/tau + omega_gen_actual/tau
% y = x
%
% Initial state equals rated generator speed.
% This avoids an artificial startup transient.

add_block('simulink/Continuous/State-Space', ...
    [sub '/Generator_Speed_Filter'], ...
    'A',num2str(-1/tauGen,16), ...
    'B',num2str(1/tauGen,16), ...
    'C','1', ...
    'D','0', ...
    'InitialCondition',num2str(omegaGen0,16), ...
    'Position',[215 190 330 240]);

%% 9. GENERATOR SPEED SAFEGUARD

add_block('simulink/Discontinuities/Saturation', ...
    [sub '/Guard_Generator_Speed'], ...
    'LowerLimit','omega_guard_gen_rad_s', ...
    'UpperLimit','inf', ...
    'Position',[380 190 445 235]);

%% 10. RATED POWER AND TORQUE REFERENCES

add_block('simulink/Sources/Constant', ...
    [sub '/Rated_Mechanical_Power'], ...
    'Value','P_mech_rated_W', ...
    'Position',[385 75 465 105]);

add_block('simulink/Sources/Constant', ...
    [sub '/Rated_Torque'], ...
    'Value','T_gen_rated_HSS', ...
    'Position',[550 365 640 395]);

add_block('simulink/Sources/Constant', ...
    [sub '/Generator_Mode'], ...
    'Value','generator_mode', ...
    'Position',[550 275 640 305]);

%% 11. CONSTANT-POWER TORQUE LAW

% T_command = P_mechanical / omega_generator_filtered

add_block('simulink/Math Operations/Product', ...
    [sub '/ConstPower_Torque'], ...
    'Inputs','*/', ...
    'Position',[505 145 560 205]);

%% 12. SELECT GENERATOR OPERATING MODE

% generator_mode = 1: constant power
% generator_mode = 0: constant rated torque

add_block('simulink/Signal Routing/Switch', ...
    [sub '/Select_Region3_Strategy'], ...
    'Criteria','u2 >= Threshold', ...
    'Threshold','0.5', ...
    'Position',[690 200 740 305]);

%% 13. GENERATOR TORQUE CONSTRAINTS

% Apply magnitude cap to commanded torque.

add_block('simulink/Discontinuities/Saturation', ...
    [sub '/Generator_Torque_Cap'], ...
    'UpperLimit','T_gen_max_HSS', ...
    'LowerLimit','0', ...
    'Position',[785 195 845 240]);

% Apply torque slew-rate limit after magnitude cap.

add_block('simulink/Discontinuities/Rate Limiter', ...
    [sub '/Generator_Torque_RateLimiter'], ...
    'RisingSlewLimit',num2str(torqueRateLimit), ...
    'FallingSlewLimit',num2str(-torqueRateLimit), ...
    'InitialCondition','T_gen_rated_HSS', ...
    'Position',[875 165 930 220]);

%% 14. ELECTRICAL POWER CALCULATION

% P_mech_actual = T_gen_actual * omega_gen_actual
% P_electric = eta_gen * P_mech_actual
%
% This uses realized torque AFTER both limits.

add_block('simulink/Math Operations/Product', ...
    [sub '/Mechanical_Power'], ...
    'Inputs','**', ...
    'Position',[795 345 845 395]);

add_block('simulink/Math Operations/Gain', ...
    [sub '/Electrical_Efficiency'], ...
    'Gain','eta_gen', ...
    'Position',[875 345 930 395]);

%% 15. CONNECT GENERATOR SIGNAL PATH

add_line(sub, ...
    'Rotor_Omega_rad_s/1', ...
    'GearRatio_speed/1','autorouting','on');

add_line(sub, ...
    'GearRatio_speed/1', ...
    'Generator_Speed_Filter/1','autorouting','on');

add_line(sub, ...
    'Generator_Speed_Filter/1', ...
    'Guard_Generator_Speed/1','autorouting','on');

add_line(sub, ...
    'Rated_Mechanical_Power/1', ...
    'ConstPower_Torque/1','autorouting','on');

add_line(sub, ...
    'Guard_Generator_Speed/1', ...
    'ConstPower_Torque/2','autorouting','on');

add_line(sub, ...
    'ConstPower_Torque/1', ...
    'Select_Region3_Strategy/1','autorouting','on');

add_line(sub, ...
    'Generator_Mode/1', ...
    'Select_Region3_Strategy/2','autorouting','on');

add_line(sub, ...
    'Rated_Torque/1', ...
    'Select_Region3_Strategy/3','autorouting','on');

add_line(sub, ...
    'Select_Region3_Strategy/1', ...
    'Generator_Torque_Cap/1','autorouting','on');

add_line(sub, ...
    'Generator_Torque_Cap/1', ...
    'Generator_Torque_RateLimiter/1','autorouting','on');

add_line(sub, ...
    'Generator_Torque_RateLimiter/1', ...
    'T_gen_HSS_Nm/1','autorouting','on');

%% 16. CONNECT PHYSICAL POWER MEASUREMENT

add_line(sub, ...
    'GearRatio_speed/1', ...
    'Mechanical_Power/1','autorouting','on');

add_line(sub, ...
    'Generator_Torque_RateLimiter/1', ...
    'Mechanical_Power/2','autorouting','on');

add_line(sub, ...
    'Mechanical_Power/1', ...
    'Electrical_Efficiency/1','autorouting','on');

add_line(sub, ...
    'Electrical_Efficiency/1', ...
    'Electric_Power_W/1','autorouting','on');

%% 17. VERIFY AND SAVE NEW MODEL

fprintf('\nChecking new generator architecture...\n');

set_param(rev,'SimulationCommand','update');

save_system(rev);

fprintf('\n=======================================\n');
fprintf(' REV C CONSTRUCTION COMPLETED\n');
fprintf('=======================================\n');

fprintf('New Simulink model: %s.slx\n',rev);

fprintf('Generator filter tau: %.6f s\n',tauGen);
fprintf('Generator torque cap: %.2f Nm\n',Tmax);
fprintf('Generator torque slew: +/-%.0f Nm/s\n', ...
    torqueRateLimit);

fprintf('Generator mode: %d\n',mode);
fprintf('Expected rated electrical power: %.6f MW\n', ...
    eta*T0*omegaGen0/1e6);

fprintf('\nOriginal model preserved.\n');
fprintf('Existing PI controller preserved.\n');
fprintf('Existing pitch actuator preserved.\n');
fprintf('No simulation executed.\n');

fprintf('\nNEXT: Equilibrium and transient verification.\n');

open_system(rev);
open_system(sub);
