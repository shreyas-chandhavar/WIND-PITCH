
%% WIND-PITCH | PHASE 5B-3F
% GENERATOR LIMITER COMPONENT VERIFICATION
%
% Isolated test of the existing Rev C generator.
% Original models are NOT modified.
% No figures generated.
%
% Artificial rotor speed:
% 0-2 s:  12.1 rpm
% 2-8 s:   5.0 rpm
% 8-14 s: 12.1 rpm

clc;

fprintf('\n====================================\n');
fprintf(' WIND-PITCH | PHASE 5B-3F\n');
fprintf(' GENERATOR LIMITER UNIT TEST\n');
fprintf('====================================\n');

%% 1. CONFIGURATION

src = 'WIND_PITCH_ResearchPlant_RevC_Generator_02';
test = 'WIND_PITCH_5B3F_GeneratorHarness_01';

assert(isfile([src '.slx']), ...
    'Rev C source model not found.');

assert(~isfile([test '.slx']) && ~bdIsLoaded(test), ...
    'Test harness already exists. Use a new suffix.');

load_system(src);

sourceSub = [src '/Generator_Region3'];

assert(getSimulinkBlockHandle(sourceSub)>0);

%% 2. CREATE ISOLATED TEST MODEL

new_system(test);

gen = [test '/Generator_Region3'];

add_block(sourceSub,gen, ...
    'Position',[410 120 630 320]);

% Copy required parameters to harness model workspace.

sourceWS = get_param(src,'ModelWorkspace');
testWS = get_param(test,'ModelWorkspace');

params = { ...
    'N'
    'eta_gen'
    'P_mech_rated_W'
    'T_gen_rated_HSS'
    'T_gen_max_HSS'
    'omega_guard_gen_rad_s'
    'generator_mode'
};

for k = 1:numel(params)

    name = params{k};
    value = evalin(sourceWS,name);

    assignin(testWS,name,value);

end

assignin(testWS,'generator_mode',1);

N = evalin(testWS,'N');
eta = evalin(testWS,'eta_gen');
Tmax = evalin(testWS,'T_gen_max_HSS');
Trated = evalin(testWS,'T_gen_rated_HSS');

rateMax = 15000;

%% 3. CREATE ARTIFICIAL SPEED INPUT

omegaRated = 12.1*2*pi/60;

omegaLow = 5.0*2*pi/60;

delta = omegaLow-omegaRated;

add_block('simulink/Sources/Constant', ...
    [test '/RatedRotorSpeed'], ...
    'Value',num2str(omegaRated,16), ...
    'Position',[35 90 125 120]);

add_block('simulink/Sources/Step', ...
    [test '/SpeedDrop'], ...
    'Time','2', ...
    'Before','0', ...
    'After',num2str(delta,16), ...
    'Position',[35 175 125 205]);

add_block('simulink/Sources/Step', ...
    [test '/SpeedRecovery'], ...
    'Time','8', ...
    'Before','0', ...
    'After',num2str(-delta,16), ...
    'Position',[35 260 125 290]);

add_block('simulink/Math Operations/Sum', ...
    [test '/SpeedSum'], ...
    'Inputs','+++', ...
    'Position',[230 170 260 245]);

add_line(test, ...
    'RatedRotorSpeed/1','SpeedSum/1', ...
    'autorouting','on');

add_line(test, ...
    'SpeedDrop/1','SpeedSum/2', ...
    'autorouting','on');

add_line(test, ...
    'SpeedRecovery/1','SpeedSum/3', ...
    'autorouting','on');

add_line(test, ...
    'SpeedSum/1','Generator_Region3/1', ...
    'autorouting','on');

%% 4. LOG IMPORTANT SIGNALS

logNames = { ...
    'Log_InputSpeed','Unit_InputOmega'; ...
    'Log_Torque','Unit_TorqueNm'; ...
    'Log_Power','Unit_PowerW'
};

positions = { ...
    [350 365 470 395]; ...
    [745 135 865 165]; ...
    [745 235 865 265]
};

for k = 1:size(logNames,1)

    add_block('simulink/Sinks/To Workspace', ...
        [test '/' logNames{k,1}], ...
        'VariableName',logNames{k,2}, ...
        'SaveFormat','Timeseries', ...
        'Position',positions{k});

end

add_line(test, ...
    'SpeedSum/1','Log_InputSpeed/1', ...
    'autorouting','on');

add_line(test, ...
    'Generator_Region3/1','Log_Torque/1', ...
    'autorouting','on');

add_line(test, ...
    'Generator_Region3/2','Log_Power/1', ...
    'autorouting','on');

%% 5. INSTRUMENT THE COPIED GENERATOR

% Log torque demand before magnitude saturation
% and after magnitude saturation.
% This modification affects ONLY the harness copy.

add_block('simulink/Sinks/To Workspace', ...
    [gen '/UncappedCommand_Log'], ...
    'VariableName','Unit_UncappedNm', ...
    'SaveFormat','Timeseries', ...
    'Position',[755 440 875 465]);

add_block('simulink/Sinks/To Workspace', ...
    [gen '/CappedCommand_Log'], ...
    'VariableName','Unit_CappedNm', ...
    'SaveFormat','Timeseries', ...
    'Position',[755 495 875 520]);

add_line(gen, ...
    'Select_Region3_Strategy/1', ...
    'UncappedCommand_Log/1', ...
    'autorouting','on');

add_line(gen, ...
    'Generator_Torque_Cap/1', ...
    'CappedCommand_Log/1', ...
    'autorouting','on');

%% 6. SOLVER CONFIGURATION

set_param(test, ...
    'StopTime','14', ...
    'Solver','ode45', ...
    'MaxStep','0.005', ...
    'RelTol','1e-8', ...
    'AbsTol','1e-10', ...
    'ReturnWorkspaceOutputs','on');

set_param(test,'SimulationCommand','update');

save_system(test);

fprintf('\nTest harness created: %s.slx\n',test);

%% 7. EXECUTE TEST

fprintf('\nRunning isolated generator test...\n');

out = sim(test);

%% 8. RETRIEVE RESULTS

omegaTS = out.get('Unit_InputOmega');
torqueTS = out.get('Unit_TorqueNm');
powerTS = out.get('Unit_PowerW');

uncappedTS = out.get('Unit_UncappedNm');
cappedTS = out.get('Unit_CappedNm');

t = double(torqueTS.Time(:));
T = double(torqueTS.Data(:));

[t,ia] = unique(t,'stable');
T = T(ia);

assert(numel(t)>10);
assert(all(isfinite(T)));

dt = diff(t);

valid = dt>1e-8;

assert(any(valid));

torqueRate = diff(T);
torqueRate = torqueRate(valid)./dt(valid);

maximumRise = max(torqueRate);
maximumFall = min(torqueRate);

%% 9. INTERPOLATE COMMAND SIGNALS

[tc,ic] = unique( ...
    double(cappedTS.Time(:)),'stable');

capData = double(cappedTS.Data(:));
capData = capData(ic);

[tu,iu] = unique( ...
    double(uncappedTS.Time(:)),'stable');

uncapData = double(uncappedTS.Data(:));
uncapData = uncapData(iu);

maximumDemand = max(uncapData);
maximumCapped = max(capData);
maximumRealized = max(T);

%% 10. POWER IDENTITY

[tp,ip] = unique( ...
    double(powerTS.Time(:)),'stable');

P = double(powerTS.Data(:));
P = P(ip);

[to,io] = unique( ...
    double(omegaTS.Time(:)),'stable');

omega = double(omegaTS.Data(:));
omega = omega(io);

torqueAtPower = interp1( ...
    t,T,tp,'linear','extrap');

omegaAtPower = interp1( ...
    to,omega,tp,'linear','extrap');

Pcalc = eta*torqueAtPower.*omegaAtPower*N;

powerResidual = max(abs(P-Pcalc));

%% 11. ACCEPTANCE GATES

initialOK = abs(T(1)-Trated)<10;

demandExceedsCap = ...
    maximumDemand>Tmax+100;

capActive = ...
    maximumCapped>=Tmax-1 && ...
    maximumCapped<=Tmax+1;

torqueOK = ...
    max(T)<=Tmax+1 && min(T)>=-1;

slewOK = ...
    maximumRise<=rateMax*1.02 && ...
    maximumFall>=-rateMax*1.02;

slewActivated = ...
    max(abs(torqueRate))>=0.95*rateMax;

powerOK = powerResidual<100;

%% 12. RESULTS

fprintf('\n--- TORQUE DEMAND ---\n');

fprintf('Initial torque: %.2f Nm\n',T(1));

fprintf('Maximum uncapped demand: %.2f Nm\n', ...
    maximumDemand);

fprintf('Maximum capped command: %.2f Nm\n', ...
    maximumCapped);

fprintf('Maximum realized torque: %.2f Nm\n', ...
    maximumRealized);

fprintf('Configured torque cap: %.2f Nm\n',Tmax);

fprintf('\n--- TORQUE SLEW ---\n');

fprintf('Maximum rising rate: %.2f Nm/s\n', ...
    maximumRise);

fprintf('Maximum falling rate: %.2f Nm/s\n', ...
    maximumFall);

fprintf('Configured rate: +/-%.0f Nm/s\n',rateMax);

fprintf('\n--- ELECTRICAL POWER ---\n');

fprintf('Maximum power residual: %.6f W\n', ...
    powerResidual);

%% 13. VERIFICATION SUMMARY

Check = [
    "Rated initial torque"
    "Uncapped demand exceeds torque cap"
    "Torque cap actively reached"
    "Realized torque within cap"
    "Torque slew compliance"
    "Torque slew limit activated"
    "Electrical-power consistency"
];

Pass = [
    initialOK
    demandExceedsCap
    capActive
    torqueOK
    slewOK
    slewActivated
    powerOK
];

Audit = table(Check,Pass);

fprintf('\n--- COMPONENT VERIFICATION GATES ---\n');
disp(Audit);

%% 14. SAVE EVIDENCE

save('WIND_PITCH_Phase5B3F_Results.mat', ...
    'Audit','t','T','torqueRate', ...
    'tc','capData','tu','uncapData', ...
    'maximumRise','maximumFall', ...
    'powerResidual');

writetable(Audit, ...
    'WIND_PITCH_Phase5B3F_Audit.csv');

fprintf('\n====================================\n');

if all(Pass)
    fprintf('GENERATOR LIMITER UNIT TEST: PASSED\n');
else
    fprintf('GENERATOR LIMITER TEST: REVIEW REQUIRED\n');
end

fprintf('====================================\n');

fprintf('Original research models unchanged.\n');
fprintf('Test harness and evidence saved.\n');
