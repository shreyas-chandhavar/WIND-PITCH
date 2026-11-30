
%% WIND-PITCH | PHASE 5B-3G
% NEGATIVE GENERATOR TORQUE SLEW VERIFICATION
% Uses existing Phase 5B-3F test harness.
% No model changes. No figures.

clc;

fprintf('\n=== WIND-PITCH PHASE 5B-3G ===\n');

mdl = 'WIND_PITCH_5B3F_GeneratorHarness_01';

assert(isfile([mdl '.slx']), ...
    'Phase 5B-3F harness missing.');

load_system(mdl);

%% 1. CONFIGURE SIMULATION-ONLY SPEED INPUT

rpmLow = 5;
rpmHigh = 25;

% SpeedRecovery adds an increment to the
% existing 5 rpm condition at t = 8 s.
deltaOmega = (rpmHigh-rpmLow)*2*pi/60;

in = Simulink.SimulationInput(mdl);

in = setBlockParameter(in, ...
    [mdl '/SpeedRecovery'], ...
    'After',num2str(deltaOmega,16));

in = setModelParameter(in, ...
    'StopTime','14', ...
    'Solver','ode45', ...
    'MaxStep','0.005', ...
    'RelTol','1e-8', ...
    'AbsTol','1e-10');

fprintf('Speed sequence: 12.1 -> 5 -> 25 rpm\n');
fprintf('Running test...\n');

out = sim(in);

%% 2. EXTRACT REALIZED GENERATOR TORQUE

ts = out.get('Unit_TorqueNm');

[t,idx] = unique(double(ts.Time(:)),'stable');

allTorque = double(ts.Data(:));
T = allTorque(idx);

assert(numel(t)>10);
assert(all(isfinite(T)));

dt = diff(t);
dT = diff(T);

valid = dt>1e-9;

rate = dT(valid)./dt(valid);
rateTime = t(1:end-1);
rateTime = rateTime(valid);

%% 3. MEASURE RISING AND FALLING SLEW

riseWindow = rateTime>=2 & rateTime<8;
fallWindow = rateTime>=8 & rateTime<11;

assert(any(riseWindow) && any(fallWindow));

maxRisingRate = max(rate(riseWindow));
maxFallingRate = min(rate(fallWindow));

limit = 15000;

%% 4. INSPECT MAGNITUDE CAP

capTS = out.get('Unit_CappedNm');
uncapTS = out.get('Unit_UncappedNm');

Tcap = double(capTS.Data(:));
Tuncap = double(uncapTS.Data(:));

assert(all(isfinite(Tcap)));
assert(all(isfinite(Tuncap)));

Tmax = 47402.91;

maxTorque = max(T);
minTorque = min(T);

%% 5. ELECTRICAL POWER IDENTITY

powerTS = out.get('Unit_PowerW');
speedTS = out.get('Unit_InputOmega');

[tp,ip] = unique( ...
    double(powerTS.Time(:)),'stable');

powerAll = double(powerTS.Data(:));
Pe = powerAll(ip);

[to,io] = unique( ...
    double(speedTS.Time(:)),'stable');

omegaAll = double(speedTS.Data(:));
omega = omegaAll(io);

torqueAtPower = interp1( ...
    t,T,tp,'linear','extrap');

omegaAtPower = interp1( ...
    to,omega,tp,'linear','extrap');

ws = get_param(mdl,'ModelWorkspace');

N = double(evalin(ws,'N'));
eta = double(evalin(ws,'eta_gen'));

Pcalc = eta*N.*torqueAtPower.*omegaAtPower;

powerResidual = max(abs(Pe-Pcalc));

%% 6. ACCEPTANCE CHECKS

initialOK = abs(T(1)-43093.55)<10;

capDemandOK = max(Tuncap)>Tmax+100;

capReached = abs(max(Tcap)-Tmax)<1;

torqueOK = maxTorque<=Tmax+1 && minTorque>=-1;

positiveLimitOK = ...
    maxRisingRate<=limit*1.02;

negativeLimitOK = ...
    maxFallingRate>=-limit*1.02;

positiveActivated = ...
    maxRisingRate>=0.95*limit;

negativeActivated = ...
    maxFallingRate<=-0.95*limit;

powerOK = powerResidual<100;

%% 7. REPORT

fprintf('\n--- GENERATOR TORQUE ---\n');

fprintf('Maximum uncapped demand: %.2f Nm\n', ...
    max(Tuncap));

fprintf('Maximum capped demand: %.2f Nm\n', ...
    max(Tcap));

fprintf('Maximum realized torque: %.2f Nm\n', ...
    maxTorque);

fprintf('Minimum realized torque: %.2f Nm\n', ...
    minTorque);

fprintf('\n--- TORQUE SLEW ---\n');

fprintf('Maximum rising rate: %.2f Nm/s\n', ...
    maxRisingRate);

fprintf('Maximum falling rate: %.2f Nm/s\n', ...
    maxFallingRate);

fprintf('Configured limits: +/-%.0f Nm/s\n',limit);

fprintf('\n--- POWER CONSISTENCY ---\n');

fprintf('Maximum power residual: %.6f W\n', ...
    powerResidual);

%% 8. AUDIT TABLE

Check = [
    "Rated initial torque"
    "Demand exceeds torque cap"
    "Torque cap activated"
    "Realized torque within limits"
    "Positive slew compliance"
    "Negative slew compliance"
    "Positive slew activation"
    "Negative slew activation"
    "Electrical-power consistency"
];

Pass = [
    initialOK
    capDemandOK
    capReached
    torqueOK
    positiveLimitOK
    negativeLimitOK
    positiveActivated
    negativeActivated
    powerOK
];

Audit = table(Check,Pass);

fprintf('\n--- PHASE 5B-3G VERIFICATION ---\n');

disp(Audit);

%% 9. SAVE RESULTS

writetable(Audit, ...
    'WIND_PITCH_Phase5B3G_Audit.csv');

save('WIND_PITCH_Phase5B3G_Results.mat', ...
    'Audit','t','T','rate','rateTime', ...
    'maxRisingRate','maxFallingRate', ...
    'powerResidual');

fprintf('\n====================================\n');

if all(Pass)
    fprintf('PHASE 5B-3G: PASSED\n');
else
    fprintf('PHASE 5B-3G: REVIEW REQUIRED\n');
end

fprintf('====================================\n');

fprintf('Original Simulink models unchanged.\n');
