
%% WIND-PITCH | PHASE 4D
% High-wind gain-schedule attribution
% Existing Simulink model; no rebuilding or tuning.
% Four P/I combinations at 23 -> 22.5 m/s.

clc;
close all;

mdl = 'WIND_PITCH_Phase4B_GainScheduledPI_Auto_01';
load_system(mdl);

P = load('WIND_PITCH_Phase4A_OperatingPoints.mat');
D = load('WIND_PITCH_Phase4B_Results.mat');

betaGrid = D.betaGrid;
op = P.T;

idx = find(op.Wind_mps == 23,1);
assert(~isempty(idx),'23 m/s equilibrium missing.');

beta0 = op.BetaEq_deg(idx);

names = [
    "Fixed Kp / Fixed Ki"
    "Scheduled Kp / Fixed Ki"
    "Fixed Kp / Scheduled Ki"
    "Scheduled Kp / Scheduled Ki"
];

schedP = [false;true;false;true];
schedI = [false;false;true;true];

n = 4;

PeakUnderspeed_pct = zeros(n,1);
RMSError_rpm = zeros(n,1);
MaxRate_deg_s = zeros(n,1);
Travel_deg = zeros(n,1);
Recovery1pct_s = nan(n,1);

S = cell(n,1);

actInts = find_system( ...
    [mdl '/Collective_Pitch_Actuator'], ...
    'LookUnderMasks','all', ...
    'SearchDepth',1, ...
    'BlockType','Integrator');

assert(numel(actInts)==1, ...
    'Actuator integrator not uniquely identified.');

wb = [mdl '/Wind_Step_mps'];

for k = 1:n

    if schedP(k)
        kp = D.kpGrid;
    else
        kp = P.KpFixed*ones(size(betaGrid));
    end

    if schedI(k)
        ki = D.kiGrid;
    else
        ki = P.KiFixed*ones(size(betaGrid));
    end

    si = Simulink.SimulationInput(mdl);

    si = si.setVariable( ...
        'WP_KpGrid',kp,'Workspace',mdl);

    si = si.setVariable( ...
        'WP_KiGrid',ki,'Workspace',mdl);

    si = si.setVariable( ...
        'beta_eq',beta0,'Workspace',mdl);

    si = si.setVariable( ...
        'tau_act_s',0.30,'Workspace',mdl);

    si = si.setVariable( ...
        'Tt_aw_s',1.0,'Workspace',mdl);

    si = si.setVariable( ...
        'pitch_max_rate_deg_s',8, ...
        'Workspace',mdl);

    si = si.setBlockParameter( ...
        actInts{1},'InitialCondition', ...
        num2str(beta0,16));

    si = si.setBlockParameter(wb,'Before','23');
    si = si.setBlockParameter(wb,'After','22.5');
    si = si.setBlockParameter(wb,'Time','2');

    si = si.setModelParameter( ...
        'StopTime','60', ...
        'Solver','ode45', ...
        'MaxStep','0.05', ...
        'RelTol','1e-7', ...
        'AbsTol','1e-9');

    out = sim(si);

    speedTS = out.get('WIND_PITCH_rotor_rpm');
    pitchTS = out.get('WIND_PITCH_pitch_actual_deg');
    rateTS = out.get('WIND_PITCH_pitch_rate_deg_s');

    t = double(speedTS.Time(:));
    rpm = double(speedTS.Data(:));

    tr = double(rateTS.Time(:));
    rate = double(rateTS.Data(:));

    assert(all(isfinite([rpm;rate])), ...
        'Nonfinite simulation result.');

    assert(max(abs(rate)) <= 8.0001, ...
        'Pitch rate exceeded configured limit.');

    assert(abs(rpm(1)-12.1)<1e-3, ...
        'Initial equilibrium not reproduced.');

    post = t>=2;

    PeakUnderspeed_pct(k) = ...
        max(0,100*(1-min(rpm)/12.1));

    RMSError_rpm(k) = sqrt( ...
        trapz(t(post),(rpm(post)-12.1).^2) / ...
        (t(find(post,1,'last'))-t(find(post,1))));

    MaxRate_deg_s(k) = max(abs(rate));

    Travel_deg(k) = trapz(tr,abs(rate));

    outside = find(t>=2 & ...
        abs(rpm-12.1)>0.121);

    if isempty(outside)
        Recovery1pct_s(k) = 0;
    elseif outside(end)<numel(t)
        Recovery1pct_s(k) = t(outside(end)+1)-2;
    end

    S{k}.speed = speedTS;
    S{k}.pitch = pitchTS;

    fprintf('%s completed.\n',names(k));

end

%% Regression checks against Phase 4B

assert(abs(PeakUnderspeed_pct(1)-1.2345)<0.03, ...
    'Fixed PI baseline mismatch.');

assert(abs(PeakUnderspeed_pct(4)-2.5184)<0.03, ...
    'Scheduled PI baseline mismatch.');

%% Results

T = table(names,PeakUnderspeed_pct, ...
    RMSError_rpm,MaxRate_deg_s, ...
    Travel_deg,Recovery1pct_s);

disp(' ');
disp('=== WIND-PITCH PHASE 4D RESULTS ===');
disp(T);

%% Plots

figure('Name','WIND-PITCH Phase 4D');

subplot(2,1,1);
hold on;

for k=1:n
    plot(S{k}.speed.Time,S{k}.speed.Data, ...
        'LineWidth',1.3);
end

yline(12.1,'--','Rated');
ylabel('Rotor speed [rpm]');
title('High-wind gain attribution: 23 to 22.5 m/s');
legend(names,'Location','best');
grid on;

subplot(2,1,2);
hold on;

for k=1:n
    plot(S{k}.pitch.Time,S{k}.pitch.Data, ...
        'LineWidth',1.3);
end

xlabel('Time [s]');
ylabel('Actual pitch [deg]');
title('Collective pitch response');
legend(names,'Location','best');
grid on;

%% Save evidence

writetable(T,'WIND_PITCH_Phase4D_Results.csv');

save('WIND_PITCH_Phase4D_Results.mat', ...
    'T','S');

fprintf('\nPHASE 4D COMPLETED\n');
