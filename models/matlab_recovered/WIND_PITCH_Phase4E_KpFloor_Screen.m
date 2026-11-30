
%% WIND-PITCH | PHASE 4E
% Proportional-gain lower-bound investigation
% Existing Phase 4B Simulink model
% No model rebuilding and no permanent parameter edits

clc;
close all;

D = load('WIND_PITCH_Phase4B_Results.mat');
P = load('WIND_PITCH_Phase4A_OperatingPoints.mat');

mdl = char(D.mdl);
assert(isfile([mdl '.slx']), 'Simulink model missing.');
load_system(mdl);

betaGrid = D.betaGrid;
kpOriginal = D.kpGrid;
kiOriginal = D.kiGrid;

kpFixed = P.KpFixed;
kiFixed = P.KiFixed;

ix = find(P.T.Wind_mps == 23,1);
assert(~isempty(ix), '23 m/s operating point missing.');

beta0 = P.T.BetaEq_deg(ix);

%% 1. CONTROLLER CANDIDATES

names = [
    "Fixed PI + AW"
    "Original scheduled PI + AW"
    "Scheduled PI, Kp minimum 10"
    "Scheduled PI, Kp minimum 15"
    "Fixed Kp, scheduled Ki"
];

kpCases = {
    kpFixed * ones(size(betaGrid))
    kpOriginal
    max(kpOriginal,10)
    max(kpOriginal,15)
    kpFixed * ones(size(betaGrid))
};

kiCases = {
    kiFixed * ones(size(betaGrid))
    kiOriginal
    kiOriginal
    kiOriginal
    kiOriginal
};

n = numel(names);

PeakUnderspeed_pct = zeros(n,1);
PeakOverspeed_pct = zeros(n,1);
RMSError_rpm = zeros(n,1);
Recovery1pct_s = nan(n,1);
MaxRate_deg_s = zeros(n,1);
Travel_deg = zeros(n,1);
InitialKp = zeros(n,1);
AeroDomainOK = false(n,1);

S = cell(n,1);

%% 2. EXISTING ACTUATOR INTEGRATOR

actInts = find_system( ...
    [mdl '/Collective_Pitch_Actuator'], ...
    'LookUnderMasks','all', ...
    'SearchDepth',1, ...
    'BlockType','Integrator');

assert(numel(actInts)==1, ...
    'Actuator integrator not identified.');

actState = actInts{1};
wb = [mdl '/Wind_Step_mps'];

mws = get_param(mdl,'ModelWorkspace');
tsrGrid = double(evalin(mws,'TSR'));
pitchGrid = double(evalin(mws,'pitch_deg'));

%% 3. RUN SIMULATIONS

for k = 1:n

    si = Simulink.SimulationInput(mdl);

    si = si.setVariable( ...
        'WP_KpGrid',kpCases{k},'Workspace',mdl);

    si = si.setVariable( ...
        'WP_KiGrid',kiCases{k},'Workspace',mdl);

    si = si.setVariable( ...
        'beta_eq',beta0,'Workspace',mdl);

    si = si.setVariable( ...
        'tau_act_s',0.30,'Workspace',mdl);

    si = si.setVariable( ...
        'Tt_aw_s',1.0,'Workspace',mdl);

    si = si.setVariable( ...
        'pitch_max_rate_deg_s',8,'Workspace',mdl);

    si = si.setBlockParameter( ...
        actState,'InitialCondition', ...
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

    %% 4. EXTRACT RESULTS

    rpmTS = out.get('WIND_PITCH_rotor_rpm');

    betaTS = out.get( ...
        'WIND_PITCH_pitch_actual_deg');

    rateTS = out.get( ...
        'WIND_PITCH_pitch_rate_deg_s');

    kpTS = out.get('WIND_PITCH_Kp_scheduled');

    tsrTS = out.get('WIND_PITCH_TSR');

    t = double(rpmTS.Time(:));
    rpm = double(rpmTS.Data(:));

    beta = double(betaTS.Data(:));

    tr = double(rateTS.Time(:));
    rate = double(rateTS.Data(:));

    lambda = double(tsrTS.Data(:));

    assert(all(isfinite([rpm;beta;rate;lambda])), ...
        'Nonfinite simulation output.');

    assert(abs(rpm(1)-12.1)<1e-3, ...
        'Initial rotor equilibrium mismatch.');

    assert(max(abs(rate))<=8.0001, ...
        'Pitch-rate constraint violated.');

    %% 5. ENGINEERING METRICS

    PeakUnderspeed_pct(k) = ...
        max(0,100*(1-min(rpm)/12.1));

    PeakOverspeed_pct(k) = ...
        max(0,100*(max(rpm)/12.1-1));

    post = t>=2;

    RMSError_rpm(k) = sqrt( ...
        trapz(t(post),(rpm(post)-12.1).^2) / ...
        (t(find(post,1,'last'))- ...
         t(find(post,1,'first'))));

    MaxRate_deg_s(k) = max(abs(rate));

    Travel_deg(k) = trapz(tr,abs(rate));

    InitialKp(k) = ...
        double(kpTS.Data(1));

    outside = find(t>=2 & ...
        abs(rpm-12.1)>0.01*12.1);

    if isempty(outside)

        Recovery1pct_s(k) = 0;

    elseif outside(end)<numel(t)

        Recovery1pct_s(k) = ...
            t(outside(end)+1)-2;

    end

    AeroDomainOK(k) = ...
        all(lambda>=min(tsrGrid)-1e-7 & ...
            lambda<=max(tsrGrid)+1e-7) && ...
        all(beta>=min(pitchGrid)-1e-7 & ...
            beta<=max(pitchGrid)+1e-7);

    S{k}.speed = rpmTS;
    S{k}.pitch = betaTS;
    S{k}.kp = kpTS;

    fprintf('%s completed.\n',names(k));

end

%% 6. REGRESSION CHECKS

assert(abs(PeakUnderspeed_pct(1)-1.2345)<0.03, ...
    'Fixed-controller reference mismatch.');

assert(abs(PeakUnderspeed_pct(2)-2.5184)<0.03, ...
    'Original scheduled-controller mismatch.');

assert(abs(PeakUnderspeed_pct(5)-1.2686)<0.03, ...
    'Mixed-gain controller reference mismatch.');

fprintf('\nRegression checks: PASSED\n');

%% 7. RESULTS

T = table(names,InitialKp, ...
    PeakUnderspeed_pct,PeakOverspeed_pct, ...
    RMSError_rpm,Recovery1pct_s, ...
    MaxRate_deg_s,Travel_deg,AeroDomainOK);

disp(' ');
disp('=== WIND-PITCH PHASE 4E RESULTS ===');
disp(T);

%% 8. COMPARISON PLOTS

figure('Name','WIND-PITCH Phase 4E');

subplot(3,1,1);
hold on;

for k=1:n
    plot(S{k}.speed.Time,S{k}.speed.Data, ...
        'LineWidth',1.3);
end

yline(12.1,'--','Rated');
ylabel('Rotor speed [rpm]');
title('23 to 22.5 m/s - High-Wind Comparison');
legend(names,'Location','best');
grid on;

subplot(3,1,2);
hold on;

for k=1:n
    plot(S{k}.pitch.Time,S{k}.pitch.Data, ...
        'LineWidth',1.3);
end

ylabel('Actual pitch [deg]');
title('Collective Pitch Response');
grid on;

subplot(3,1,3);
hold on;

for k=1:n
    plot(S{k}.kp.Time,S{k}.kp.Data, ...
        'LineWidth',1.3);
end

xlabel('Time [s]');
ylabel('Kp [deg/(rad/s)]');
title('Actual Scheduled Proportional Gain');
grid on;

%% 9. SAVE RESULTS

writetable(T,'WIND_PITCH_Phase4E_Results.csv');

save('WIND_PITCH_Phase4E_Results.mat', ...
    'T','S','kpCases','kiCases');

fprintf('\nPHASE 4E COMPLETED\n');
fprintf('No controller selected or frozen yet.\n');
