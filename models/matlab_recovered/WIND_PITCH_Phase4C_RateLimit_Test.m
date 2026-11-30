
%% WIND-PITCH | PHASE 4C
% Test gain scheduling under reduced actuator rate capability.
% Reuses Phase 4B Simulink model; does not modify or rebuild it.

clc;
close all;

mdl = 'WIND_PITCH_Phase4B_GainScheduledPI_Auto_01';

assert(isfile([mdl '.slx']), 'Phase 4B model not found.');
load_system(mdl);

D = load('WIND_PITCH_Phase4B_Results.mat');
P = load('WIND_PITCH_Phase4A_OperatingPoints.mat');

betaGrid = D.betaGrid;
kpSchedule = D.kpGrid;
kiSchedule = D.kiGrid;

ix = find(P.T.Wind_mps==12,1);
assert(~isempty(ix), '12 m/s operating point not found.');
beta0 = P.T.BetaEq_deg(ix);

% Locate the existing actuator state integrator
actSys = [mdl '/Collective_Pitch_Actuator'];
actInts = find_system(actSys, ...
    'LookUnderMasks','all', ...
    'SearchDepth',1, ...
    'BlockType','Integrator');

assert(numel(actInts)==1, ...
    'Actuator integrator not uniquely identified.');

actState = actInts{1};

rateLimits = [8;8;0.5;0.5];
scheduled = [false;true;false;true];

n = 4;
Controller = strings(n,1);
RateLimit_deg_s = rateLimits;

PeakOS_pct = zeros(n,1);
RMSError_rpm = zeros(n,1);
MaxRate_deg_s = zeros(n,1);
Travel_deg = zeros(n,1);
LimitedTime_s = zeros(n,1);

S = cell(n,1);

for k = 1:n

    si = Simulink.SimulationInput(mdl);

    if scheduled(k)
        Controller(k) = "Scheduled PI + AW";
        kp = kpSchedule;
        ki = kiSchedule;
    else
        Controller(k) = "Fixed PI + AW";
        kp = P.KpFixed*ones(size(betaGrid));
        ki = P.KiFixed*ones(size(betaGrid));
    end

    si = si.setVariable('WP_KpGrid',kp, ...
        'Workspace',mdl);
    si = si.setVariable('WP_KiGrid',ki, ...
        'Workspace',mdl);

    si = si.setVariable('beta_eq',beta0, ...
        'Workspace',mdl);
    si = si.setVariable('tau_act_s',0.30, ...
        'Workspace',mdl);
    si = si.setVariable('Tt_aw_s',1.0, ...
        'Workspace',mdl);
    si = si.setVariable('pitch_max_rate_deg_s', ...
        rateLimits(k),'Workspace',mdl);

    si = si.setBlockParameter(actState, ...
        'InitialCondition',num2str(beta0,16));

    wb = [mdl '/Wind_Step_mps'];
    si = si.setBlockParameter(wb,'Before','12');
    si = si.setBlockParameter(wb,'After','12.5');
    si = si.setBlockParameter(wb,'Time','2');

    si = si.setModelParameter( ...
        'StopTime','60', ...
        'Solver','ode45', ...
        'MaxStep','0.05', ...
        'RelTol','1e-7', ...
        'AbsTol','1e-9');

    out = sim(si);

    rpmTS = out.get('WIND_PITCH_rotor_rpm');
    rateTS = out.get('WIND_PITCH_pitch_rate_deg_s');
    rawTS = out.get( ...
        'WIND_PITCH_pitch_unlimited_rate_deg_s');

    t = double(rpmTS.Time(:));
    rpm = double(rpmTS.Data(:));

    tr = double(rateTS.Time(:));
    rate = double(rateTS.Data(:));

    tu = double(rawTS.Time(:));
    raw = double(rawTS.Data(:));

    assert(all(isfinite([rpm;rate;raw])), ...
        'Invalid simulation outputs.');

    assert(max(abs(rate))<=rateLimits(k)+1e-4, ...
        'Pitch rate limit violation.');

    PeakOS_pct(k) = 100*(max(rpm)/12.1-1);
    MaxRate_deg_s(k) = max(abs(rate));

    post = t>=2;
    tp = t(post);
    err = rpm(post)-12.1;

    RMSError_rpm(k) = ...
        sqrt(trapz(tp,err.^2)/(tp(end)-tp(1)));

    Travel_deg(k) = trapz(tr,abs(rate));

    LimitedTime_s(k) = trapz(tu, ...
        double(abs(raw)>rateLimits(k)+0.01));

    S{k}.rpm = rpmTS;
    S{k}.rate = rateTS;

    fprintf('%s | rate %.1f | peak OS %.4f %%\n', ...
        Controller(k),rateLimits(k),PeakOS_pct(k));

end

%% Check reproduction of existing nominal results

assert(abs(PeakOS_pct(1)-3.8490)<0.03, ...
    'Fixed PI reference reproduction failed.');

assert(abs(PeakOS_pct(2)-1.8576)<0.03, ...
    'Scheduled PI reference reproduction failed.');

%% Engineering table

T = table(Controller,RateLimit_deg_s, ...
    PeakOS_pct,RMSError_rpm, ...
    MaxRate_deg_s,Travel_deg,LimitedTime_s);

fprintf('\n=== WIND-PITCH PHASE 4C RESULTS ===\n');
disp(T);

%% Rotor speed plots

figure('Name','WIND-PITCH Phase 4C');

subplot(2,1,1);
hold on;

for k=1:2
    plot(S{k}.rpm.Time,S{k}.rpm.Data, ...
        'LineWidth',1.5);
end

yline(12.1,'--','Rated');
title('Nominal actuator: 8 deg/s');
ylabel('Rotor speed [rpm]');
legend('Fixed PI + AW','Scheduled PI + AW');
grid on;

subplot(2,1,2);
hold on;

for k=3:4
    plot(S{k}.rpm.Time,S{k}.rpm.Data, ...
        'LineWidth',1.5);
end

yline(12.1,'--','Rated');
title('Restricted actuator: 0.5 deg/s');
xlabel('Time [s]');
ylabel('Rotor speed [rpm]');
legend('Fixed PI + AW','Scheduled PI + AW');
grid on;

%% Save results

writetable(T,'WIND_PITCH_Phase4C_Results.csv');
save('WIND_PITCH_Phase4C_Results.mat','T','S');

fprintf('\nPHASE 4C COMPLETED\n');


