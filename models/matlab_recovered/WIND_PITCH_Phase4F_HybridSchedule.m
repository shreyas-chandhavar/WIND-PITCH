
%% WIND-PITCH | PHASE 4F
% Hybrid gain scheduling - preliminary regression
% Reuses existing Phase 4B Simulink model
% No model rebuild or permanent modification

clc;
close all;

%% 1. LOAD EXISTING RESULTS

D = load('WIND_PITCH_Phase4B_Results.mat');
P = load('WIND_PITCH_Phase4A_OperatingPoints.mat');

mdl = char(D.mdl);

assert(isfile([mdl '.slx']), ...
    'Phase 4B Simulink model missing.');

load_system(mdl);

%% 2. CONSTRUCT HYBRID SCHEDULE

betaGrid = D.betaGrid;

KpHybrid = max(D.kpGrid,P.KpFixed);
KiHybrid = max(D.kiGrid,P.KiFixed);

fprintf('\n=== WIND-PITCH PHASE 4F ===\n');
fprintf('Hybrid gain schedule\n\n');

G = table(betaGrid(:),KpHybrid(:),KiHybrid(:), ...
    'VariableNames',{'Pitch_deg','Kp','Ki'});

disp(G);

%% 3. SET OPERATING CONDITIONS

U0 = [12;15;23];
U1 = [12.5;15.5;22.5];

n = numel(U0);

PeakOS_pct = zeros(n,1);
PeakUS_pct = zeros(n,1);
RMSError_rpm = zeros(n,1);
Recovery1pct_s = nan(n,1);
MaxRate_deg_s = zeros(n,1);
Travel_deg = zeros(n,1);

InitialKp = zeros(n,1);
InitialKi = zeros(n,1);

S = cell(n,1);

actInts = find_system( ...
    [mdl '/Collective_Pitch_Actuator'], ...
    'LookUnderMasks','all', ...
    'SearchDepth',1, ...
    'BlockType','Integrator');

assert(numel(actInts)==1, ...
    'Actuator integrator not uniquely identified.');

actState = actInts{1};

wb = [mdl '/Wind_Step_mps'];

%% 4. EXECUTE NONLINEAR SIMULATIONS

for k = 1:n

    idx = find(P.T.Wind_mps==U0(k),1);

    assert(~isempty(idx), ...
        'Operating point missing.');

    beta0 = P.T.BetaEq_deg(idx);

    si = Simulink.SimulationInput(mdl);

    si = si.setVariable( ...
        'WP_KpGrid',KpHybrid,'Workspace',mdl);

    si = si.setVariable( ...
        'WP_KiGrid',KiHybrid,'Workspace',mdl);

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

    si = si.setBlockParameter(wb, ...
        'Before',num2str(U0(k)));

    si = si.setBlockParameter(wb, ...
        'After',num2str(U1(k)));

    si = si.setBlockParameter(wb,'Time','2');

    si = si.setModelParameter( ...
        'StopTime','60', ...
        'Solver','ode45', ...
        'MaxStep','0.05', ...
        'RelTol','1e-7', ...
        'AbsTol','1e-9');

    out = sim(si);

    %% 5. EXTRACT SIGNALS

    rpmTS = out.get('WIND_PITCH_rotor_rpm');
    rateTS = out.get('WIND_PITCH_pitch_rate_deg_s');
    kpTS = out.get('WIND_PITCH_Kp_scheduled');
    kiTS = out.get('WIND_PITCH_Ki_scheduled');

    t = double(rpmTS.Time(:));
    rpm = double(rpmTS.Data(:));

    tr = double(rateTS.Time(:));
    rate = double(rateTS.Data(:));

    assert(all(isfinite([rpm;rate])), ...
        'Nonfinite simulation outputs.');

    assert(abs(rpm(1)-12.1)<1e-3, ...
        'Initial equilibrium mismatch.');

    assert(max(abs(rate))<=8.0001, ...
        'Pitch rate exceeded limit.');

    %% 6. PERFORMANCE METRICS

    PeakOS_pct(k) = ...
        max(0,100*(max(rpm)/12.1-1));

    PeakUS_pct(k) = ...
        max(0,100*(1-min(rpm)/12.1));

    post = t>=2;

    RMSError_rpm(k) = sqrt( ...
        trapz(t(post),(rpm(post)-12.1).^2) / ...
        (t(find(post,1,'last'))- ...
         t(find(post,1,'first'))));

    MaxRate_deg_s(k) = max(abs(rate));

    Travel_deg(k) = trapz(tr,abs(rate));

    InitialKp(k) = double(kpTS.Data(1));
    InitialKi(k) = double(kiTS.Data(1));

    outside = find(t>=2 & ...
        abs(rpm-12.1)>0.121);

    if isempty(outside)

        Recovery1pct_s(k) = 0;

    elseif outside(end)<numel(t)

        Recovery1pct_s(k) = t(outside(end)+1)-2;

    end

    S{k}.rpm = rpmTS;
    S{k}.rate = rateTS;
    S{k}.kp = kpTS;
    S{k}.ki = kiTS;

    fprintf('Hybrid %.1f -> %.1f m/s completed.\n', ...
        U0(k),U1(k));

end

%% 7. RESULTS TABLE

T = table(U0,U1,InitialKp,InitialKi, ...
    PeakOS_pct,PeakUS_pct,RMSError_rpm, ...
    Recovery1pct_s,MaxRate_deg_s,Travel_deg);

disp(' ');
disp('=== PHASE 4F | HYBRID RESULTS ===');
disp(T);

%% 8. REGRESSION CHECKS

% Previously observed:
% 12 m/s original scheduled: 1.8576% OS
% 15 m/s fixed PI:           1.9695% OS
% 23 m/s fixed PI:           1.2345% US

reference = [1.8576;1.9695;1.2345];

observed = [ ...
    PeakOS_pct(1);
    PeakOS_pct(2);
    PeakUS_pct(3)];

delta = abs(observed-reference);

fprintf('\nRegression differences [percentage points]:\n');
disp(delta);

if all(delta<0.03)

    fprintf('HYBRID REGRESSION: PASSED\n');

else

    fprintf('HYBRID REGRESSION: REVIEW REQUIRED\n');

end

%% 9. OVERLAY WITH EXISTING CONTROLLERS

figure('Name','WIND-PITCH Phase 4F');

for k = 1:n

    subplot(3,1,k);
    hold on;

    fixedTS = D.S{2*k-1}.rpm;
    scheduledTS = D.S{2*k}.rpm;
    hybridTS = S{k}.rpm;

    plot(fixedTS.Time,fixedTS.Data, ...
        'LineWidth',1.3);

    plot(scheduledTS.Time,scheduledTS.Data, ...
        'LineWidth',1.3);

    plot(hybridTS.Time,hybridTS.Data, ...
        '--','LineWidth',1.6);

    yline(12.1,':','Rated');

    title(sprintf('Wind %.1f to %.1f m/s', ...
        U0(k),U1(k)));

    ylabel('Rotor speed [rpm]');

    legend('Fixed PI','Original scheduled PI', ...
        'Hybrid PI','Location','best');

    grid on;

end

xlabel('Time [s]');

%% 10. SAVE DEVELOPMENT EVIDENCE

writetable(T,'WIND_PITCH_Phase4F_Results.csv');

save('WIND_PITCH_Phase4F_Results.mat', ...
    'T','S','KpHybrid','KiHybrid', ...
    'betaGrid','delta');

fprintf('\nPHASE 4F COMPLETED\n');
fprintf('Hybrid schedule remains a development candidate.\n');
