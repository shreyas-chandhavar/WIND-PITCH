
%% WIND-PITCH | PHASE 5C-1
% Rev B vs Rev C with FROZEN fixed PI + anti-windup
%
% Two simulations only.
% All controller and actuator parameters explicit.
% No model changes. No figures.

clc;

fprintf('\n====================================\n');
fprintf(' WIND-PITCH | PHASE 5C-1\n');
fprintf(' CONTROLLED REVISION COMPARISON\n');
fprintf('====================================\n');

%% 1. EXISTING MODELS AND DATA

models = {
    'WIND_PITCH_Phase4B_GainScheduledPI_Auto_01'
    'WIND_PITCH_ResearchPlant_RevC_Generator_02'
};

D = load('WIND_PITCH_Phase4B_Results.mat');
P = load('WIND_PITCH_Phase4A_OperatingPoints.mat');

betaGrid = D.betaGrid;

KpFixed = P.KpFixed;
KiFixed = P.KiFixed;

kp = KpFixed*ones(size(betaGrid));
ki = KiFixed*ones(size(betaGrid));

ix = find(abs(P.T.Wind_mps-15)<1e-9);

assert(numel(ix)==1, ...
    '15 m/s operating point not found.');

beta15 = P.T.BetaEq_deg(ix);

%% 2. RESULTS

Model = strings(2,1);
InitialRPM = zeros(2,1);
PeakOS_pct = zeros(2,1);
FinalRPM = zeros(2,1);
RMSError_rpm = zeros(2,1);
MaxPitchRate_deg_s = zeros(2,1);
MaxTorque_Nm = zeros(2,1);
MaxTorqueSlew_Nms = zeros(2,1);
MaxPowerDeviation_kW = zeros(2,1);

%% 3. TWO CONTROLLED SIMULATIONS

for k = 1:2

    mdl = models{k};

    assert(isfile([mdl '.slx']), ...
        'Missing Simulink model: %s',mdl);

    load_system(mdl);

    actInts = find_system( ...
        [mdl '/Collective_Pitch_Actuator'], ...
        'SearchDepth',1, ...
        'BlockType','Integrator');

    assert(numel(actInts)==1, ...
        'Actuator state not uniquely identified.');

    si = Simulink.SimulationInput(mdl);

    %% Frozen controller configuration

    si = si.setVariable( ...
        'WP_KpGrid',kp,'Workspace',mdl);

    si = si.setVariable( ...
        'WP_KiGrid',ki,'Workspace',mdl);

    si = si.setVariable( ...
        'beta_eq',beta15,'Workspace',mdl);

    si = si.setVariable( ...
        'tau_act_s',0.30,'Workspace',mdl);

    si = si.setVariable( ...
        'pitch_max_rate_deg_s',8, ...
        'Workspace',mdl);

    si = si.setVariable( ...
        'Tt_aw_s',1.0,'Workspace',mdl);

    si = si.setVariable( ...
        'generator_mode',1,'Workspace',mdl);

    si = si.setVariable( ...
        'tau_meas_s',0.20,'Workspace',mdl);

    si = si.setBlockParameter( ...
        actInts{1},'InitialCondition', ...
        num2str(beta15,16));

    %% Wind disturbance

    wb = [mdl '/Wind_Step_mps'];

    si = si.setBlockParameter(wb,'Before','15');
    si = si.setBlockParameter(wb,'After','17');
    si = si.setBlockParameter(wb,'Time','2');

    %% Numerical settings

    si = si.setModelParameter( ...
        'StopTime','60', ...
        'Solver','ode45', ...
        'MaxStep','0.05', ...
        'RelTol','1e-7', ...
        'AbsTol','1e-9');

    fprintf('\nRunning model %d/2: %s\n',k,mdl);

    out = sim(si);

    %% Extract results

    rpmTS = out.get('WIND_PITCH_rotor_rpm');

    rateTS = out.get( ...
        'WIND_PITCH_pitch_rate_deg_s');

    torqueTS = out.get( ...
        'WIND_PITCH_gen_torque_HSS_Nm');

    powerTS = out.get( ...
        'WIND_PITCH_generator_electric_power_W');

    t = double(rpmTS.Time(:));
    rpm = double(rpmTS.Data(:));

    rate = double(rateTS.Data(:));

    tt = double(torqueTS.Time(:));
    torque = double(torqueTS.Data(:));

    power = double(powerTS.Data(:));

    assert(all(isfinite( ...
        [rpm;rate;torque;power])), ...
        'Nonfinite simulation output.');

    assert(all(diff(t)>0), ...
        'Rotor-speed time vector is invalid.');

    assert(all(diff(tt)>0), ...
        'Torque time vector is invalid.');

    %% Engineering metrics

    Model(k) = string(mdl);

    InitialRPM(k) = rpm(1);

    PeakOS_pct(k) = ...
        max(0,100*(max(rpm)/12.1-1));

    FinalRPM(k) = rpm(end);

    post = t>=2;

    RMSError_rpm(k) = sqrt( ...
        trapz(t(post),(rpm(post)-12.1).^2) / ...
        (t(find(post,1,'last'))- ...
         t(find(post,1,'first'))));

    MaxPitchRate_deg_s(k) = max(abs(rate));

    MaxTorque_Nm(k) = max(torque);

    MaxTorqueSlew_Nms(k) = ...
        max(abs(diff(torque)./diff(tt)));

    MaxPowerDeviation_kW(k) = ...
        max(abs(power-5e6))/1000;

    assert(abs(InitialRPM(k)-12.1)<0.001, ...
        'Initial equilibrium mismatch.');

    assert(MaxPitchRate_deg_s(k)<=8.0001, ...
        'Pitch-rate limit violation.');

    fprintf('Peak overspeed: %.5f %%\n',PeakOS_pct(k));
    fprintf('RMS error: %.5f rpm\n',RMSError_rpm(k));

end

%% 4. REGRESSION CHECK

baselineReference = 7.2963;

baselineDifference = ...
    abs(PeakOS_pct(1)-baselineReference);

fprintf('\n--- PHASE 5A REPRODUCTION ---\n');

fprintf('Expected original result: %.4f %%\n', ...
    baselineReference);

fprintf('Reproduced original result: %.4f %%\n', ...
    PeakOS_pct(1));

if baselineDifference<0.03
    fprintf('FROZEN CONTROLLER BASELINE: PASSED\n');
else
    fprintf('FROZEN CONTROLLER BASELINE: REVIEW REQUIRED\n');
end

%% 5. COMPARISON TABLE

Results = table( ...
    Model,InitialRPM,PeakOS_pct,FinalRPM, ...
    RMSError_rpm,MaxPitchRate_deg_s, ...
    MaxTorque_Nm,MaxTorqueSlew_Nms, ...
    MaxPowerDeviation_kW);

fprintf('\n--- PHASE 5C-1 RESULTS ---\n');
disp(Results);

fprintf('\nRev C minus original overspeed: %+.5f pp\n', ...
    PeakOS_pct(2)-PeakOS_pct(1));

%% 6. SAVE

writetable(Results, ...
    'WIND_PITCH_Phase5C1_Results.csv');

save('WIND_PITCH_Phase5C1_Results.mat', ...
    'Results','baselineDifference');

fprintf('\nPHASE 5C-1 COMPLETED\n');
fprintf('Original Simulink models preserved.\n');
