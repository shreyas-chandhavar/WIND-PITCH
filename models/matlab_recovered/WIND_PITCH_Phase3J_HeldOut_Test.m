
%% WIND-PITCH | PHASE 3J
% Independent controller comparison
% No controller retuning or model modification

clc;
close all;

models = {
    'WIND_PITCH_Phase3D_FixedPI_Auto'
    'WIND_PITCH_Phase3H_TrackingAW_Auto'
};

names = ["PI without AW"; "PI with AW"];

rated = 12.1;
rateLimit = 0.5;
tauAct = 0.30;
tEvent = 2;

n = numel(models);

PeakOS_pct = zeros(n,1);
FinalRPM = zeros(n,1);
Travel_deg = zeros(n,1);
MaxRate_deg_s = zeros(n,1);
LimitedTime_s = zeros(n,1);
Recovery1pct_s = nan(n,1);
PowerDeviation_kW = zeros(n,1);
AeroDomainOK = false(n,1);

S = cell(n,1);

%% RUN SIMULINK COMPARISONS

for k = 1:n

    mdl = models{k};
    load_system(mdl);

    si = Simulink.SimulationInput(mdl);

    si = si.setVariable( ...
        'tau_act_s',tauAct,'Workspace',mdl);

    si = si.setVariable( ...
        'pitch_max_rate_deg_s',rateLimit, ...
        'Workspace',mdl);

    if k == 2

        si = si.setVariable( ...
            'Tt_aw_s',1.0,'Workspace',mdl);

    end

    %% Wind disturbance

    wb = [mdl '/Wind_Step_mps'];

    si = si.setBlockParameter(wb,'Before','15');
    si = si.setBlockParameter(wb,'After','16');
    si = si.setBlockParameter(wb,'Time','2');

    si = si.setModelParameter( ...
        'StopTime','50', ...
        'Solver','ode45', ...
        'MaxStep','0.05', ...
        'RelTol','1e-7', ...
        'AbsTol','1e-9');

    out = sim(si);

    %% Retrieve physical signals

    rpmTS = out.get('WIND_PITCH_rotor_rpm');

    betaTS = out.get( ...
        'WIND_PITCH_pitch_actual_deg');

    rateTS = out.get( ...
        'WIND_PITCH_pitch_rate_deg_s');

    rawTS = out.get( ...
        'WIND_PITCH_pitch_unlimited_rate_deg_s');

    powerTS = out.get( ...
        'WIND_PITCH_generator_electric_power_W');

    tsrTS = out.get('WIND_PITCH_TSR');

    t = double(rpmTS.Time(:));
    rpm = double(rpmTS.Data(:));

    beta = double(betaTS.Data(:));
    rate = double(rateTS.Data(:));
    raw = double(rawTS.Data(:));
    power = double(powerTS.Data(:));
    lambda = double(tsrTS.Data(:));

    %% Numerical checks

    assert(all(isfinite( ...
        [rpm;beta;rate;raw;power;lambda])), ...
        'Non-finite simulation data.');

    assert(abs(rpm(1)-rated)<1e-4, ...
        'Incorrect initial operating point.');

    assert(max(abs(rate))<=rateLimit+1e-4, ...
        'Pitch-rate limit violation.');

    assert(all(beta>=-1e-4 & beta<=90+1e-4), ...
        'Pitch-angle limit violation.');

    %% Performance metrics

    PeakOS_pct(k) = 100*(max(rpm)/rated-1);

    FinalRPM(k) = rpm(end);

    MaxRate_deg_s(k) = max(abs(rate));

    Travel_deg(k) = trapz( ...
        double(rateTS.Time(:)),abs(rate));

    LimitedTime_s(k) = trapz( ...
        double(rawTS.Time(:)), ...
        double(abs(raw)>rateLimit+0.01));

    PowerDeviation_kW(k) = ...
        max(abs(power-5e6))/1000;

    %% Sustained recovery within +/-1% band
    % Sampled estimate: must remain inside the band
    % until the end of the observation period.

    outside = find(t>=tEvent & ...
        abs(rpm-rated)>0.01*rated);

    if isempty(outside)

        Recovery1pct_s(k) = 0;

    elseif outside(end)<numel(t)

        Recovery1pct_s(k) = ...
            t(outside(end)+1)-tEvent;

    end

    %% Aerodynamic table validity

    mws = get_param(mdl,'ModelWorkspace');

    tsrGrid = double(evalin(mws,'TSR'));
    pitchGrid = double(evalin(mws,'pitch_deg'));

    AeroDomainOK(k) = ...
        all(lambda>=min(tsrGrid)-1e-7) && ...
        all(lambda<=max(tsrGrid)+1e-7) && ...
        all(beta>=min(pitchGrid)-1e-7) && ...
        all(beta<=max(pitchGrid)+1e-7);

    %% Save signal histories

    S{k}.t = t;
    S{k}.rpm = rpm;

    S{k}.pitchTime = double(betaTS.Time(:));
    S{k}.pitch = beta;

    S{k}.rateTime = double(rateTS.Time(:));
    S{k}.rate = rate;

end

%% RESULTS TABLE

T = table(names,PeakOS_pct,FinalRPM, ...
    MaxRate_deg_s,Travel_deg,LimitedTime_s, ...
    Recovery1pct_s,PowerDeviation_kW, ...
    AeroDomainOK);

fprintf('\n====================================\n');
fprintf(' WIND-PITCH | PHASE 3J RESULTS\n');
fprintf('====================================\n');

disp(T);

fprintf('\nAW versus standard PI:\n');

fprintf('Peak overspeed change: %.5f pp\n', ...
    PeakOS_pct(2)-PeakOS_pct(1));

fprintf('Pitch travel change: %.3f %%\n', ...
    100*(Travel_deg(2)/Travel_deg(1)-1));

fprintf('Recovery time change: %.3f s\n', ...
    Recovery1pct_s(2)-Recovery1pct_s(1));

%% COMPARISON PLOTS

figure('Name','WIND-PITCH Phase 3J');

subplot(3,1,1);
hold on;

for k = 1:n
    plot(S{k}.t,S{k}.rpm,'LineWidth',1.5);
end

yline(rated,'--','Rated');
ylabel('Rotor speed [rpm]');
title('Held-out wind disturbance: 15 to 16 m/s');
legend(names,'Location','best');
grid on;

subplot(3,1,2);
hold on;

for k = 1:n
    plot(S{k}.pitchTime,S{k}.pitch, ...
        'LineWidth',1.5);
end

ylabel('Pitch angle [deg]');
title('Actual collective pitch');
legend(names,'Location','best');
grid on;

subplot(3,1,3);
hold on;

for k = 1:n
    plot(S{k}.rateTime,S{k}.rate, ...
        'LineWidth',1.5);
end

yline(rateLimit,'--');
yline(-rateLimit,'--');

xlabel('Time [s]');
ylabel('Pitch rate [deg/s]');
title('Actuator rate capability');
legend(names,'Location','best');
grid on;

%% SAVE ENGINEERING EVIDENCE

writetable(T,'WIND_PITCH_Phase3J_HeldOut.csv');

save('WIND_PITCH_Phase3J_HeldOut.mat','T','S');

fprintf('\nPHASE 3J SIMULATIONS COMPLETED\n');
