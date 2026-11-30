
%% WIND-PITCH | PHASE 3I
% Anti-windup tracking-time sensitivity
% Same PI gains, same wind event, same restricted actuator.
% Existing Simulink models remain unchanged.

clc;
close all;

baseModel = 'WIND_PITCH_Phase3D_FixedPI_Auto';
awModel = 'WIND_PITCH_Phase3H_TrackingAW_Auto';

load_system(baseModel);
load_system(awModel);

models = {baseModel,awModel,awModel,awModel};
names = {'No AW','AW Tt=0.5 s', ...
         'AW Tt=1.0 s','AW Tt=2.0 s'};
Tt_values = [NaN,0.5,1.0,2.0];

rateLimit = 0.5;
tauAct = 0.30;
ratedRPM = 12.1;

n = numel(models);

PeakOverspeed_pct = zeros(n,1);
FinalRPM = zeros(n,1);
PitchTravel_deg = zeros(n,1);
LimitedTime_s = zeros(n,1);
MaxIntegral_rad = zeros(n,1);
RecoveryWithin1pct_s = nan(n,1);

S = cell(n,1);

for k = 1:n

    mdl = models{k};

    si = Simulink.SimulationInput(mdl);

    si = si.setVariable('tau_act_s',tauAct, ...
        'Workspace',mdl);

    si = si.setVariable('pitch_max_rate_deg_s', ...
        rateLimit,'Workspace',mdl);

    if k > 1
        si = si.setVariable('Tt_aw_s', ...
            Tt_values(k),'Workspace',mdl);
    end

    wb = [mdl '/Wind_Step_mps'];

    si = si.setBlockParameter(wb,'Before','15');
    si = si.setBlockParameter(wb,'After','17');
    si = si.setBlockParameter(wb,'Time','2');

    si = si.setModelParameter( ...
        'StopTime','40', ...
        'Solver','ode45', ...
        'MaxStep','0.05', ...
        'RelTol','1e-7', ...
        'AbsTol','1e-9');

    out = sim(si);

    rpmTS = out.get('WIND_PITCH_rotor_rpm');
    rateTS = out.get('WIND_PITCH_pitch_rate_deg_s');
    rawTS = out.get( ...
        'WIND_PITCH_pitch_unlimited_rate_deg_s');
    intTS = out.get( ...
        'WIND_PITCH_PI_integral_error_rad');

    t = double(rpmTS.Time(:));
    rpm = double(rpmTS.Data(:));
    rate = double(rateTS.Data(:));
    raw = double(rawTS.Data(:));
    integral = double(intTS.Data(:));

    assert(all(isfinite([rpm;rate;raw;integral])), ...
        'Non-finite result in case %d.',k);

    assert(max(abs(rate))<=rateLimit+1e-4, ...
        'Pitch-rate limit violated in case %d.',k);

    PeakOverspeed_pct(k) = ...
        100*(max(rpm)/ratedRPM-1);

    FinalRPM(k) = rpm(end);

    PitchTravel_deg(k) = trapz( ...
        double(rateTS.Time(:)),abs(rate));

    LimitedTime_s(k) = trapz( ...
        double(rawTS.Time(:)), ...
        double(abs(raw)>rateLimit+0.01));

    MaxIntegral_rad(k) = max(abs(integral));

    % Approximate last threshold exceedance after wind step
    above = find(t>=2 & rpm>1.01*ratedRPM);

    if isempty(above)
        RecoveryWithin1pct_s(k) = 0;
    elseif rpm(end)>1.01*ratedRPM
        RecoveryWithin1pct_s(k) = NaN;
    else
        RecoveryWithin1pct_s(k) = t(above(end))-2;
    end

    S{k}.t = t;
    S{k}.rpm = rpm;

    fprintf('%s completed: peak overspeed %.4f %%\n', ...
        names{k},PeakOverspeed_pct(k));

end

%% Results table

T = table(string(names(:)), ...
    PeakOverspeed_pct,FinalRPM,PitchTravel_deg, ...
    LimitedTime_s,MaxIntegral_rad, ...
    RecoveryWithin1pct_s, ...
    'VariableNames', ...
    {'Controller','PeakOverspeed_pct','FinalRPM', ...
     'Travel_deg','LimitedTime_s', ...
     'MaxIntegral_rad','Recovery1pct_s'});

fprintf('\n=== PHASE 3I RESULTS ===\n');
disp(T);

% Check that the original baseline is reproduced
assert(abs(PeakOverspeed_pct(1)-9.7366)<0.03, ...
    'No-AW baseline did not reproduce Phase 3G.');

assert(abs(PeakOverspeed_pct(3)-9.7366)<0.03, ...
    'AW Tt=1.0 baseline did not reproduce Phase 3H.');

%% Rotor speed comparison

figure('Name','WIND-PITCH Phase 3I');
hold on;

for k = 1:n
    plot(S{k}.t,S{k}.rpm,'LineWidth',1.4);
end

yline(ratedRPM,'--','Rated');

xlabel('Time [s]');
ylabel('Rotor speed [rpm]');
title('Anti-windup Tracking-Time Sensitivity');
legend(names,'Location','best');
grid on;

%% Save

writetable(T,'WIND_PITCH_Phase3I_AW_Sensitivity.csv');

save('WIND_PITCH_Phase3I_AW_Sensitivity.mat', ...
    'T','S','Tt_values');

fprintf('\nPHASE 3I COMPLETED\n');
