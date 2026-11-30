
%% WIND-PITCH | PHASE 3H
% Actuator-aware PI anti-windup
% Creates a NEW editable Simulink model from Phase 3D.
% Original PI baseline remains unchanged.
%
% Feedback:
% eAW = beta_actual + tau_act * beta_rate - beta_command
%
% Integral state derivative:
% dI/dt = speed_error + eAW/(Ki*Tt_aw)
%
% Preliminary tracking time constant Tt_aw = 1.0 s.
% No Control System Toolbox required.

clc;
close all;

%% 1. SOURCE MODEL

src = 'WIND_PITCH_Phase3D_FixedPI_Auto';

assert(isfile([src '.slx']), ...
    'Phase 3D model not found.');

load_system(src);

% Create a unique copy
base = 'WIND_PITCH_Phase3H_TrackingAW_Auto';
mdl = base;
copyNumber = 1;

while isfile([mdl '.slx']) || bdIsLoaded(mdl)
    mdl = sprintf('%s_%02d',base,copyNumber);
    copyNumber = copyNumber + 1;
end

save_system(src,[mdl '.slx']);
load_system(mdl);

%% 2. DEFINE ANTI-WINDUP PARAMETER

mws = get_param(mdl,'ModelWorkspace');

assignin(mws,'Tt_aw_s',1.0);

assert(evalin(mws,'Kp_PI')>0);
assert(evalin(mws,'Ki_PI')>0);

fprintf('\n=== WIND-PITCH PHASE 3H ===\n');
fprintf('New Simulink model: %s.slx\n',mdl);
fprintf('Anti-windup tracking time: 1.0 s\n');
fprintf('Original PI gains retained.\n');

%% 3. MODIFY PI SUBSYSTEM IN THE COPY

oldPI = [mdl '/Fixed_PI_No_AntiWindup'];

assert(getSimulinkBlockHandle(oldPI)~=-1, ...
    'Original PI subsystem not found.');

set_param(oldPI,'Name','Fixed_PI_TrackingAW');

piSys = [mdl '/Fixed_PI_TrackingAW'];

% Add a second input for the anti-windup signal
add_block('simulink/Ports & Subsystems/In1', ...
    [piSys '/AW_Tracking_Error_deg'], ...
    'Position',[25 530 55 550], ...
    'Port','2');

% Convert tracking discrepancy to integral correction
add_block('simulink/Math Operations/Gain', ...
    [piSys '/AW_Correction_Gain'], ...
    'Position',[115 520 220 565], ...
    'Gain','1/(Ki_PI*Tt_aw_s)');

% Add normal PI speed error and AW correction
add_block('simulink/Math Operations/Sum', ...
    [piSys '/Integral_Derivative_Sum'], ...
    'Position',[215 305 255 355], ...
    'Inputs','++');

% Remove the original direct connection to the integrator
delete_line(piSys, ...
    'Speed_Error_meas_minus_rated/1', ...
    'Integral_of_Error_rad/1');

% Reconnect via the new summation block
add_line(piSys, ...
    'Speed_Error_meas_minus_rated/1', ...
    'Integral_Derivative_Sum/1', ...
    'autorouting','smart');

add_line(piSys, ...
    'AW_Tracking_Error_deg/1', ...
    'AW_Correction_Gain/1', ...
    'autorouting','smart');

add_line(piSys, ...
    'AW_Correction_Gain/1', ...
    'Integral_Derivative_Sum/2', ...
    'autorouting','smart');

add_line(piSys, ...
    'Integral_Derivative_Sum/1', ...
    'Integral_of_Error_rad/1', ...
    'autorouting','smart');

%% 4. BUILD ACTUATOR TRACKING FEEDBACK

% Multiply actual pitch rate by actuator time constant
add_block('simulink/Math Operations/Gain', ...
    [mdl '/AW_Tau_Times_Rate'], ...
    'Position',[1210 940 1300 985], ...
    'Gain','tau_act_s');

% beta_actual + tau*beta_rate - beta_command
add_block('simulink/Math Operations/Sum', ...
    [mdl '/AW_Tracking_Discrepancy'], ...
    'Position',[1370 940 1420 1015], ...
    'Inputs','++-');

% Actual pitch
add_line(mdl, ...
    'Collective_Pitch_Actuator/1', ...
    'AW_Tracking_Discrepancy/1', ...
    'autorouting','smart');

% Actual rate
add_line(mdl, ...
    'Collective_Pitch_Actuator/2', ...
    'AW_Tau_Times_Rate/1', ...
    'autorouting','smart');

add_line(mdl, ...
    'AW_Tau_Times_Rate/1', ...
    'AW_Tracking_Discrepancy/2', ...
    'autorouting','smart');

% Requested pitch command
add_line(mdl, ...
    'Fixed_PI_TrackingAW/1', ...
    'AW_Tracking_Discrepancy/3', ...
    'autorouting','smart');

% Feed discrepancy into PI integral correction
add_line(mdl, ...
    'AW_Tracking_Discrepancy/1', ...
    'Fixed_PI_TrackingAW/2', ...
    'autorouting','smart');

%% 5. ADD ANTI-WINDUP SIGNAL LOG

add_block('simulink/Sinks/To Workspace', ...
    [mdl '/AW_Tracking_Log'], ...
    'Position',[1530 950 1790 995], ...
    'VariableName','WIND_PITCH_AW_tracking_error_deg', ...
    'SaveFormat','Timeseries');

add_line(mdl, ...
    'AW_Tracking_Discrepancy/1', ...
    'AW_Tracking_Log/1', ...
    'autorouting','smart');

%% 6. SAVE MODEL

set_param(mdl, ...
    'StopTime','40', ...
    'Solver','ode45', ...
    'MaxStep','0.05', ...
    'RelTol','1e-7', ...
    'AbsTol','1e-9');

save_system(mdl,[mdl '.slx']);

set_param(mdl,'SimulationCommand','update');

fprintf('Anti-windup model built successfully.\n');

%% 7. RUN TWO CONTROLLED COMPARISONS

rateCases = [8.0,0.5];

peakOS = zeros(2,1);
finalRPM = zeros(2,1);
maxRate = zeros(2,1);
travel = zeros(2,1);
maxAW = zeros(2,1);
maxIntegral = zeros(2,1);
limitedTime = zeros(2,1);

resultsData = cell(2,1);

for k = 1:2

    si = Simulink.SimulationInput(mdl);

    si = si.setVariable( ...
        'tau_act_s',0.30,'Workspace',mdl);

    si = si.setVariable( ...
        'pitch_max_rate_deg_s',rateCases(k), ...
        'Workspace',mdl);

    windBlock = [mdl '/Wind_Step_mps'];

    si = si.setBlockParameter( ...
        windBlock,'Before','15');

    si = si.setBlockParameter( ...
        windBlock,'After','17');

    si = si.setBlockParameter( ...
        windBlock,'Time','2');

    si = si.setModelParameter( ...
        'StopTime','40');

    out = sim(si);

    rpmTS = out.get('WIND_PITCH_rotor_rpm');
    rateTS = out.get('WIND_PITCH_pitch_rate_deg_s');
    rawTS = out.get( ...
        'WIND_PITCH_pitch_unlimited_rate_deg_s');
    awTS = out.get( ...
        'WIND_PITCH_AW_tracking_error_deg');
    intTS = out.get( ...
        'WIND_PITCH_PI_integral_error_rad');

    rpm = double(rpmTS.Data(:));
    rr = double(rateTS.Data(:));
    raw = double(rawTS.Data(:));
    aw = double(awTS.Data(:));
    integral = double(intTS.Data(:));

    assert(all(isfinite( ...
        [rpm;rr;raw;aw;integral])), ...
        'Non-finite simulation result.');

    assert(max(abs(rr))<=rateCases(k)+1e-4, ...
        'Pitch-rate limit violated.');

    peakOS(k) = 100*(max(rpm)/12.1-1);
    finalRPM(k) = rpm(end);
    maxRate(k) = max(abs(rr));
    travel(k) = trapz(double(rateTS.Time(:)),abs(rr));
    maxAW(k) = max(abs(aw));
    maxIntegral(k) = max(abs(integral));

    limitedTime(k) = trapz( ...
        double(rawTS.Time(:)), ...
        double(abs(raw)>rateCases(k)+0.01));

    resultsData{k}.time = double(rpmTS.Time(:));
    resultsData{k}.rpm = rpm;
    resultsData{k}.integralTime = ...
        double(intTS.Time(:));
    resultsData{k}.integral = integral;

    fprintf('\n--- CASE %d ---\n',k);
    fprintf('Rate limit: %.2f deg/s\n',rateCases(k));
    fprintf('Peak overspeed: %.4f %%\n',peakOS(k));
    fprintf('Final speed: %.5f rpm\n',finalRPM(k));
    fprintf('Maximum rate: %.5f deg/s\n',maxRate(k));
    fprintf('Total pitch travel: %.5f deg\n',travel(k));
    fprintf('Maximum AW discrepancy: %.5f deg\n',maxAW(k));
    fprintf('Max integral state: %.6f rad\n',maxIntegral(k));
    fprintf('Rate-limited time: %.3f s\n',limitedTime(k));

end

%% 8. BASELINE CONSISTENCY CHECK

% When actuator saturation is absent,
% anti-windup correction should be approximately zero.

assert(maxAW(1)<1e-3, ...
    ['Unexpected AW correction in the 8 deg/s case. ' ...
     'Check the feedback implementation.']);

assert(abs(peakOS(1)-7.2963)<0.03, ...
    'Unrestricted baseline did not reproduce Phase 3F.');

fprintf('\nUnrestricted baseline check: PASSED\n');

%% 9. DISPLAY RESULTS

T = table(rateCases(:),peakOS,finalRPM, ...
    maxRate,travel,maxAW,maxIntegral,limitedTime, ...
    'VariableNames', ...
    {'RateLimit_deg_s','PeakOverspeed_pct', ...
    'FinalRPM','MaxRate_deg_s','Travel_deg', ...
    'MaxAW_deg','MaxIntegral_rad','LimitedTime_s'});

disp(T);

%% 10. PLOT RESULTS

figure('Name','WIND-PITCH Phase 3H - AW Pilot');

subplot(2,1,1);
hold on;

for k = 1:2
    plot(resultsData{k}.time, ...
        resultsData{k}.rpm,'LineWidth',1.5);
end

yline(12.1,'--','Rated');

ylabel('Rotor speed [rpm]');
title('Actuator-aware PI Anti-Windup');
legend('8 deg/s','0.5 deg/s','Location','best');
grid on;

subplot(2,1,2);
hold on;

for k = 1:2
    plot(resultsData{k}.integralTime, ...
        resultsData{k}.integral,'LineWidth',1.5);
end

xlabel('Time [s]');
ylabel('PI integral state [rad]');
title('Integral-State Behaviour');
legend('8 deg/s','0.5 deg/s','Location','best');
grid on;

save('WIND_PITCH_Phase3H_AW_Results.mat', ...
    'T','mdl','resultsData');

fprintf('\nPHASE 3H SIMULATIONS COMPLETED\n');
fprintf('Saved model: %s.slx\n',mdl);
