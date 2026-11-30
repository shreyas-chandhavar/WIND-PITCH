
%% WIND-PITCH | PHASE 3G
% Diagnose potential PI integrator windup
% Compare 8 deg/s and 0.5 deg/s actuator limits
% Fixed PI controller, tau = 0.30 s
% No model modifications or controller retuning

clc;
close all;

mdl = 'WIND_PITCH_Phase3D_FixedPI_Auto';
load_system(mdl);

rateLimits = [8, 0.5];
tau = 0.30;

S = cell(2,1);

fprintf('\n=== PHASE 3G | WINDUP DIAGNOSTIC ===\n');

for k = 1:2

    si = Simulink.SimulationInput(mdl);

    si = si.setVariable( ...
        'tau_act_s',tau,'Workspace',mdl);

    si = si.setVariable( ...
        'pitch_max_rate_deg_s',rateLimits(k), ...
        'Workspace',mdl);

    windBlock = [mdl '/Wind_Step_mps'];

    si = si.setBlockParameter( ...
        windBlock,'Before','15');

    si = si.setBlockParameter( ...
        windBlock,'After','17');

    si = si.setBlockParameter( ...
        windBlock,'Time','2');

    si = si.setModelParameter( ...
        'StopTime','40', ...
        'Solver','ode45', ...
        'MaxStep','0.05', ...
        'RelTol','1e-7', ...
        'AbsTol','1e-9');

    out = sim(si);

    rpmTS = out.get('WIND_PITCH_rotor_rpm');

    cmdTS = out.get( ...
        'WIND_PITCH_pitch_command_deg');

    pitchTS = out.get( ...
        'WIND_PITCH_pitch_actual_deg');

    rateTS = out.get( ...
        'WIND_PITCH_pitch_rate_deg_s');

    S{k}.rpm = rpmTS;
    S{k}.cmd = cmdTS;
    S{k}.pitch = pitchTS;
    S{k}.rate = rateTS;

    % Interpolate command onto actual-pitch time base
    tc = double(cmdTS.Time(:));
    yc = double(cmdTS.Data(:));

    [tc,ia] = unique(tc,'last');

    tp = double(pitchTS.Time(:));
    yp = double(pitchTS.Data(:));

    cmdInterp = interp1( ...
        tc,yc(ia),tp,'linear','extrap');

    gap = cmdInterp-yp;

    S{k}.gapTime = tp;
    S{k}.gap = gap;

    % Discover PI integral state log
    loggedNames = string(who(out));

    match = loggedNames(contains( ...
        lower(loggedNames),'pi_integral'));

    if ~isempty(match)

        intTS = out.get(char(match(1)));
        S{k}.integral = intTS;

    else

        S{k}.integral = [];

    end

    fprintf('\nRate limit: %.2f deg/s\n', ...
        rateLimits(k));

    fprintf('Peak overspeed: %.4f %%\n', ...
        100*(max(rpmTS.Data(:))/12.1-1));

    fprintf('Maximum command-actual gap: %.5f deg\n', ...
        max(abs(gap)));

    fprintf('Maximum actual rate: %.5f deg/s\n', ...
        max(abs(rateTS.Data(:))));

    if ~isempty(S{k}.integral)

        fprintf('Maximum absolute PI integral state: %.6f rad\n', ...
            max(abs(S{k}.integral.Data(:))));

    else

        fprintf('PI integral state log not found.\n');

    end

end

%% Plot diagnostic comparisons

figure('Name','WIND-PITCH Phase 3G - Windup Diagnosis');

labels = {'8 deg/s','0.5 deg/s'};

subplot(3,1,1);
hold on;

for k = 1:2
    plot(S{k}.rpm.Time,S{k}.rpm.Data, ...
        'LineWidth',1.5);
end

ylabel('Rotor speed [rpm]');
title('Identical Wind Disturbance - Fixed PI');
legend(labels,'Location','best');
grid on;

subplot(3,1,2);
hold on;

for k = 1:2
    plot(S{k}.gapTime,S{k}.gap, ...
        'LineWidth',1.5);
end

ylabel('Command - actual [deg]');
title('Pitch Tracking Error');
legend(labels,'Location','best');
grid on;

subplot(3,1,3);
hold on;

hasIntegral = true;

for k = 1:2

    if isempty(S{k}.integral)
        hasIntegral = false;
        break;
    end

end

if hasIntegral

    for k = 1:2

        plot(S{k}.integral.Time, ...
            S{k}.integral.Data, ...
            'LineWidth',1.5);

    end

    ylabel('Integral state [rad]');
    title('PI Integral Accumulation');
    legend(labels,'Location','best');

else

    text(0.1,0.5, ...
        'PI integral log unavailable', ...
        'Units','normalized');

end

xlabel('Simulation time [s]');
grid on;

save('WIND_PITCH_Phase3G_Diagnostic.mat', ...
    'S','rateLimits','tau');

fprintf('\nPHASE 3G DIAGNOSTIC COMPLETED\n');
