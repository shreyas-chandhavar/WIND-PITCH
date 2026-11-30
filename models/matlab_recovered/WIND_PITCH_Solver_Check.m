
%% WIND-PITCH | Solver Sensitivity Check
% Phase 1F - Open-loop wind disturbance

clc;

mdl = 'WIND_PITCH_AeroPlant_v04_Auto';
load_system(mdl);

maxSteps = [0.10, 0.05, 0.01]; % seconds
finalRPM = zeros(size(maxSteps));
peakRPM = zeros(size(maxSteps));

for k = 1:numel(maxSteps)

    simIn = Simulink.SimulationInput(mdl);

    simIn = simIn.setModelParameter( ...
        'Solver','ode45', ...
        'StopTime','10', ...
        'MaxStep',num2str(maxSteps(k)), ...
        'RelTol','1e-7', ...
        'AbsTol','1e-9');

    result = sim(simIn);

    speed = result.get('WIND_PITCH_rotor_rpm');
    rpm = squeeze(speed.Data);

    finalRPM(k) = rpm(end);
    peakRPM(k) = max(rpm);
end

difference = abs(finalRPM - finalRPM(end));

results = table(maxSteps(:), finalRPM(:), ...
    peakRPM(:), difference(:), ...
    'VariableNames', ...
    {'MaxStep_s','FinalRPM','PeakRPM', ...
    'DifferenceFromFinest_RPM'});

disp(results);

% Preliminary numerical acceptance threshold
toleranceRPM = 0.001;

assert(all(difference < toleranceRPM), ...
    'Solver sensitivity exceeds the tolerance.');

fprintf('\nPHASE 1F SOLVER CHECK: PASSED\n');
