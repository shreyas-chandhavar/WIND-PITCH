
%% WIND-PITCH | PHASE 3F - Actuator capability pilot (fixed PI)
% Six identical 15 -> 17 m/s tests, modifying ONLY actuator rate and lag.
% Uses the existing Phase 3D editable Simulink plant and PI gains.
% Produces diagnostics, not an industrial pass/fail envelope.
% MATLAB + core Simulink (no extra toolboxes or manual rewiring).
%
% Inputs: WIND_PITCH_Phase3D_FixedPI_Auto.slx
% Outputs: WIND_PITCH_Phase3F_Pilot.csv/.mat and a heatmap.
% The first case reproduces the Phase 3E baseline (7.2963%).

clc;

mdl = 'WIND_PITCH_Phase3D_FixedPI_Auto';

assert(isfile([mdl '.slx']), ...
    'Phase 3D model not found in current MATLAB Drive folder.');

load_system(mdl);
mws = get_param(mdl,'ModelWorkspace');

assert(abs(evalin(mws,'U_initial')-15)<1e-10, ...
    'Unexpected saved wind initial condition.');

assert(abs(evalin(mws,'generator_mode')-1)<1e-10, ...
    'This pilot expects constant-power generator mode.');

assert(abs(evalin(mws,'Kp_PI')-20.78471795)<1e-5 && ...
       abs(evalin(mws,'Ki_PI')-2.74631165)<1e-5, ...
    'PI gains differ from frozen Phase 3C baseline.');

%% 1. DEFINE ACTUATOR CAPABILITY SCENARIOS

% NREL reference pitch-rate limit and hypothetical reduced limits
rateLimits = [8.0, 1.0, 0.5];   % deg/s

% Hypothetical actuator response times
actuatorTaus = [0.30, 0.80];    % seconds

nCases = numel(rateLimits)*numel(actuatorTaus);

%% 2. ALLOCATE RESULT ARRAYS

RateLimit_deg_s = zeros(nCases,1);
Tau_s = zeros(nCases,1);

PeakRPM = zeros(nCases,1);
PeakOverspeed_pct = zeros(nCases,1);
FinalRPM = zeros(nCases,1);

MaxPitchRate_deg_s = zeros(nCases,1);
PitchTravel_deg = zeros(nCases,1);
RateLimitedTime_s = zeros(nCases,1);

MaxPowerDeviation_kW = zeros(nCases,1);
WithinAeroTable = false(nCases,1);

refGrid = double(evalin(mws,'TSR'));
pitchGrid = double(evalin(mws,'pitch_deg'));

ratedRPM = 12.1;
idx = 0;

fprintf('\n========================================\n');
fprintf(' WIND-PITCH | PHASE 3F\n');
fprintf(' ACTUATOR CAPABILITY PILOT\n');
fprintf('========================================\n');

fprintf('Wind step: 15.00 -> 17.00 m/s at 2 s\n');
fprintf('Simulation horizon: 40 seconds\n');
fprintf('PI gains and generator mode fixed.\n');
fprintf('No controller retuning.\n');

%% 3. RUN SIX SIMULINK SCENARIOS

for it = 1:numel(actuatorTaus)

    for ir = 1:numel(rateLimits)

        idx = idx + 1;

        tau = actuatorTaus(it);
        rate = rateLimits(ir);

        % Create simulation input
        si = Simulink.SimulationInput(mdl);

        % Override model-workspace actuator parameters
        si = si.setVariable( ...
            'tau_act_s',tau,'Workspace',mdl);

        si = si.setVariable( ...
            'pitch_max_rate_deg_s',rate,'Workspace',mdl);

        % Apply identical wind disturbance
        windBlock = [mdl '/Wind_Step_mps'];

        si = si.setBlockParameter( ...
            windBlock,'Before','15');

        si = si.setBlockParameter( ...
            windBlock,'After','17');

        si = si.setBlockParameter( ...
            windBlock,'Time','2');

        % Consistent numerical settings
        si = si.setModelParameter( ...
            'StopTime','40', ...
            'Solver','ode45', ...
            'MaxStep','0.05', ...
            'RelTol','1e-7', ...
            'AbsTol','1e-9');

        % Run simulation
        out = sim(si);

        %% 4. EXTRACT LOGGED SIGNALS

        rpmTS = out.get('WIND_PITCH_rotor_rpm');

        rateTS = out.get( ...
            'WIND_PITCH_pitch_rate_deg_s');

        rawTS = out.get( ...
            'WIND_PITCH_pitch_unlimited_rate_deg_s');

        pitchTS = out.get( ...
            'WIND_PITCH_pitch_actual_deg');

        powerTS = out.get( ...
            'WIND_PITCH_generator_electric_power_W');

        tsrTS = out.get('WIND_PITCH_TSR');

        rpm = double(rpmTS.Data(:));
        rateSignal = double(rateTS.Data(:));
        rawRate = double(rawTS.Data(:));

        pitch = double(pitchTS.Data(:));
        power = double(powerTS.Data(:));
        tsr = double(tsrTS.Data(:));

        tRate = double(rateTS.Time(:));
        tRaw = double(rawTS.Time(:));

        %% 5. NUMERICAL VALIDATION

        assert(all(isfinite( ...
            [rpm;rateSignal;rawRate;pitch;power;tsr])), ...
            'Non-finite model data in scenario %d.',idx);

        assert(abs(rpm(1)-ratedRPM)<1e-4, ...
            'Simulation did not start at rated equilibrium.');

        assert(max(abs(rateSignal))<=rate+1e-4, ...
            'Actual pitch rate exceeds configured limit.');

        assert(all(pitch>=-1e-4 & pitch<=90+1e-4), ...
            'Actual pitch outside physical angle limits.');

        %% 6. CALCULATE ENGINEERING METRICS

        RateLimit_deg_s(idx) = rate;
        Tau_s(idx) = tau;

        PeakRPM(idx) = max(rpm);

        PeakOverspeed_pct(idx) = ...
            100*(PeakRPM(idx)/ratedRPM-1);

        FinalRPM(idx) = rpm(end);

        MaxPitchRate_deg_s(idx) = ...
            max(abs(rateSignal));

        % Total pitch travel from absolute pitch rate
        PitchTravel_deg(idx) = ...
            trapz(tRate,abs(rateSignal));

        % Approximate rate-limited duration
        RateLimitedTime_s(idx) = trapz(tRaw, ...
            double(abs(rawRate)>rate+0.01));

        % Generator electrical-power consistency
        MaxPowerDeviation_kW(idx) = ...
            max(abs(power-5e6))/1e3;

        % Aerodynamic lookup domain check
        WithinAeroTable(idx) = ...
            all(tsr>=min(refGrid)-1e-7 & ...
                tsr<=max(refGrid)+1e-7) && ...
            all(pitch>=min(pitchGrid)-1e-7 & ...
                pitch<=max(pitchGrid)+1e-7);

        %% 7. PRINT SCENARIO RESULT

        fprintf('\nCase %d/%d\n',idx,nCases);

        fprintf('Actuator tau: %.2f s\n',tau);
        fprintf('Pitch rate limit: %.2f deg/s\n',rate);

        fprintf('Peak overspeed: %.4f %%\n', ...
            PeakOverspeed_pct(idx));

        fprintf('Time at rate limit: %.3f s\n', ...
            RateLimitedTime_s(idx));

        fprintf('Aerodynamic table valid: %d\n', ...
            WithinAeroTable(idx));

        if ~WithinAeroTable(idx)

            warning(['Case %d exceeded aerodynamic ' ...
                     'data range.'],idx);

        end

    end

end

%% 8. CREATE COMPARISON TABLE

T = table( ...
    RateLimit_deg_s, ...
    Tau_s, ...
    PeakRPM, ...
    PeakOverspeed_pct, ...
    FinalRPM, ...
    MaxPitchRate_deg_s, ...
    PitchTravel_deg, ...
    RateLimitedTime_s, ...
    MaxPowerDeviation_kW, ...
    WithinAeroTable);

fprintf('\n========================================\n');
fprintf(' PHASE 3F | SIX-SCENARIO RESULTS\n');
fprintf('========================================\n');

disp(T);

%% 9. BASELINE REPRODUCTION CHECK

base = T( ...
    T.RateLimit_deg_s==8 & ...
    abs(T.Tau_s-0.30)<1e-9,:);

assert(height(base)==1, ...
    'Baseline case missing.');

if abs(base.PeakOverspeed_pct-7.2963)>0.03

    warning(['Baseline did not reproduce 7.2963%% ' ...
             'within 0.03 percentage points. ' ...
             'Review the model before comparisons.']);

else

    fprintf('\nBaseline reproduction: CONSISTENT\n');

end

%% 10. SAVE RESULTS

writetable(T,'WIND_PITCH_Phase3F_Pilot.csv');

save('WIND_PITCH_Phase3F_Pilot.mat', ...
    'T','rateLimits','actuatorTaus');

%% 11. CREATE OVERSPEED HEATMAP

M = nan(numel(actuatorTaus),numel(rateLimits));

for k = 1:height(T)

    ir = find( ...
        abs(rateLimits-T.RateLimit_deg_s(k))<1e-8,1);

    it = find( ...
        abs(actuatorTaus-T.Tau_s(k))<1e-8,1);

    M(it,ir) = T.PeakOverspeed_pct(k);

end

figure('Name','WIND-PITCH Phase 3F - Diagnostic Pilot');

imagesc(1:numel(rateLimits), ...
        1:numel(actuatorTaus),M);

set(gca, ...
    'YDir','normal', ...
    'XTick',1:numel(rateLimits), ...
    'XTickLabel',string(rateLimits), ...
    'YTick',1:numel(actuatorTaus), ...
    'YTickLabel',string(actuatorTaus));

xlabel('Pitch rate limit [deg/s]');
ylabel('Actuator time constant [s]');

title('Peak Overspeed [%] - Fixed PI, 15 to 17 m/s');

colorbar;

for it = 1:size(M,1)

    for ir = 1:size(M,2)

        text(ir,it, ...
            sprintf('%.2f%%',M(it,ir)), ...
            'HorizontalAlignment','center', ...
            'FontWeight','bold');

    end

end

%% 12. COMPLETION MESSAGE

fprintf('\n========================================\n');
fprintf(' PHASE 3F | PILOT COMPLETED\n');
fprintf('========================================\n');

fprintf('Saved WIND_PITCH_Phase3F_Pilot.csv\n');
fprintf('Saved WIND_PITCH_Phase3F_Pilot.mat\n');

fprintf(['These results are diagnostic scenarios, ' ...
         'not a validated industrial operating envelope.\n']);
