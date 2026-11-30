
%% WIND-PITCH | PHASE 5C-2
% TARGETED ACTUATOR SENSITIVITY
%
% Rev B vs Rev C
% Fixed PI + anti-windup
% Wind: 15 -> 17 m/s
% Rate limits: 8, 1, 0.5, 0.25 deg/s
%
% Eight simulations. No plots.
% No changes to saved Simulink models.

clc;

fprintf('\n========================================\n');
fprintf(' WIND-PITCH | PHASE 5C-2\n');
fprintf(' ACTUATOR SENSITIVITY COMPARISON\n');
fprintf('========================================\n');

%% 1. LOAD VERIFIED INPUT DATA

models = {
    'WIND_PITCH_Phase4B_GainScheduledPI_Auto_01'
    'WIND_PITCH_ResearchPlant_RevC_Generator_02'
};

D = load('WIND_PITCH_Phase4B_Results.mat');
P = load('WIND_PITCH_Phase4A_OperatingPoints.mat');

betaGrid = D.betaGrid;

kp = P.KpFixed*ones(size(betaGrid));
ki = P.KiFixed*ones(size(betaGrid));

ix = find(abs(P.T.Wind_mps-15)<1e-9);

assert(numel(ix)==1, ...
    '15 m/s operating point missing.');

beta15 = P.T.BetaEq_deg(ix);

rateLimits = [8 1 0.5 0.25];

n = 2*numel(rateLimits);

%% 2. RESULTS STORAGE

Model = strings(n,1);
RateLimit_deg_s = zeros(n,1);
PeakOS_pct = zeros(n,1);
RMSError_rpm = zeros(n,1);
MaxPitchRate_deg_s = zeros(n,1);
NearRateLimit_s = zeros(n,1);
MaxTorqueSlew_Nms = zeros(n,1);
PowerDeviation_kW = zeros(n,1);
ChecksPassed = false(n,1);

row = 0;

%% 3. SIMULATE

for j = 1:numel(rateLimits)

    rateLimit = rateLimits(j);

    for m = 1:2

        row = row+1;

        mdl = models{m};

        assert(isfile([mdl '.slx']), ...
            'Missing Simulink model.');

        load_system(mdl);

        fprintf('\nCASE %d/%d\n',row,n);
        fprintf('Model: %s\n',mdl);
        fprintf('Pitch rate limit: %.3f deg/s\n', ...
            rateLimit);

        %% Identify actuator initial state

        actInts = find_system( ...
            [mdl '/Collective_Pitch_Actuator'], ...
            'SearchDepth',1, ...
            'BlockType','Integrator');

        assert(numel(actInts)==1, ...
            'Actuator integrator not identified.');

        %% Create isolated simulation settings

        si = Simulink.SimulationInput(mdl);

        vars = { ...
            'WP_KpGrid',kp; ...
            'WP_KiGrid',ki; ...
            'beta_eq',beta15; ...
            'tau_act_s',0.3; ...
            'pitch_max_rate_deg_s',rateLimit; ...
            'Tt_aw_s',1.0; ...
            'generator_mode',1; ...
            'tau_meas_s',0.2};

        for v = 1:size(vars,1)

            si = setVariable(si, ...
                vars{v,1},vars{v,2}, ...
                'Workspace',mdl);

        end

        si = setBlockParameter(si, ...
            actInts{1},'InitialCondition', ...
            num2str(beta15,16));

        %% Wind input

        wb = [mdl '/Wind_Step_mps'];

        si = setBlockParameter(si,wb,'Before','15');
        si = setBlockParameter(si,wb,'After','17');
        si = setBlockParameter(si,wb,'Time','2');

        %% Numerical configuration

        si = setModelParameter(si, ...
            'StopTime','60', ...
            'Solver','ode45', ...
            'MaxStep','0.05', ...
            'RelTol','1e-7', ...
            'AbsTol','1e-9');

        %% Execute

        out = sim(si);

        %% Retrieve signals

        speedTS = out.get('WIND_PITCH_rotor_rpm');

        pitchRateTS = out.get( ...
            'WIND_PITCH_pitch_rate_deg_s');

        torqueTS = out.get( ...
            'WIND_PITCH_gen_torque_HSS_Nm');

        powerTS = out.get( ...
            'WIND_PITCH_generator_electric_power_W');

        [t,is] = unique( ...
            double(speedTS.Time(:)),'stable');

        rpmAll = double(speedTS.Data(:));
        rpm = rpmAll(is);

        [tr,ir] = unique( ...
            double(pitchRateTS.Time(:)),'stable');

        rateAll = double(pitchRateTS.Data(:));
        r = rateAll(ir);

        [tt,it] = unique( ...
            double(torqueTS.Time(:)),'stable');

        torqueAll = double(torqueTS.Data(:));
        Tg = torqueAll(it);

        Pe = double(powerTS.Data(:));

        assert(numel(t)>10 && numel(tr)>10 && ...
            numel(tt)>10);

        assert(all(diff(t)>0) && ...
               all(diff(tr)>0) && ...
               all(diff(tt)>0));

        assert(all(isfinite(rpm)) && ...
               all(isfinite(r)) && ...
               all(isfinite(Tg)) && ...
               all(isfinite(Pe)));

        %% Compute engineering metrics

        if m==1
            Model(row) = "Rev B";
        else
            Model(row) = "Rev C";
        end

        RateLimit_deg_s(row) = rateLimit;

        PeakOS_pct(row) = ...
            100*max(0,max(rpm)/12.1-1);

        post = t>=2;

        RMSError_rpm(row) = sqrt( ...
            trapz(t(post), ...
            (rpm(post)-12.1).^2)/ ...
            (t(find(post,1,'last'))- ...
             t(find(post,1,'first'))));

        MaxPitchRate_deg_s(row) = max(abs(r));

        % Approximate time spent close to the
        % rate limit, using logged sample intervals.
        nearLimit = abs(r)>=0.98*rateLimit;

        NearRateLimit_s(row) = sum( ...
            diff(tr).*double(nearLimit(1:end-1)));

        dtt = diff(tt);

        valid = dtt>1e-8;

        assert(any(valid));

        dT = diff(Tg);

        MaxTorqueSlew_Nms(row) = ...
            max(abs(dT(valid)./dtt(valid)));

        PowerDeviation_kW(row) = ...
            max(abs(Pe-5e6))/1000;

        %% Configuration-specific checks

        initialOK = abs(rpm(1)-12.1)<0.001;

        rateOK = ...
            MaxPitchRate_deg_s(row)<=rateLimit+0.001;

        torqueCapOK = ...
            max(Tg)<=47402.91+1 && min(Tg)>=-1;

        ChecksPassed(row) = ...
            initialOK && rateOK && torqueCapOK;

        fprintf('Peak overspeed: %.4f %%\n', ...
            PeakOS_pct(row));

        fprintf('RMS speed error: %.4f rpm\n', ...
            RMSError_rpm(row));

        fprintf('Actual maximum pitch rate: %.4f deg/s\n', ...
            MaxPitchRate_deg_s(row));

        fprintf('Near-rate-limit time: %.3f s\n', ...
            NearRateLimit_s(row));

        fprintf('Max generator torque slew: %.1f Nm/s\n', ...
            MaxTorqueSlew_Nms(row));

        fprintf('Power deviation: %.3f kW\n', ...
            PowerDeviation_kW(row));

        fprintf('Basic checks passed: %d\n', ...
            ChecksPassed(row));

    end
end

%% 4. COMPLETE TABLE

Results = table( ...
    Model,RateLimit_deg_s, ...
    PeakOS_pct,RMSError_rpm, ...
    MaxPitchRate_deg_s,NearRateLimit_s, ...
    MaxTorqueSlew_Nms,PowerDeviation_kW, ...
    ChecksPassed);

fprintf('\n========================================\n');
fprintf(' PHASE 5C-2 RESULTS\n');
fprintf('========================================\n');

disp(Results);

%% 5. PAIRWISE COMPARISON

RateLimit = rateLimits(:);

OriginalOS = PeakOS_pct(1:2:end);
RevCOS = PeakOS_pct(2:2:end);

DeltaOS_pp = RevCOS-OriginalOS;

OriginalRMS = RMSError_rpm(1:2:end);
RevCRMS = RMSError_rpm(2:2:end);

DeltaRMS_rpm = RevCRMS-OriginalRMS;

Comparison = table( ...
    RateLimit,OriginalOS,RevCOS, ...
    DeltaOS_pp,OriginalRMS,RevCRMS, ...
    DeltaRMS_rpm);

fprintf('\n--- REV C MINUS ORIGINAL ---\n');

disp(Comparison);

%% 6. BASELINE REPRODUCTION

baselineError = ...
    abs(OriginalOS(1)-7.29634);

baselineOK = baselineError<0.03;

fprintf('\n--- REGRESSION CHECK ---\n');

fprintf('Original 8 deg/s overspeed: %.5f %%\n', ...
    OriginalOS(1));

fprintf('Expected: 7.29634 %%\n');

fprintf('Baseline reproduced: %d\n',baselineOK);

%% 7. ASSESS SENSITIVITY

fprintf('\n--- MODEL-FIDELITY SENSITIVITY ---\n');

fprintf('Largest absolute overspeed change: %.4f pp\n', ...
    max(abs(DeltaOS_pp)));

fprintf('Largest absolute RMS change: %.5f rpm\n', ...
    max(abs(DeltaRMS_rpm)));

fprintf(['Near-limit time is a sample-based ' ...
    'diagnostic, not an internal saturation flag.\n']);

%% 8. SAVE EVIDENCE

writetable(Results, ...
    'WIND_PITCH_Phase5C2_Results.csv');

writetable(Comparison, ...
    'WIND_PITCH_Phase5C2_Comparison.csv');

save('WIND_PITCH_Phase5C2_Results.mat', ...
    'Results','Comparison', ...
    'baselineOK','ChecksPassed');

fprintf('\n========================================\n');

if all(ChecksPassed) && baselineOK

    fprintf('PHASE 5C-2 NUMERICAL CHECKS: PASSED\n');

else

    fprintf('PHASE 5C-2: REVIEW REQUIRED\n');

end

fprintf('========================================\n');

fprintf('Original models unchanged.\n');
fprintf('Eight simulations completed.\n');
