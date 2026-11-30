
%% WIND-PITCH | PHASE 5A
% ACTUATOR-CAPABILITY ENVELOPE
%
% Research objective:
% Identify the tested actuator-rate and response-time
% combinations that meet provisional rotor-speed targets.
%
% Controllers:
% 1. Fixed PI with anti-windup
% 2. Hybrid gain-scheduled PI with anti-windup
%
% Uses existing nonlinear Simulink plant.
% Does NOT rebuild or permanently modify the model.
%
% Automatically checkpoints progress after each case.
% Re-run this script to continue remaining cases.

clc;
close all;

fprintf('\n========================================\n');
fprintf(' WIND-PITCH | PHASE 5A\n');
fprintf(' ACTUATOR-CAPABILITY ENVELOPE\n');
fprintf('========================================\n');

%% 1. CONFIGURATION

maxRunsPerExecution = 36;

rates = [8 4 2 1 0.5 0.25];
taus = [0.3 0.8 1.5];

windCases = [
    12 12.5
    13 15.5
    15 17
    23 22.5
];

caseNames = [
    "NearRatedRise"
    "TransitionRise"
    "StrongWindRise"
    "HighWindDrop"
];

ratedRPM = 12.1;
stepTime = 2;
stopTime = 60;

% PROVISIONAL RESEARCH TARGETS ONLY
% Not certified turbine protection limits.

req.maxOS_pct = 5;
req.maxUS_pct = 5;
req.maxRMS_rpm = 0.25;
req.maxRecovery_s = 30;

checkpointFile = ...
    'WIND_PITCH_Phase5A_Checkpoint.mat';

%% 2. LOAD VERIFIED RESEARCH DATA

assert(isfile('WIND_PITCH_Phase4B_Results.mat'), ...
    'Phase 4B results missing.');

assert(isfile('WIND_PITCH_Phase4F_Results.mat'), ...
    'Phase 4F results missing.');

assert(isfile('WIND_PITCH_Phase4A_OperatingPoints.mat'), ...
    'Phase 4A results missing.');

D = load('WIND_PITCH_Phase4B_Results.mat');
H = load('WIND_PITCH_Phase4F_Results.mat');
P = load('WIND_PITCH_Phase4A_OperatingPoints.mat');

mdl = char(D.mdl);

assert(isfile([mdl '.slx']), ...
    'Existing Simulink model not found.');

load_system(mdl);

betaGrid = D.betaGrid;

KpHybrid = H.KpHybrid;
KiHybrid = H.KiHybrid;

KpFixed = P.KpFixed;
KiFixed = P.KiFixed;

assert(isequal(size(KpHybrid),size(betaGrid)), ...
    'Kp schedule dimensions incorrect.');

assert(isequal(size(KiHybrid),size(betaGrid)), ...
    'Ki schedule dimensions incorrect.');

fprintf('\nModel: %s\n',mdl);
fprintf('Hybrid schedule loaded.\n');

%% 3. VERIFY MODEL COMPONENTS

actSys = [mdl '/Collective_Pitch_Actuator'];

actInts = find_system(actSys, ...
    'LookUnderMasks','all', ...
    'SearchDepth',1, ...
    'BlockType','Integrator');

assert(numel(actInts)==1, ...
    'Actuator integrator not uniquely identified.');

actState = actInts{1};

windBlock = [mdl '/Wind_Step_mps'];

assert(getSimulinkBlockHandle(windBlock)>0, ...
    'Wind step block missing.');

mws = get_param(mdl,'ModelWorkspace');

tsrGrid = double(evalin(mws,'TSR'));
pitchGrid = double(evalin(mws,'pitch_deg'));

assert(all(isfinite(tsrGrid(:))) && ...
       all(isfinite(pitchGrid(:))), ...
       'Aerodynamic axes contain invalid data.');

%% 4. CREATE FULL TEST MATRIX

nCases = size(windCases,1);
nTau = numel(taus);
nRate = numel(rates);
nControllers = 2;

nTotal = nCases*nTau*nRate*nControllers;

jobs = zeros(nTotal,4);
j = 0;

for c = 1:nCases
    for it = 1:nTau
        for ir = 1:nRate
            for controller = 1:nControllers

                j = j+1;

                jobs(j,:) = [c it ir controller];

            end
        end
    end
end

assert(j==nTotal);

fprintf('Total scheduled simulations: %d\n',nTotal);

%% 5. CHECKPOINT CONFIGURATION

modelInfo = dir([mdl '.slx']);

config = struct();

config.model = mdl;
config.modelBytes = modelInfo.bytes;
config.modelDate = modelInfo.datenum;
config.windCases = windCases;
config.rates = rates;
config.taus = taus;
config.KpHybrid = KpHybrid;
config.KiHybrid = KiHybrid;
config.KpFixed = KpFixed;
config.KiFixed = KiFixed;
config.requirements = req;
config.stopTime = stopTime;

if isfile(checkpointFile)

    old = load(checkpointFile);

    assert(isfield(old,'config') && ...
           isfield(old,'done') && ...
           isfield(old,'records'), ...
           'Existing checkpoint is incompatible.');

    assert(isequaln(config,old.config), ...
        ['Checkpoint configuration changed. ' ...
         'Use a new checkpoint filename for a new study.']);

    done = old.done;
    records = old.records;

    assert(numel(done)==nTotal && ...
           numel(records)==nTotal, ...
           'Checkpoint size mismatch.');

    fprintf('\nResuming saved Phase 5A study.\n');

else

    done = false(nTotal,1);
    records = cell(nTotal,1);

    fprintf('\nStarting new Phase 5A study.\n');

end

fprintf('Already completed: %d / %d\n', ...
    nnz(done),nTotal);

%% 6. EXECUTE NEXT BATCH

newRuns = 0;

for j = 1:nTotal

    if done(j)
        continue;
    end

    if newRuns>=maxRunsPerExecution
        break;
    end

    c = jobs(j,1);
    it = jobs(j,2);
    ir = jobs(j,3);
    controller = jobs(j,4);

    U0 = windCases(c,1);
    U1 = windCases(c,2);

    tau = taus(it);
    rateMax = rates(ir);

    opIndex = find(P.T.Wind_mps==U0,1);

    assert(~isempty(opIndex), ...
        'Initial operating point not found.');

    beta0 = P.T.BetaEq_deg(opIndex);

    if controller==1

        controllerName = "Fixed PI + AW";

        Kp = KpFixed*ones(size(betaGrid));
        Ki = KiFixed*ones(size(betaGrid));

    else

        controllerName = "Hybrid PI + AW";

        Kp = KpHybrid;
        Ki = KiHybrid;

    end

    fprintf('\n----------------------------------------\n');
    fprintf('Simulation %d / %d\n',j,nTotal);

    fprintf('%s | %s\n', ...
        char(caseNames(c)),char(controllerName));

    fprintf('Wind: %.2f -> %.2f m/s\n',U0,U1);
    fprintf('Actuator tau: %.2f s\n',tau);
    fprintf('Rate limit: %.2f deg/s\n',rateMax);

    %% 6A. NONDESTRUCTIVE SIMULATION INPUT

    si = Simulink.SimulationInput(mdl);

    si = si.setVariable( ...
        'WP_KpGrid',Kp,'Workspace',mdl);

    si = si.setVariable( ...
        'WP_KiGrid',Ki,'Workspace',mdl);

    si = si.setVariable( ...
        'beta_eq',beta0,'Workspace',mdl);

    si = si.setVariable( ...
        'tau_act_s',tau,'Workspace',mdl);

    si = si.setVariable( ...
        'Tt_aw_s',1.0,'Workspace',mdl);

    si = si.setVariable( ...
        'pitch_max_rate_deg_s',rateMax, ...
        'Workspace',mdl);

    si = si.setBlockParameter( ...
        actState,'InitialCondition', ...
        num2str(beta0,16));

    si = si.setBlockParameter( ...
        windBlock,'Before',num2str(U0,16));

    si = si.setBlockParameter( ...
        windBlock,'After',num2str(U1,16));

    si = si.setBlockParameter( ...
        windBlock,'Time',num2str(stepTime));

    si = si.setModelParameter( ...
        'StopTime',num2str(stopTime), ...
        'Solver','ode45', ...
        'MaxStep','0.05', ...
        'RelTol','1e-7', ...
        'AbsTol','1e-9');

    try

        %% 6B. RUN NONLINEAR SIMULINK MODEL

        out = sim(si);

        %% 6C. EXTRACT LOGGED SIGNALS

        rpmTS = out.get( ...
            'WIND_PITCH_rotor_rpm');

        pitchTS = out.get( ...
            'WIND_PITCH_pitch_actual_deg');

        rateTS = out.get( ...
            'WIND_PITCH_pitch_rate_deg_s');

        rawTS = out.get( ...
            'WIND_PITCH_pitch_unlimited_rate_deg_s');

        tsrTS = out.get( ...
            'WIND_PITCH_TSR');

        t = double(rpmTS.Time(:));
        rpm = double(rpmTS.Data(:));

        pitch = double(pitchTS.Data(:));

        tr = double(rateTS.Time(:));
        rate = double(rateTS.Data(:));

        tu = double(rawTS.Time(:));
        rawRate = double(rawTS.Data(:));

        lambda = double(tsrTS.Data(:));

        %% 6D. SIGNAL INTEGRITY

        assert(numel(t)==numel(rpm));
        assert(numel(tr)==numel(rate));
        assert(numel(tu)==numel(rawRate));

        assert(numel(t)>2 && ...
               numel(tr)>2 && ...
               numel(tu)>2, ...
               'Insufficient logged samples.');

        assert(all(diff(t)>0) && ...
               all(diff(tr)>0) && ...
               all(diff(tu)>0), ...
               'Non-increasing time vector.');

        assert(all(isfinite( ...
            [rpm;pitch;rate;rawRate;lambda])), ...
            'Nonfinite simulation result.');

        assert(abs(rpm(1)-ratedRPM)<1e-3, ...
            'Initial rated-speed equilibrium mismatch.');

        %% 6E. AERODYNAMIC DOMAIN CHECK

        aeroOK = ...
            all(lambda>=min(tsrGrid)-1e-7) && ...
            all(lambda<=max(tsrGrid)+1e-7) && ...
            all(pitch>=min(pitchGrid)-1e-7) && ...
            all(pitch<=max(pitchGrid)+1e-7);

        %% 6F. ACTUATOR RATE CHECK

        maxActualRate = max(abs(rate));

        rateOK = maxActualRate<=rateMax+1e-4;

        % Confirmed pre-limiter demand beyond the limit.
        % Small saturation events can still be missed by
        % solver sampling; this is a diagnostic estimate.

        satIndicator = ...
            double(abs(rawRate)>rateMax+1e-6);

        satTime = trapz(tu,satIndicator);

        %% 6G. SPEED RESPONSE METRICS

        peakRPM = max(rpm);
        minRPM = min(rpm);

        peakOS = max(0, ...
            100*(peakRPM-ratedRPM)/ratedRPM);

        peakUS = max(0, ...
            100*(ratedRPM-minRPM)/ratedRPM);

        post = t>=stepTime;

        assert(nnz(post)>=2, ...
            'Insufficient post-disturbance samples.');

        tp = t(post);
        rp = rpm(post);

        rmsError = sqrt( ...
            trapz(tp,(rp-ratedRPM).^2) / ...
            (tp(end)-tp(1)));

        finalError = rpm(end)-ratedRPM;

        %% 6H. RECOVERY INTO +/-1% SPEED BAND

        toleranceRPM = 0.01*ratedRPM;

        outside = find(t>=stepTime & ...
            abs(rpm-ratedRPM)>toleranceRPM);

        if isempty(outside)

            recovery = 0;

        elseif outside(end)<numel(t)

            recovery = t(outside(end)+1)-stepTime;

        else

            recovery = NaN;

        end

        %% 6I. PITCH TRAVEL

        pitchTravel = trapz(tr,abs(rate));

        %% 6J. PROVISIONAL RESEARCH SCREEN

        screenPass = ...
            aeroOK && ...
            rateOK && ...
            peakOS<=req.maxOS_pct && ...
            peakUS<=req.maxUS_pct && ...
            rmsError<=req.maxRMS_rpm && ...
            isfinite(recovery) && ...
            recovery<=req.maxRecovery_s;

        %% 6K. BASELINE REGRESSION CHECKS

        if abs(tau-0.3)<1e-9 && ...
           abs(rateMax-8)<1e-9

            referenceOS = NaN;

            if c==1 && controller==1
                referenceOS = 3.8490;
            elseif c==1 && controller==2
                referenceOS = 1.8576;
            elseif c==2 && controller==1
                referenceOS = 11.287;
            elseif c==2 && controller==2
                referenceOS = 10.336;
            end

            if isfinite(referenceOS)

                assert( ...
                    abs(peakOS-referenceOS)<0.03, ...
                    'Previous-phase baseline mismatch.');

            end

        end

        %% 6L. STORE EVIDENCE

        rec = struct();

        rec.Scenario = caseNames(c);
        rec.WindInitial_mps = U0;
        rec.WindFinal_mps = U1;

        rec.Controller = controllerName;
        rec.ControllerID = controller;

        rec.Tau_s = tau;
        rec.RateLimit_deg_s = rateMax;

        rec.PeakRPM = peakRPM;
        rec.MinimumRPM = minRPM;

        rec.PeakOS_pct = peakOS;
        rec.PeakUS_pct = peakUS;

        rec.RMSError_rpm = rmsError;
        rec.FinalSpeedError_rpm = finalError;

        rec.Recovery1pct_s = recovery;

        rec.MaxActualRate_deg_s = maxActualRate;
        rec.PitchTravel_deg = pitchTravel;
        rec.LimitedTime_s = satTime;

        rec.AeroDomainOK = aeroOK;
        rec.RateLimitOK = rateOK;
        rec.ProvisionalScreenPass = screenPass;

        records{j} = rec;
        done(j) = true;
        newRuns = newRuns+1;

        % Save after every successful simulation.
        save(checkpointFile, ...
            'records','done','config');

        fprintf('Peak overspeed: %.4f %%\n',peakOS);
        fprintf('Peak underspeed: %.4f %%\n',peakUS);
        fprintf('RMS speed error: %.5f rpm\n',rmsError);
        fprintf('Estimated rate-limited time: %.3f s\n', ...
            satTime);

        if screenPass
            fprintf('Provisional screen: PASS\n');
        else
            fprintf('Provisional screen: NOT MET\n');
        end

    catch ME

        save(checkpointFile, ...
            'records','done','config');

        fprintf(2, ...
            '\nPhase 5A stopped at simulation %d.\n',j);

        fprintf(2, ...
            'Completed results remain checkpointed.\n');

        rethrow(ME);

    end

end

%% 7. ASSEMBLE COMPLETED RESULTS

fprintf('\n========================================\n');
fprintf(' PHASE 5A | BATCH SUMMARY\n');
fprintf('========================================\n');

fprintf('Completed: %d / %d simulations\n', ...
    nnz(done),nTotal);

if ~any(done)

    error('No completed simulations available.');

end

completedRecords = vertcat(records{done});
T = struct2table(completedRecords);

T = sortrows(T, ...
    {'Scenario','Tau_s','RateLimit_deg_s','ControllerID'});

disp(T(:,{ ...
    'Scenario', ...
    'Controller', ...
    'Tau_s', ...
    'RateLimit_deg_s', ...
    'PeakOS_pct', ...
    'PeakUS_pct', ...
    'RMSError_rpm', ...
    'Recovery1pct_s', ...
    'LimitedTime_s', ...
    'ProvisionalScreenPass'}));

writetable(T, ...
    'WIND_PITCH_Phase5A_Results.csv');

save('WIND_PITCH_Phase5A_Results.mat', ...
    'T','config','done');

%% 8. MINIMUM PASSING TESTED RATE

fprintf('\n--- MINIMUM PASSING TESTED RATE ---\n');

for c = 1:nCases

    fprintf('\nScenario: %s\n',caseNames(c));

    for it = 1:nTau

        for controller = 1:nControllers

            mask = ...
                T.Scenario==caseNames(c) & ...
                abs(T.Tau_s-taus(it))<1e-9 & ...
                T.ControllerID==controller;

            subset = T(mask,:);

            if height(subset)<nRate

                fprintf( ...
                    'Tau %.2f | Controller %d | INCOMPLETE\n', ...
                    taus(it),controller);

                continue;

            end

            passed = subset.ProvisionalScreenPass;

            if any(passed)

                minRate = min( ...
                    subset.RateLimit_deg_s(passed));

                fprintf( ...
                    'Tau %.2f | Controller %d | %.2f deg/s\n', ...
                    taus(it),controller,minRate);

            else

                fprintf( ...
                    'Tau %.2f | Controller %d | NO PASS\n', ...
                    taus(it),controller);

            end

        end

    end

end

%% 9. PLOT COMPLETE ENVELOPES

if all(done)

    for controller = 1:nControllers

        figure('Name',sprintf( ...
            'Phase 5A - Controller %d Envelope', ...
            controller));

        for c = 1:nCases

            Z = nan(nTau,nRate);

            for it = 1:nTau
                for ir = 1:nRate

                    mask = ...
                        T.Scenario==caseNames(c) & ...
                        T.ControllerID==controller & ...
                        abs(T.Tau_s-taus(it))<1e-9 & ...
                        abs(T.RateLimit_deg_s- ...
                            rates(ir))<1e-9;

                    assert(nnz(mask)==1, ...
                        'Missing or duplicate envelope case.');

                    Z(it,ir) = max( ...
                        T.PeakOS_pct(mask), ...
                        T.PeakUS_pct(mask));

                end
            end

            subplot(2,2,c);

            imagesc(1:nRate,1:nTau,Z);
            set(gca,'YDir','normal');

            xticks(1:nRate);
            xticklabels(string(rates));

            yticks(1:nTau);
            yticklabels(string(taus));

            xlabel('Pitch-rate limit [deg/s]');
            ylabel('Actuator time constant [s]');

            title(caseNames(c), ...
                'Interpreter','none');

            colorbar;

            for it = 1:nTau
                for ir = 1:nRate

                    text(ir,it, ...
                        sprintf('%.1f',Z(it,ir)), ...
                        'HorizontalAlignment','center', ...
                        'Color','k', ...
                        'FontWeight','bold');

                end
            end

        end

    end

    fprintf('\nFULL PHASE 5A MATRIX COMPLETED.\n');

else

    fprintf('\nBATCH COMPLETED AND SAVED.\n');
    fprintf('Run this SAME script again to resume.\n');

end

fprintf('\nResults CSV and MAT files saved.\n');
fprintf('Provisional targets are NOT safety certification.\n');
