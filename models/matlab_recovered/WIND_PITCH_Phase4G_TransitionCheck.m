
%% WIND-PITCH | PHASE 4G
% Hybrid PI gain-schedule transition verification
% Existing Simulink model, no rebuilding

clc;
close all;

%% 1. LOAD CONTROLLER DATA

D = load('WIND_PITCH_Phase4B_Results.mat');
H = load('WIND_PITCH_Phase4F_Results.mat');
P = load('WIND_PITCH_Phase4A_OperatingPoints.mat');

mdl = char(D.mdl);

assert(isfile([mdl '.slx']), ...
    'Phase 4B Simulink model missing.');

load_system(mdl);

betaGrid = D.betaGrid;
kpHybrid = H.KpHybrid;
kiHybrid = H.KiHybrid;

betaBoundary = P.T.BetaEq_deg( ...
    P.T.Wind_mps == 15);

%% 2. TEST MATRIX

windCases = [13 15.5; 15 14];
rateCases = [8 0.5];

n = 8;

Controller = strings(n,1);
InitialWind_mps = zeros(n,1);
FinalWind_mps = zeros(n,1);
RateLimit_deg_s = zeros(n,1);

PeakOS_pct = zeros(n,1);
PeakUS_pct = zeros(n,1);
RMSError_rpm = zeros(n,1);
FinalSpeedError_rpm = zeros(n,1);
Recovery1pct_s = nan(n,1);

MaxRate_deg_s = zeros(n,1);
Travel_deg = zeros(n,1);
LimitedTime_s = zeros(n,1);

EnteredOtherGainRegion = false(n,1);
AeroDomainOK = false(n,1);

S = cell(n,1);

%% 3. FIND EXISTING ACTUATOR STATE

actInts = find_system( ...
    [mdl '/Collective_Pitch_Actuator'], ...
    'LookUnderMasks','all', ...
    'SearchDepth',1, ...
    'BlockType','Integrator');

assert(numel(actInts)==1, ...
    'Actuator state integrator not identified.');

actState = actInts{1};

wb = [mdl '/Wind_Step_mps'];

mws = get_param(mdl,'ModelWorkspace');

tsrGrid = double(evalin(mws,'TSR'));
pitchGrid = double(evalin(mws,'pitch_deg'));

%% 4. EXECUTE EIGHT SIMULATIONS

k = 0;

for c = 1:size(windCases,1)

    U0 = windCases(c,1);
    U1 = windCases(c,2);

    idx = find(P.T.Wind_mps==U0,1);
    assert(~isempty(idx), ...
        'Initial equilibrium missing.');

    beta0 = P.T.BetaEq_deg(idx);

    for r = 1:numel(rateCases)

        rateMax = rateCases(r);

        for controllerMode = 1:2

            k = k+1;

            si = Simulink.SimulationInput(mdl);

            if controllerMode == 1

                Controller(k) = "Fixed PI + AW";

                kp = P.KpFixed * ...
                    ones(size(betaGrid));

                ki = P.KiFixed * ...
                    ones(size(betaGrid));

            else

                Controller(k) = "Hybrid PI + AW";

                kp = kpHybrid;
                ki = kiHybrid;

            end

            si = si.setVariable( ...
                'WP_KpGrid',kp,'Workspace',mdl);

            si = si.setVariable( ...
                'WP_KiGrid',ki,'Workspace',mdl);

            si = si.setVariable( ...
                'beta_eq',beta0,'Workspace',mdl);

            si = si.setVariable( ...
                'tau_act_s',0.30,'Workspace',mdl);

            si = si.setVariable( ...
                'Tt_aw_s',1.0,'Workspace',mdl);

            si = si.setVariable( ...
                'pitch_max_rate_deg_s',rateMax, ...
                'Workspace',mdl);

            si = si.setBlockParameter( ...
                actState,'InitialCondition', ...
                num2str(beta0,16));

            si = si.setBlockParameter( ...
                wb,'Before',num2str(U0));

            si = si.setBlockParameter( ...
                wb,'After',num2str(U1));

            si = si.setBlockParameter( ...
                wb,'Time','2');

            si = si.setModelParameter( ...
                'StopTime','60', ...
                'Solver','ode45', ...
                'MaxStep','0.05', ...
                'RelTol','1e-7', ...
                'AbsTol','1e-9');

            out = sim(si);

            %% Extract signals

            rpmTS = out.get( ...
                'WIND_PITCH_rotor_rpm');

            betaTS = out.get( ...
                'WIND_PITCH_pitch_actual_deg');

            rateTS = out.get( ...
                'WIND_PITCH_pitch_rate_deg_s');

            rawTS = out.get( ...
                'WIND_PITCH_pitch_unlimited_rate_deg_s');

            kpTS = out.get( ...
                'WIND_PITCH_Kp_scheduled');

            tsrTS = out.get( ...
                'WIND_PITCH_TSR');

            t = double(rpmTS.Time(:));
            rpm = double(rpmTS.Data(:));

            beta = double(betaTS.Data(:));

            tr = double(rateTS.Time(:));
            rate = double(rateTS.Data(:));

            tu = double(rawTS.Time(:));
            raw = double(rawTS.Data(:));

            lambda = double(tsrTS.Data(:));

            %% Numerical checks

            assert(all(isfinite( ...
                [rpm;beta;rate;raw;lambda])), ...
                'Nonfinite simulation output.');

            assert(abs(rpm(1)-12.1)<1e-3, ...
                'Initial speed equilibrium failed.');

            assert(max(abs(rate))<=rateMax+1e-4, ...
                'Pitch rate limit exceeded.');

            %% Performance calculations

            InitialWind_mps(k) = U0;
            FinalWind_mps(k) = U1;
            RateLimit_deg_s(k) = rateMax;

            PeakOS_pct(k) = ...
                max(0,100*(max(rpm)/12.1-1));

            PeakUS_pct(k) = ...
                max(0,100*(1-min(rpm)/12.1));

            post = t>=2;

            RMSError_rpm(k) = sqrt( ...
                trapz(t(post), ...
                (rpm(post)-12.1).^2) / ...
                (t(end)-2));

            FinalSpeedError_rpm(k) = ...
                rpm(end)-12.1;

            MaxRate_deg_s(k) = max(abs(rate));

            Travel_deg(k) = trapz(tr,abs(rate));

            LimitedTime_s(k) = trapz(tu, ...
                double(abs(raw)>rateMax+0.01));

            outside = find(t>=2 & ...
                abs(rpm-12.1)>0.121);

            if isempty(outside)

                Recovery1pct_s(k) = 0;

            elseif outside(end)<numel(t)

                Recovery1pct_s(k) = ...
                    t(outside(end)+1)-2;

            end

            %% Scheduling-boundary check

            if U1 > U0

                EnteredOtherGainRegion(k) = ...
                    min(beta)<betaBoundary-1e-3 && ...
                    max(beta)>betaBoundary+1e-3;

            else

                EnteredOtherGainRegion(k) = ...
                    min(beta)<betaBoundary-1e-3;

            end

            %% Aerodynamic-domain check

            AeroDomainOK(k) = ...
                all(lambda>=min(tsrGrid)-1e-7 & ...
                    lambda<=max(tsrGrid)+1e-7) && ...
                all(beta>=min(pitchGrid)-1e-7 & ...
                    beta<=max(pitchGrid)+1e-7);

            S{k}.rpm = rpmTS;
            S{k}.pitch = betaTS;
            S{k}.kp = kpTS;

            fprintf( ...
                '%s | %.1f -> %.1f m/s | rate %.1f | OS %.3f%% | US %.3f%%\n', ...
                char(Controller(k)),U0,U1,rateMax, ...
                PeakOS_pct(k),PeakUS_pct(k));

        end

    end

end

%% 5. RESULT TABLE

T = table(Controller,InitialWind_mps, ...
    FinalWind_mps,RateLimit_deg_s, ...
    PeakOS_pct,PeakUS_pct,RMSError_rpm, ...
    FinalSpeedError_rpm,Recovery1pct_s, ...
    MaxRate_deg_s,Travel_deg,LimitedTime_s, ...
    EnteredOtherGainRegion,AeroDomainOK);

fprintf('\n=== WIND-PITCH PHASE 4G RESULTS ===\n');
disp(T);

%% 6. SPEED RESPONSE COMPARISON

figure('Name','WIND-PITCH Phase 4G - Speed');

for c = 1:2

    for r = 1:2

        idx1 = ((c-1)*2+(r-1))*2+1;
        idx2 = idx1+1;

        subplot(2,2,(c-1)*2+r);
        hold on;

        plot(S{idx1}.rpm.Time, ...
            S{idx1}.rpm.Data,'LineWidth',1.4);

        plot(S{idx2}.rpm.Time, ...
            S{idx2}.rpm.Data,'LineWidth',1.4);

        yline(12.1,'--','Rated');

        title(sprintf( ...
            '%.1f to %.1f m/s | %.1f deg/s', ...
            windCases(c,1),windCases(c,2), ...
            rateCases(r)));

        xlabel('Time [s]');
        ylabel('Rotor speed [rpm]');
        legend('Fixed PI','Hybrid PI');
        grid on;

    end

end

%% 7. PITCH AND GAIN TRANSITION PLOTS

figure('Name','WIND-PITCH Phase 4G - Transition');

for c = 1:2

    % Hybrid controller, nominal 8 deg/s case
    k = (c-1)*4+2;

    subplot(2,2,2*c-1);
    plot(S{k}.pitch.Time, ...
        S{k}.pitch.Data,'LineWidth',1.5);

    hold on;
    yline(betaBoundary,'--','Schedule boundary');

    ylabel('Actual pitch [deg]');
    xlabel('Time [s]');
    title('Pitch scheduling variable');
    grid on;

    subplot(2,2,2*c);
    plot(S{k}.kp.Time, ...
        S{k}.kp.Data,'LineWidth',1.5);

    hold on;
    yline(P.KpFixed,'--','Fixed Kp');

    ylabel('Kp [deg/(rad/s)]');
    xlabel('Time [s]');
    title('Proportional gain transition');
    grid on;

end

%% 8. SAVE

writetable(T,'WIND_PITCH_Phase4G_Results.csv');

save('WIND_PITCH_Phase4G_Results.mat', ...
    'T','S','windCases','rateCases', ...
    'betaBoundary');

fprintf('\nPHASE 4G COMPLETED\n');
fprintf('Scheduling transition requires engineering review.\n');
