
%% WIND-PITCH | PHASE 5B-3E
% STRONG TRANSIENT VERIFICATION
%
% Compare original Phase 4B and Rev C generator models.
% 15 -> 17 m/s and 15 -> 14 m/s.
%
% Identical pitch-controller and actuator settings.
% No model modifications. No figures.

clc;

fprintf('\n========================================\n');
fprintf(' WIND-PITCH | PHASE 5B-3E\n');
fprintf(' STRONG TRANSIENT VERIFICATION\n');
fprintf('========================================\n');

%% 1. CONFIGURATION

base = 'WIND_PITCH_Phase4B_GainScheduledPI_Auto_01';
rev = 'WIND_PITCH_ResearchPlant_RevC_Generator_02';

models = {base,rev};

for j = 1:2
    assert(isfile([models{j} '.slx']), ...
        'Required Simulink model missing.');
    load_system(models{j});
end

op = load('WIND_PITCH_Phase4A_OperatingPoints.mat');

idx = find(abs(op.T.Wind_mps-15)<1e-8);

assert(numel(idx)==1, ...
    '15 m/s operating point missing.');

beta15 = op.T.BetaEq_deg(idx);

% Wind cases
windFinal = [17 14];
caseName = ["StrongRise";"WindDrop"];

% Fixed hardware and control assumptions
tauAct = 0.3;
pitchRate = 8;
TtAW = 1.0;

ratedRPM = 12.1;
ratedPower = 5e6;

torqueCap = 47402.91;
torqueRateCap = 15000;

N = 97;
eta = 0.944;

duration = 60;

%% 2. ALLOCATE RESULTS

Model = strings(4,1);
Scenario = strings(4,1);

PeakOS_pct = zeros(4,1);
PeakUS_pct = zeros(4,1);
FinalRPM = zeros(4,1);
PreStepDriftRPM = zeros(4,1);

MaxTorque_Nm = zeros(4,1);
MinTorque_Nm = zeros(4,1);
MaxAbsTorqueRate_Nms = zeros(4,1);

MaxPowerDeviation_kW = zeros(4,1);
MaxPowerResidual_W = zeros(4,1);

TorqueCapReached = false(4,1);
TorqueRateReached = false(4,1);

row = 0;

%% 3. RUN SIMULATIONS

for c = 1:2

    for m = 1:2

        row = row+1;

        mdl = models{m};

        fprintf('\n-----------------------------------\n');
        fprintf('Case %d/4: %s\n',row,mdl);
        fprintf('Wind: 15 -> %.1f m/s\n',windFinal(c));

        in = Simulink.SimulationInput(mdl);

        in = setModelParameter(in, ...
            'StopTime',num2str(duration), ...
            'Solver','ode45', ...
            'MaxStep','0.05', ...
            'RelTol','1e-7');

        windBlock = [mdl '/Wind_Step_mps'];

        assert(getSimulinkBlockHandle(windBlock)>0);


        % Configure wind disturbance
        in = setBlockParameter(in, ...
            windBlock,'Time','2');

        in = setBlockParameter(in, ...
            windBlock,'Before','15');

        in = setBlockParameter(in, ...
            windBlock,'After',num2str(windFinal(c),16));


        % Use identical operating point and actuator
        % settings for both model configurations.

        vars = { ...
            'beta_eq', beta15; ...
            'generator_mode', 1; ...
            'tau_act_s', tauAct; ...
            'pitch_max_rate_deg_s', pitchRate; ...
            'Tt_aw_s', TtAW};

        for v = 1:size(vars,1)

            in = setVariable(in, ...
                vars{v,1},vars{v,2}, ...
                'Workspace',mdl);

        end

        result = sim(in);

        %% 4. EXTRACT LOGGED SIGNALS

        speed = result.get('WIND_PITCH_rotor_rpm');

        torque = result.get( ...
            'WIND_PITCH_gen_torque_HSS_Nm');

        power = result.get( ...
            'WIND_PITCH_generator_electric_power_W');

        assert(isa(speed,'timeseries'));
        assert(isa(torque,'timeseries'));
        assert(isa(power,'timeseries'));

        [ts,ids] = unique(double(speed.Time(:)), ...
            'stable');

        rpmAll = double(speed.Data(:));
        rpm = rpmAll(ids);

        [tt,idt] = unique(double(torque.Time(:)), ...
            'stable');

        torqueAll = double(torque.Data(:));
        Tg = torqueAll(idt);

        [tp,idp] = unique(double(power.Time(:)), ...
            'stable');

        powerAll = double(power.Data(:));
        Pe = powerAll(idp);

        assert(numel(ts)>10 && numel(tt)>10 ...
            && numel(tp)>10);

        assert(all(isfinite(rpm)) && ...
            all(isfinite(Tg)) && ...
            all(isfinite(Pe)));

        %% 5. ROTOR-SPEED METRICS

        pre = ts>=0.5 & ts<1.9;

        assert(any(pre));

        PreStepDriftRPM(row) = ...
            max(abs(rpm(pre)-ratedRPM));

        PeakOS_pct(row) = ...
            100*max(0,max(rpm)-ratedRPM)/ratedRPM;

        PeakUS_pct(row) = ...
            100*max(0,ratedRPM-min(rpm))/ratedRPM;

        FinalRPM(row) = rpm(end);

        %% 6. TORQUE AND SLEW METRICS

        MaxTorque_Nm(row) = max(Tg);
        MinTorque_Nm(row) = min(Tg);

        dt = diff(tt);

        valid = dt>1e-6;

        assert(any(valid));

        rate = diff(Tg);
        rate = rate(valid)./dt(valid);

        MaxAbsTorqueRate_Nms(row) = ...
            max(abs(rate));

        % These flags indicate when output is
        % sufficiently near the configured limits.
        % They are not definitive internal-state
        % saturation diagnostics.

        TorqueCapReached(row) = ...
            MaxTorque_Nm(row)>=torqueCap-1;

        TorqueRateReached(row) = ...
            MaxAbsTorqueRate_Nms(row)>= ...
            0.98*torqueRateCap;

        %% 7. ELECTRICAL POWER AUDIT

        MaxPowerDeviation_kW(row) = ...
            max(abs(Pe-ratedPower))/1000;

        torqueAtPower = interp1( ...
            tt,Tg,tp,'linear','extrap');

        rpmAtPower = interp1( ...
            ts,rpm,tp,'linear','extrap');

        omegaGenerator = ...
            rpmAtPower*(2*pi/60)*N;

        calculatedPower = ...
            eta*torqueAtPower.*omegaGenerator;

        MaxPowerResidual_W(row) = ...
            max(abs(Pe-calculatedPower));

        Model(row) = string(mdl);
        Scenario(row) = caseName(c);

        %% 8. PRINT RESULTS

        fprintf('Peak overspeed: %.4f %%\n', ...
            PeakOS_pct(row));

        fprintf('Peak underspeed: %.4f %%\n', ...
            PeakUS_pct(row));

        fprintf('Final rotor speed: %.6f rpm\n', ...
            FinalRPM(row));

        fprintf('Maximum generator torque: %.2f Nm\n', ...
            MaxTorque_Nm(row));

        fprintf('Minimum generator torque: %.2f Nm\n', ...
            MinTorque_Nm(row));

        fprintf('Maximum torque slew: %.2f Nm/s\n', ...
            MaxAbsTorqueRate_Nms(row));

        fprintf('Maximum electrical power deviation: %.3f kW\n', ...
            MaxPowerDeviation_kW(row));

        fprintf('Electrical power residual: %.6f W\n', ...
            MaxPowerResidual_W(row));

    end

end

%% 9. COMPARISON TABLE

Results = table( ...
    Model,Scenario, ...
    PeakOS_pct,PeakUS_pct, ...
    FinalRPM,PreStepDriftRPM, ...
    MaxTorque_Nm,MinTorque_Nm, ...
    MaxAbsTorqueRate_Nms, ...
    MaxPowerDeviation_kW, ...
    MaxPowerResidual_W, ...
    TorqueCapReached,TorqueRateReached);

fprintf('\n========================================\n');
fprintf(' PHASE 5B-3E | RESULTS\n');
fprintf('========================================\n');

disp(Results);

%% 10. REV C LIMIT VERIFICATION

revRows = [2 4];

torqueOK = ...
    all(MaxTorque_Nm(revRows)<=torqueCap+1) && ...
    all(MinTorque_Nm(revRows)>=-1);

rateOK = ...
    all(MaxAbsTorqueRate_Nms(revRows)<= ...
    torqueRateCap*1.02);

initialOK = ...
    all(PreStepDriftRPM(revRows)<0.01);

powerOK = ...
    all(MaxPowerResidual_W(revRows)<100);

fprintf('\n--- REV C CHECKS ---\n');

fprintf('Initial equilibrium: %d\n',initialOK);
fprintf('Torque magnitude compliance: %d\n',torqueOK);
fprintf('Torque-rate compliance: %d\n',rateOK);
fprintf('Electrical-power identity: %d\n',powerOK);

fprintf('\n--- ACTIVE LIMIT DIAGNOSTICS ---\n');

fprintf('Torque cap approached: %d / 2\n', ...
    nnz(TorqueCapReached(revRows)));

fprintf('Torque slew limit approached: %d / 2\n', ...
    nnz(TorqueRateReached(revRows)));

if ~any(TorqueCapReached(revRows)) && ...
   ~any(TorqueRateReached(revRows))

    fprintf(['Limits not challenged sufficiently. ' ...
        'Component-level limiter tests remain required.\n']);

end

%% 11. COMPARE TRANSIENTS

fprintf('\n--- STRONG WIND RISE ---\n');

fprintf('Original peak OS: %.4f %%\n', ...
    PeakOS_pct(1));

fprintf('Rev C peak OS: %.4f %%\n', ...
    PeakOS_pct(2));

fprintf('Difference: %+.4f percentage points\n', ...
    PeakOS_pct(2)-PeakOS_pct(1));

fprintf('\n--- WIND DROP ---\n');

fprintf('Original peak underspeed: %.4f %%\n', ...
    PeakUS_pct(3));

fprintf('Rev C peak underspeed: %.4f %%\n', ...
    PeakUS_pct(4));

fprintf('Difference: %+.4f percentage points\n', ...
    PeakUS_pct(4)-PeakUS_pct(3));

%% 12. SAVE RESULTS

writetable(Results, ...
    'WIND_PITCH_Phase5B3E_Results.csv');

save('WIND_PITCH_Phase5B3E_Results.mat', ...
    'Results','torqueOK','rateOK', ...
    'initialOK','powerOK');

fprintf('\n========================================\n');

if torqueOK && rateOK && initialOK && powerOK

    fprintf('REV C STRONG TRANSIENT CHECKS: PASSED\n');

else

    fprintf('REV C CHECKS: REVIEW REQUIRED\n');

end

fprintf('========================================\n');

fprintf('Original models preserved.\n');
fprintf('Simulation evidence saved.\n');
