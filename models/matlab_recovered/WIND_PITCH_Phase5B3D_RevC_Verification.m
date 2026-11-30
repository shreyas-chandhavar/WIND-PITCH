
%% WIND-PITCH | PHASE 5B-3D
% REV C GENERATOR EQUILIBRIUM & TRANSIENT VERIFICATION
%
% Four simulations:
% 1. Original plant, 15 m/s steady
% 2. Rev C, 15 m/s steady
% 3. Original plant, 15 -> 15.5 m/s
% 4. Rev C, 15 -> 15.5 m/s
%
% No Simulink models modified.
% No figures generated.

clc;

fprintf('\n========================================\n');
fprintf(' WIND-PITCH | PHASE 5B-3D\n');
fprintf(' GENERATOR FIDELITY VERIFICATION\n');
fprintf('========================================\n');

%% 1. CONFIGURATION

base = 'WIND_PITCH_Phase4B_GainScheduledPI_Auto_01';
rev  = 'WIND_PITCH_ResearchPlant_RevC_Generator_02';

models = {base,rev};

assert(isfile([base '.slx']), ...
    'Original model missing.');

assert(isfile([rev '.slx']), ...
    'Rev C model missing.');

P = load('WIND_PITCH_Phase4A_OperatingPoints.mat');

idx = find(abs(P.T.Wind_mps-15)<1e-8);

assert(numel(idx)==1, ...
    '15 m/s equilibrium record missing.');

beta15 = P.T.BetaEq_deg(idx);

ratedRPM = 12.1;
ratedTorque = 43093.55;
ratedPower = 5e6;

torqueCap = 47402.91;
slewLimit = 15000;

N = 97;
eta = 0.944;

windFinal = [15,15.5];
caseNames = ["Steady15";"WindRise15to15p5"];

%% 2. RESULTS STORAGE

Model = strings(4,1);
CaseName = strings(4,1);

InitialRPM = zeros(4,1);
PreStepDriftRPM = zeros(4,1);
PeakOverspeed_pct = zeros(4,1);
PeakUnderspeed_pct = zeros(4,1);
FinalRPM = zeros(4,1);

InitialTorque_Nm = zeros(4,1);
MaximumTorque_Nm = zeros(4,1);
MaximumTorqueRate_Nms = zeros(4,1);

InitialPower_MW = zeros(4,1);
MaximumPowerResidual_W = zeros(4,1);
MaximumPowerDeviation_kW = zeros(4,1);

row = 0;

%% 3. RUN BOTH MODELS

for c = 1:2

    for m = 1:2

        row = row+1;

        mdl = models{m};

        load_system(mdl);

        fprintf('\n----------------------------------------\n');
        fprintf('RUN %d/4: %s\n',row,mdl);
        fprintf('Wind: 15 -> %.2f m/s\n',windFinal(c));

        % Create a temporary simulation specification.
        in = Simulink.SimulationInput(mdl);

        in = setModelParameter(in, ...
            'StopTime','40', ...
            'Solver','ode45', ...
            'MaxStep','0.05', ...
            'RelTol','1e-7');

        % Explicit wind conditions.
        windBlock = [mdl '/Wind_Step_mps'];

        assert(getSimulinkBlockHandle(windBlock)>0, ...
            'Wind Step block missing.');

        in = setBlockParameter(in, ...
            windBlock,'Time','2');

        in = setBlockParameter(in, ...
            windBlock,'Before','15');

        in = setBlockParameter(in, ...
            windBlock,'After', ...
            num2str(windFinal(c),16));

        % Match 15 m/s aerodynamic equilibrium.
        in = setVariable(in,'beta_eq',beta15, ...
            'Workspace',mdl);

        % Force constant-power Region 3 for this test.
        in = setVariable(in,'generator_mode',1, ...
            'Workspace',mdl);

        result = sim(in);

        %% 4. RETRIEVE LOGGED SIGNALS

        try
            speed = result.get( ...
                'WIND_PITCH_rotor_rpm');

            torque = result.get( ...
                'WIND_PITCH_gen_torque_HSS_Nm');

            power = result.get( ...
                'WIND_PITCH_generator_electric_power_W');

        catch ME

            fprintf('\nAvailable output variables:\n');
            disp(who(result));

            rethrow(ME);

        end

        assert(isa(speed,'timeseries'), ...
            'Rotor-speed output is not timeseries.');

        assert(isa(torque,'timeseries'), ...
            'Generator-torque output is not timeseries.');

        assert(isa(power,'timeseries'), ...
            'Electrical-power output is not timeseries.');

        %% 5. PROCESS LOGGED DATA

        ts = double(speed.Time(:));
        rpm = double(speed.Data(:));

        tt = double(torque.Time(:));
        Tg = double(torque.Data(:));

        tp = double(power.Time(:));
        Pe = double(power.Data(:));

        % Remove duplicate time stamps before interpolation.
        [ts,is] = unique(ts,'stable');
        rpm = rpm(is);

        [tt,it] = unique(tt,'stable');
        Tg = Tg(it);

        [tp,ip] = unique(tp,'stable');
        Pe = Pe(ip);

        assert(numel(ts)>10 && numel(tt)>10 && ...
               numel(tp)>10, ...
               'Insufficient logged samples.');

        assert(all(isfinite(rpm)) && ...
               all(isfinite(Tg)) && ...
               all(isfinite(Pe)), ...
               'Nonfinite simulation result.');

        % Check pre-disturbance stability.
        pre = ts>=0.5 & ts<1.9;

        assert(any(pre), ...
            'Insufficient pre-disturbance data.');

        InitialRPM(row) = rpm(1);

        PreStepDriftRPM(row) = ...
            max(abs(rpm(pre)-ratedRPM));

        PeakOverspeed_pct(row) = ...
            100*max(0,max(rpm)-ratedRPM)/ratedRPM;

        PeakUnderspeed_pct(row) = ...
            100*max(0,ratedRPM-min(rpm))/ratedRPM;

        FinalRPM(row) = rpm(end);

        %% 6. GENERATOR TORQUE LIMITS

        InitialTorque_Nm(row) = Tg(1);
        MaximumTorque_Nm(row) = max(Tg);

        dt = diff(tt);
        dTorque = diff(Tg);

        valid = dt>1e-6;

        assert(any(valid), ...
            'Insufficient torque time resolution.');

        torqueRates = dTorque(valid)./dt(valid);

        MaximumTorqueRate_Nms(row) = ...
            max(abs(torqueRates));

        %% 7. ELECTRICAL POWER CONSISTENCY

        InitialPower_MW(row) = Pe(1)/1e6;

        % Align torque and actual rotor speed with
        % electrical-power sample times.

        torqueAtPower = interp1( ...
            tt,Tg,tp,'linear','extrap');

        rpmAtPower = interp1( ...
            ts,rpm,tp,'linear','extrap');

        omegaGen = rpmAtPower*(2*pi/60)*N;

        calculatedPower = ...
            eta*torqueAtPower.*omegaGen;

        powerResidual = Pe-calculatedPower;

        MaximumPowerResidual_W(row) = ...
            max(abs(powerResidual));

        MaximumPowerDeviation_kW(row) = ...
            max(abs(Pe-ratedPower))/1000;

        Model(row) = string(mdl);
        CaseName(row) = caseNames(c);

        %% 8. PRINT CASE DIAGNOSTICS

        fprintf('Initial speed: %.6f rpm\n', ...
            InitialRPM(row));

        fprintf('Pre-step maximum drift: %.6f rpm\n', ...
            PreStepDriftRPM(row));

        fprintf('Peak overspeed: %.4f %%\n', ...
            PeakOverspeed_pct(row));

        fprintf('Final speed: %.6f rpm\n', ...
            FinalRPM(row));

        fprintf('Initial generator torque: %.2f Nm\n', ...
            InitialTorque_Nm(row));

        fprintf('Maximum generator torque: %.2f Nm\n', ...
            MaximumTorque_Nm(row));

        fprintf('Maximum measured torque rate: %.2f Nm/s\n', ...
            MaximumTorqueRate_Nms(row));

        fprintf('Initial electrical power: %.6f MW\n', ...
            InitialPower_MW(row));

        fprintf('Maximum power residual: %.4f W\n', ...
            MaximumPowerResidual_W(row));

    end
end

%% 9. COMPLETE RESULTS TABLE

Results = table( ...
    Model,CaseName, ...
    InitialRPM,PreStepDriftRPM, ...
    PeakOverspeed_pct,PeakUnderspeed_pct, ...
    FinalRPM,InitialTorque_Nm, ...
    MaximumTorque_Nm,MaximumTorqueRate_Nms, ...
    InitialPower_MW,MaximumPowerResidual_W, ...
    MaximumPowerDeviation_kW);

fprintf('\n========================================\n');
fprintf(' PHASE 5B-3D COMPARISON\n');
fprintf('========================================\n');

disp(Results);

%% 10. REV C ACCEPTANCE CHECKS

revRows = [2 4];

initialSpeedOK = all( ...
    abs(InitialRPM(revRows)-ratedRPM)<0.01);

steadyOK = all( ...
    PreStepDriftRPM(revRows)<0.01);

initialTorqueOK = all( ...
    abs(InitialTorque_Nm(revRows)-ratedTorque)<10);

initialPowerOK = all( ...
    abs(InitialPower_MW(revRows)-5)<0.001);

torqueCapOK = all( ...
    MaximumTorque_Nm(revRows)<=torqueCap+1);

torqueRateOK = all( ...
    MaximumTorqueRate_Nms(revRows)<= ...
    slewLimit*1.02);

powerBalanceOK = all( ...
    MaximumPowerResidual_W(revRows)<100);

Check = [
    "Initial rotor speed"
    "Pre-disturbance equilibrium"
    "Initial generator torque"
    "Initial electrical power"
    "Generator torque cap"
    "Generator torque slew"
    "Electrical-power identity"
];

Pass = [
    initialSpeedOK
    steadyOK
    initialTorqueOK
    initialPowerOK
    torqueCapOK
    torqueRateOK
    powerBalanceOK
];

Audit = table(Check,Pass);

fprintf('\n--- REV C VERIFICATION GATES ---\n');
disp(Audit);

%% 11. COMPARE BASELINE AND REV C

fprintf('\n--- TRANSIENT DIFFERENCES ---\n');

fprintf('Original model peak OS: %.5f %%\n', ...
    PeakOverspeed_pct(3));

fprintf('Rev C peak OS: %.5f %%\n', ...
    PeakOverspeed_pct(4));

fprintf('Change in overspeed: %+.5f percentage points\n', ...
    PeakOverspeed_pct(4)-PeakOverspeed_pct(3));

fprintf('Original final speed: %.6f rpm\n', ...
    FinalRPM(3));

fprintf('Rev C final speed: %.6f rpm\n', ...
    FinalRPM(4));

%% 12. SAVE VERIFICATION EVIDENCE

writetable(Results, ...
    'WIND_PITCH_Phase5B3D_Results.csv');

writetable(Audit, ...
    'WIND_PITCH_Phase5B3D_Audit.csv');

save('WIND_PITCH_Phase5B3D_Verification.mat', ...
    'Results','Audit','Pass');

fprintf('\n========================================\n');

if all(Pass)

    fprintf('REV C PRELIMINARY CHECKS: PASSED\n');

else

    fprintf('REV C CHECKS: REVIEW REQUIRED\n');

    fprintf(['Do not accept Rev C until failed ' ...
             'checks are investigated.\n']);

end

fprintf('========================================\n');

fprintf('Results saved.\n');
fprintf('No Simulink models modified.\n');
