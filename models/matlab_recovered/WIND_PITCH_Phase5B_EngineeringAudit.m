
%% WIND-PITCH | PHASE 5B-1
% ENGINEERING REQUIREMENTS AND MODEL CREDIBILITY AUDIT
%
% Uses completed Phase 5A and Phase 4A data.
% No new simulations. No modifications to Simulink.
%
% Reference:
% Jonkman et al. (2009), NREL/TP-500-38060
% Table 7-1: NREL 5-MW pitch operating points
% and FAST aerodynamic-power sensitivities.
%
% IMPORTANT:
% Reference speed and pitch limits are NOT
% equivalent to certified overspeed thresholds.
% The 5% control target is provisional.

clc;
close all;

fprintf('\n========================================\n');
fprintf(' WIND-PITCH | PHASE 5B-1\n');
fprintf(' ENGINEERING VALIDITY AUDIT\n');
fprintf('========================================\n');

%% 1. LOAD ORIGINAL EVIDENCE

file5A = 'WIND_PITCH_Phase5A_Results.mat';
file4A = 'WIND_PITCH_Phase4A_OperatingPoints.mat';

assert(isfile(file5A), ...
    'Phase 5A results file missing.');

assert(isfile(file4A), ...
    'Phase 4A operating-point file missing.');

A = load(file5A);
P = load(file4A);

assert(isfield(A,'T') && isfield(A,'config'), ...
    'Incomplete Phase 5A saved data.');

assert(isfield(P,'T'), ...
    'Phase 4A operating-point table missing.');

T = A.T;
op = P.T;

required = [
    "Scenario"
    "Controller"
    "ControllerID"
    "Tau_s"
    "RateLimit_deg_s"
    "PeakOS_pct"
    "PeakUS_pct"
    "RMSError_rpm"
    "Recovery1pct_s"
    "MaxActualRate_deg_s"
    "LimitedTime_s"
    "AeroDomainOK"
    "RateLimitOK"
    "ProvisionalScreenPass"
];

assert(all(ismember(required, ...
    string(T.Properties.VariableNames))), ...
    'One or more required Phase 5A columns are missing.');

fprintf('\nLoaded %d simulation records.\n',height(T));

%% 2. COMPLETE TEST-MATRIX VERIFICATION

scenarios = [
    "NearRatedRise"
    "TransitionRise"
    "StrongWindRise"
    "HighWindDrop"
];

controllers = [
    "Fixed PI + AW"
    "Hybrid PI + AW"
];

taus = [0.3 0.8 1.5];
rates = [8 4 2 1 0.5 0.25];

expectedRuns = numel(scenarios)* ...
    numel(controllers)*numel(taus)*numel(rates);

assert(height(T)==expectedRuns, ...
    'Simulation count is incomplete.');

scenarioCol = string(T.Scenario);
controllerCol = string(T.Controller);

for s = 1:numel(scenarios)

    for c = 1:2

        for it = 1:numel(taus)

            for ir = 1:numel(rates)

                mask = ...
                    scenarioCol==scenarios(s) & ...
                    T.ControllerID==c & ...
                    abs(T.Tau_s-taus(it))<1e-9 & ...
                    abs(T.RateLimit_deg_s-rates(ir))<1e-9;

                assert(nnz(mask)==1, ...
                    'Missing or duplicate simulation case.');

                assert( ...
                    controllerCol(mask)==controllers(c), ...
                    'Controller label mismatch.');

            end

        end

    end

end

fprintf('\nDATA MATRIX: COMPLETE AND UNIQUE\n');

%% 3. NUMERICAL INTEGRITY

numericFields = [
    "Tau_s"
    "RateLimit_deg_s"
    "PeakOS_pct"
    "PeakUS_pct"
    "RMSError_rpm"
    "MaxActualRate_deg_s"
    "LimitedTime_s"
];

for k = 1:numel(numericFields)

    values = T.(char(numericFields(k)));

    assert(all(isfinite(values)), ...
        'Nonfinite value in required numeric field.');

end

aeroValidCount = nnz(T.AeroDomainOK);
rateValidCount = nnz(T.RateLimitOK);

fprintf('\n--- NUMERICAL INTEGRITY ---\n');
fprintf('Aerodynamic domain valid: %d / %d\n', ...
    aeroValidCount,expectedRuns);

fprintf('Reported rate-limit compliance: %d / %d\n', ...
    rateValidCount,expectedRuns);

actualRateOK = ...
    T.MaxActualRate_deg_s <= ...
    T.RateLimit_deg_s+1e-4;

fprintf('Rate-limit independently rechecked: %d / %d\n', ...
    nnz(actualRateOK),expectedRuns);

%% 4. REQUIREMENTS RECOMPUTATION

req = A.config.requirements;

recomputedPass = ...
    logical(T.AeroDomainOK) & ...
    logical(T.RateLimitOK) & ...
    actualRateOK & ...
    T.PeakOS_pct<=req.maxOS_pct & ...
    T.PeakUS_pct<=req.maxUS_pct & ...
    T.RMSError_rpm<=req.maxRMS_rpm & ...
    isfinite(T.Recovery1pct_s) & ...
    T.Recovery1pct_s<=req.maxRecovery_s;

passMismatch = nnz( ...
    recomputedPass ~= T.ProvisionalScreenPass);

fprintf('\n--- REQUIREMENTS AUDIT ---\n');

fprintf('Recomputed passes: %d\n', ...
    nnz(recomputedPass));

fprintf('Recomputed failures: %d\n', ...
    nnz(~recomputedPass));

fprintf('Pass-flag mismatches: %d\n',passMismatch);

assert(passMismatch==0, ...
    'Stored screening results do not reproduce.');

%% 5. SCENARIO-LEVEL ENGINEERING SUMMARY

N = numel(scenarios)*2;

Scenario = strings(N,1);
Controller = strings(N,1);
TotalRuns = zeros(N,1);
Passed = zeros(N,1);
Failed = zeros(N,1);

WorstOverspeed_pct = zeros(N,1);
WorstUnderspeed_pct = zeros(N,1);
WorstRMS_rpm = zeros(N,1);

n = 0;

for s = 1:numel(scenarios)

    for c = 1:2

        n = n+1;

        mask = ...
            scenarioCol==scenarios(s) & ...
            T.ControllerID==c;

        Scenario(n) = scenarios(s);
        Controller(n) = controllers(c);

        TotalRuns(n) = nnz(mask);
        Passed(n) = nnz(recomputedPass(mask));
        Failed(n) = TotalRuns(n)-Passed(n);

        WorstOverspeed_pct(n) = ...
            max(T.PeakOS_pct(mask));

        WorstUnderspeed_pct(n) = ...
            max(T.PeakUS_pct(mask));

        WorstRMS_rpm(n) = ...
            max(T.RMSError_rpm(mask));

    end

end

ScenarioSummary = table( ...
    Scenario,Controller,TotalRuns,Passed,Failed, ...
    WorstOverspeed_pct,WorstUnderspeed_pct, ...
    WorstRMS_rpm);

fprintf('\n--- SCENARIO SCREENING SUMMARY ---\n');
disp(ScenarioSummary);

%% 6. WHOLE-ENVELOPE HARDWARE FEASIBILITY

% A configuration must pass ALL FOUR wind scenarios
% to pass the complete research screening matrix.

nConfigs = 2*numel(taus)*numel(rates);

ConfigController = strings(nConfigs,1);
ConfigTau_s = zeros(nConfigs,1);
ConfigRate_deg_s = zeros(nConfigs,1);
ScenarioPassCount = zeros(nConfigs,1);
AllFourPass = false(nConfigs,1);
WorstSpeedDeviation_pct = zeros(nConfigs,1);

n = 0;

for c = 1:2

    for it = 1:numel(taus)

        for ir = 1:numel(rates)

            n = n+1;

            mask = ...
                T.ControllerID==c & ...
                abs(T.Tau_s-taus(it))<1e-9 & ...
                abs(T.RateLimit_deg_s-rates(ir))<1e-9;

            assert(nnz(mask)==4, ...
                'Hardware configuration missing a scenario.');

            ConfigController(n) = controllers(c);
            ConfigTau_s(n) = taus(it);
            ConfigRate_deg_s(n) = rates(ir);

            ScenarioPassCount(n) = ...
                nnz(recomputedPass(mask));

            AllFourPass(n) = ...
                all(recomputedPass(mask));

            WorstSpeedDeviation_pct(n) = max( ...
                [T.PeakOS_pct(mask); ...
                 T.PeakUS_pct(mask)]);

        end

    end

end

ConfigurationSummary = table( ...
    ConfigController,ConfigTau_s, ...
    ConfigRate_deg_s,ScenarioPassCount, ...
    AllFourPass,WorstSpeedDeviation_pct);

fprintf('\n--- WHOLE-ENVELOPE FEASIBILITY ---\n');

fprintf('Tested controller-hardware combinations: %d\n', ...
    nConfigs);

fprintf('Combinations meeting all four scenarios: %d\n', ...
    nnz(AllFourPass));

if ~any(AllFourPass)

    fprintf(['NO TESTED CONFIGURATION meets every ' ...
             'provisional scenario requirement.\n']);

end

%% 7. PUBLISHED NREL EQUILIBRIUM COMPARISON

% Jonkman et al. 2009, Table 7-1.
% Published reference values (rounded).

refWind = [12;13;15;17;20;23];

refPitch_deg = [
    3.83
    6.60
    10.45
    13.54
    17.47
    21.18
];

refPowerSlope_MWrad = [
    -43.73
    -51.66
    -64.44
    -76.53
    -94.71
    -114.30
];

modelPitch_deg = zeros(size(refWind));
modelB = zeros(size(refWind));

assert(all(ismember( ...
    ["Wind_mps","BetaEq_deg","b"], ...
    string(op.Properties.VariableNames))), ...
    'Phase 4A table lacks equilibrium or slope data.');

for k = 1:numel(refWind)

    idx = find( ...
        abs(op.Wind_mps-refWind(k))<1e-8);

    assert(numel(idx)==1, ...
        'Required reference wind speed missing.');

    modelPitch_deg(k) = op.BetaEq_deg(idx);
    modelB(k) = op.b(idx);

end

PitchDifference_deg = ...
    modelPitch_deg-refPitch_deg;

PitchComparison = table( ...
    refWind,refPitch_deg,modelPitch_deg, ...
    PitchDifference_deg, ...
    'VariableNames', ...
    {'Wind_mps','NREL_Pitch_deg', ...
     'Model_Pitch_deg','Difference_deg'});

fprintf('\n--- NREL EQUILIBRIUM COMPARISON ---\n');
disp(PitchComparison);

fprintf('Maximum absolute pitch difference: %.4f deg\n', ...
    max(abs(PitchDifference_deg)));

%% 8. AERODYNAMIC PITCH-AUTHORITY AUDIT

% Model b = d(Omega_dot)/d(beta_deg).
%
% Rotor dynamics:
% J*d(Omega_dot)/d(beta) = d(Ta)/d(beta)
%
% Aerodynamic power:
% Pa = Ta*Omega
%
% At fixed Omega:
% d(Pa)/d(beta_rad)
% = J*Omega*b*(180/pi)
%
% This comparison is DIAGNOSTIC.
% NREL's published FAST slopes use a frozen-wake
% linearization and are not necessarily identical
% to static Cp/Cq lookup derivatives.

J_eq = 43784725.444;  % kg*m^2, Phase 1A
ratedRPM = 12.1;

omegaRated = ratedRPM*2*pi/60;

modelPowerSlope_MWrad = ...
    J_eq*omegaRated.*modelB*(180/pi)/1e6;

SensitivityDifference_pct = ...
    100*abs( ...
        (modelPowerSlope_MWrad - ...
         refPowerSlope_MWrad) ./ ...
         refPowerSlope_MWrad);

SensitivityComparison = table( ...
    refWind,refPowerSlope_MWrad, ...
    modelPowerSlope_MWrad, ...
    SensitivityDifference_pct, ...
    'VariableNames', ...
    {'Wind_mps','NREL_dPdBeta_MWrad', ...
     'Model_dPdBeta_MWrad','MagnitudeDifference_pct'});

fprintf('\n--- PITCH-CONTROL AUTHORITY ---\n');
disp(SensitivityComparison);

fprintf('Maximum sensitivity discrepancy: %.2f %%\n', ...
    max(SensitivityDifference_pct));

fprintf(['NOTE: Different linearization assumptions. ' ...
         'Discrepancy requires investigation.\n']);

%% 9. ENGINEERING REQUIREMENTS REGISTER

ReqID = [
    "REF-01"
    "REF-02"
    "SCR-01"
    "SCR-02"
    "SCR-03"
    "SCR-04"
    "MOD-01"
    "VAL-01"
    "VAL-02"
    "SAF-01"
];

Requirement = [
    "Rated rotor speed = 12.1 rpm"
    "NREL reference maximum pitch rate = 8 deg/s"
    "Peak overspeed <= 5 percent"
    "Peak underspeed <= 5 percent"
    "RMS speed error <= 0.25 rpm"
    "Recovery within 1 percent in 30 s"
    "Remain inside aerodynamic table"
    "Compare equilibrium pitch to NREL reference"
    "Investigate pitch sensitivity discrepancy"
    "Validate protection and structural limits"
];

Basis = [
    "Published NREL reference"
    "Published NREL reference"
    "Provisional research target"
    "Provisional research target"
    "Provisional research target"
    "Provisional research target"
    "Internal simulation check"
    "Published-data comparison"
    "Model discrepancy investigation"
    "Industrial verification gap"
];

Status = [
    "Reference established"
    "Reference established"
    "Not achieved in full matrix"
    "Scenario dependent"
    "Scenario dependent"
    "Scenario dependent"
    "Evaluated in Phase 5A"
    "Diagnostic comparison available"
    "Investigation required"
    "Not verified"
];

Requirements = table( ...
    ReqID,Requirement,Basis,Status);

fprintf('\n--- REQUIREMENTS TRACEABILITY ---\n');
disp(Requirements);

%% 10. VISUALIZE SCENARIO SCREENING

passCounts = zeros(4,2);

for s = 1:4
    for c = 1:2

        mask = ...
            scenarioCol==scenarios(s) & ...
            T.ControllerID==c;

        passCounts(s,c) = nnz(recomputedPass(mask));

    end
end

figure('Name', ...
    'WIND-PITCH Phase 5B - Requirements Screening');

bar(passCounts);

xticks(1:4);
xticklabels(scenarios);
xtickangle(15);

ylabel('Passing configurations (out of 18)');
title('Provisional Screening by Scenario');
legend(cellstr(controllers),'Location','best');
ylim([0 20]);
grid on;

%% 11. SAVE AUDIT DELIVERABLES

writetable(ScenarioSummary, ...
    'WIND_PITCH_Phase5B_ScenarioSummary.csv');

writetable(ConfigurationSummary, ...
    'WIND_PITCH_Phase5B_Feasibility.csv');

writetable(PitchComparison, ...
    'WIND_PITCH_Phase5B_PitchReference.csv');

writetable(SensitivityComparison, ...
    'WIND_PITCH_Phase5B_SensitivityReference.csv');

writetable(Requirements, ...
    'WIND_PITCH_Phase5B_Requirements.csv');

save('WIND_PITCH_Phase5B_Audit.mat', ...
    'ScenarioSummary', ...
    'ConfigurationSummary', ...
    'PitchComparison', ...
    'SensitivityComparison', ...
    'Requirements', ...
    'recomputedPass', ...
    'passCounts');

%% 12. FINAL AUDIT STATUS

fprintf('\n========================================\n');
fprintf(' PHASE 5B-1 AUDIT SUMMARY\n');
fprintf('========================================\n');

fprintf('Simulations audited: %d\n',height(T));
fprintf('Provisional passes: %d\n',nnz(recomputedPass));
fprintf('Provisional failures: %d\n',nnz(~recomputedPass));

fprintf('All-scenario passing designs: %d\n', ...
    nnz(AllFourPass));

fprintf('Aerodynamic-domain compliant: %d\n', ...
    aeroValidCount);

fprintf('Rate-limit compliant: %d\n', ...
    nnz(actualRateOK));

fprintf('Pass-flag discrepancies: %d\n', ...
    passMismatch);

fprintf('\nPHASE 5B-1 NUMERICAL AUDIT COMPLETED.\n');
fprintf('Model physical validation remains OPEN.\n');
fprintf('Reference sensitivity discrepancy requires review.\n');
fprintf('No industrial actuator specification is approved.\n');
