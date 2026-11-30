
%% WIND-PITCH | PHASE 5B-3A
% MODEL-FIDELITY AND CONTROL ARCHITECTURE AUDIT
%
% READ-ONLY ENGINEERING INVESTIGATION
%
% Does not modify Simulink blocks.
% Does not change controller parameters.
% Does not run new simulations.
%
% References:
% NREL/TP-500-38060, Sections 7.2-7.5
% NREL 5-MW Reference Wind Turbine
%
% Objective:
% Audit aerodynamic data, generator control,
% measurement filtering, and actuator assumptions.

clc;

fprintf('\n========================================\n');
fprintf(' WIND-PITCH | PHASE 5B-3A\n');
fprintf(' MODEL-FIDELITY AUDIT\n');
fprintf('========================================\n');

%% 1. LOAD EXISTING RESULTS

resultsFile = 'WIND_PITCH_Phase5A_Results.mat';
aeroFile = 'WIND_PITCH_AeroData_v01.mat';

assert(isfile(resultsFile), ...
    'Phase 5A results file missing.');

assert(isfile(aeroFile), ...
    'Aerodynamic data file missing.');

F = load(resultsFile);
A = load(aeroFile);

assert(isfield(F,'config') && isfield(F,'T'), ...
    'Phase 5A file is incomplete.');

assert(isfield(F.config,'model'), ...
    'Simulink model name not found.');

mdl = char(F.config.model);

assert(isfile([mdl '.slx']), ...
    'Original Simulink model missing.');

load_system(mdl);

mws = get_param(mdl,'ModelWorkspace');

fprintf('\nLoaded model: %s\n',mdl);
fprintf('Phase 5A records: %d\n',height(F.T));

%% 2. NREL REFERENCE VALUES

ref.ratedRPM = 12.1;
ref.ratedElectric_W = 5.0e6;
ref.ratedMechanical_W = 5.296610e6;

ref.generatorEfficiency = 0.944;
ref.gearboxRatio = 97;

ref.ratedGeneratorTorque_Nm = 43093.55;
ref.maxGeneratorTorque_Nm = 47402.91;
ref.maxGeneratorTorqueRate_Nms = 15000;

ref.maxPitchRate_deg_s = 8;
ref.pitchMin_deg = 0;
ref.pitchMax_deg = 90;

ref.filterFrequency_Hz = 0.25;
ref.filterTau_s = ...
    1/(2*pi*ref.filterFrequency_Hz);

ref.CpMax = 0.482;

fprintf('\n--- NREL BASELINE REFERENCE ---\n');
fprintf('Rated rotor speed: %.3f rpm\n', ...
    ref.ratedRPM);

fprintf('Rated electric power: %.3f MW\n', ...
    ref.ratedElectric_W/1e6);

fprintf('Gearbox ratio: %.0f\n', ...
    ref.gearboxRatio);

fprintf('Reference pitch rate: %.2f deg/s\n', ...
    ref.maxPitchRate_deg_s);

fprintf('Reference generator filter tau: %.5f s\n', ...
    ref.filterTau_s);

%% 3. CHECK AVAILABLE MODEL PARAMETERS

% Unknown variable names are reported as not found.
% Missing variables do not automatically indicate
% missing physical behavior.

parameterNames = {
    'N'
    'eta_gen'
    'J_eq_LSS'
    'J_rotor_LSS'
    'J_gen_HSS'
    'P_elec'
    'P_mech'
    'T_gen_rated_HSS'
    'tau_act_s'
    'tau_meas_s'
    'tau_meas'
    'tau_filter_s'
    'pitch_max_rate_deg_s'
    'Tt_aw_s'
    'rho'
    'R'
};

nParams = numel(parameterNames);

Parameter = string(parameterNames);
Value = nan(nParams,1);
Found = false(nParams,1);

for k = 1:nParams

    name = parameterNames{k};

    try

        v = evalin(mws,name);

        if isnumeric(v) && isscalar(v) && ...
                isfinite(v)

            Value(k) = double(v);
            Found(k) = true;

        end

    catch
        % Variable not found in model workspace.
    end

end

ParameterAudit = table(Parameter,Value,Found);

fprintf('\n--- MODEL PARAMETER INSPECTION ---\n');
disp(ParameterAudit);

fprintf(['NOTE: Not-found variables may be defined ' ...
         'under other names or inside subsystems.\n']);

%% 4. VERIFY REFERENCE POWER RELATIONSHIPS

omegaRated = ref.ratedRPM*2*pi/60;

generatorOmegaRated = ...
    omegaRated*ref.gearboxRatio;

mechanicalFromEfficiency = ...
    ref.ratedElectric_W/ref.generatorEfficiency;

generatorTorqueFromPower = ...
    ref.ratedMechanical_W/generatorOmegaRated;

powerDifference_W = ...
    mechanicalFromEfficiency-ref.ratedMechanical_W;

torqueDifference_Nm = ...
    generatorTorqueFromPower- ...
    ref.ratedGeneratorTorque_Nm;

fprintf('\n--- REFERENCE ENERGY AND TORQUE ---\n');

fprintf('Mechanical power from efficiency: %.6f MW\n', ...
    mechanicalFromEfficiency/1e6);

fprintf('Mechanical power difference: %.4f W\n', ...
    powerDifference_W);

fprintf('Calculated rated generator torque: %.3f Nm\n', ...
    generatorTorqueFromPower);

fprintf('Torque difference: %.3f Nm\n', ...
    torqueDifference_Nm);

%% 5. AUDIT AERODYNAMIC COEFFICIENTS

assert(isfield(A,'Cp'), ...
    'Aerodynamic Cp matrix missing.');

Cp = double(A.Cp);

assert(all(isfinite(Cp(:))), ...
    'Nonfinite aerodynamic coefficient.');

modelCpMax = max(Cp(:));

cpDifference_pct = ...
    100*(modelCpMax-ref.CpMax)/ref.CpMax;

fprintf('\n--- AERODYNAMIC DATA FIDELITY ---\n');

fprintf('NREL reference maximum Cp: %.5f\n', ...
    ref.CpMax);

fprintf('Current aerodynamic table Cp max: %.5f\n', ...
    modelCpMax);

fprintf('Relative difference: %.4f %%\n', ...
    cpDifference_pct);

if abs(cpDifference_pct)>1

    fprintf(['FLAG: Aerodynamic performance tables ' ...
             'differ from the original reference.\n']);

end

fprintf(['This may reflect different aerodynamic ' ...
         'data-generation assumptions.\n']);

%% 6. INSPECT GENERATOR INPUT SOURCE

generatorPath = [mdl '/Generator_Region3'];

generatorFound = ...
    getSimulinkBlockHandle(generatorPath)>0;

generatorSource = "Not identified";
generatorType = "Requires inspection";

if generatorFound

    ph = get_param(generatorPath,'PortHandles');

    if ~isempty(ph.Inport)

        try

            lineHandle = ...
                get_param(ph.Inport(1),'Line');

            if lineHandle~=-1

                sourceHandle = ...
                    get_param(lineHandle, ...
                    'SrcBlockHandle');

                if sourceHandle>0

                    generatorSource = ...
                        string(getfullname(sourceHandle));

                end

            end

        catch ME

            fprintf('Connection inspection note: %s\n', ...
                ME.message);

        end

    end

end

if contains(generatorSource, ...
        'Rotor_Speed_rad_s','IgnoreCase',true)

    generatorType = "Direct rotor speed";

elseif contains(generatorSource, ...
        'Filter','IgnoreCase',true)

    generatorType = "Filtered speed source";

else

    generatorType = "Manual review required";

end

fprintf('\n--- GENERATOR SPEED INPUT ---\n');
fprintf('Generator subsystem found: %d\n', ...
    generatorFound);

fprintf('Speed signal source: %s\n', ...
    generatorSource);

fprintf('Classification: %s\n',generatorType);

%% 7. INSPECT GENERATOR INTERNAL BLOCKS

genRateLimiter = false;
genSaturation = false;
genDynamicSat = false;

if generatorFound

    genBlocks = find_system( ...
        generatorPath, ...
        'LookUnderMasks','all', ...
        'Type','Block');

    for k = 1:numel(genBlocks)

        typ = get_param(genBlocks{k},'BlockType');

        if strcmp(typ,'RateLimiter')
            genRateLimiter = true;
        end

        if strcmp(typ,'Saturation')
            genSaturation = true;
        end

        if strcmp(typ,'SaturationDynamic')
            genDynamicSat = true;
        end

    end

end

fprintf('\n--- GENERATOR CONTROL COMPONENTS ---\n');

fprintf('Explicit Rate Limiter found: %d\n', ...
    genRateLimiter);

fprintf('Explicit Saturation found: %d\n', ...
    genSaturation);

fprintf('Dynamic Saturation found: %d\n', ...
    genDynamicSat);

fprintf(['These checks do not detect every possible ' ...
         'MATLAB Function or custom limiter.\n']);

%% 8. INSPECT SPEED-MEASUREMENT FILTER

filterPath = [mdl '/Speed_Measurement_Filter'];

filterFound = ...
    getSimulinkBlockHandle(filterPath)>0;

tauNames = [
    "tau_meas_s"
    "tau_meas"
    "tau_filter_s"
];

measuredTau = NaN;

for k = 1:numel(tauNames)

    idx = find(Parameter==tauNames(k),1);

    if ~isempty(idx) && Found(idx)

        measuredTau = Value(idx);
        break;

    end

end

fprintf('\n--- SPEED FILTER AUDIT ---\n');

fprintf('Measurement filter subsystem found: %d\n', ...
    filterFound);

if isfinite(measuredTau) && measuredTau>0

    fprintf('Model filter parameter: %.5f s\n', ...
        measuredTau);

    fprintf('NREL equivalent filter tau: %.5f s\n', ...
        ref.filterTau_s);

    fprintf('Filter time-constant ratio: %.3f\n', ...
        measuredTau/ref.filterTau_s);

else

    fprintf(['Filter time constant not automatically ' ...
             'identified; manual inspection required.\n']);

end

%% 9. INSPECT PITCH ACTUATOR

actuatorPath = [mdl '/Collective_Pitch_Actuator'];

actuatorFound = ...
    getSimulinkBlockHandle(actuatorPath)>0;

actRateLimiter = false;
actSaturation = false;

if actuatorFound

    actuatorBlocks = find_system( ...
        actuatorPath, ...
        'LookUnderMasks','all', ...
        'Type','Block');

    for k = 1:numel(actuatorBlocks)

        typ = get_param( ...
            actuatorBlocks{k},'BlockType');

        if strcmp(typ,'RateLimiter')
            actRateLimiter = true;
        end

        if strcmp(typ,'Saturation') || ...
                strcmp(typ,'SaturationDynamic')

            actSaturation = true;

        end

    end

end

fprintf('\n--- PITCH ACTUATOR ARCHITECTURE ---\n');

fprintf('Actuator subsystem found: %d\n', ...
    actuatorFound);

fprintf('Explicit rate limiter found: %d\n', ...
    actRateLimiter);

fprintf('Explicit saturation found: %d\n', ...
    actSaturation);

fprintf(['Actual rate-limit compliance was already ' ...
         'verified for all 144 Phase 5A cases.\n']);

%% 10. EXAMINE PHASE 5A SCREENING EVIDENCE

T = F.T;

assert(height(T)==144, ...
    'Expected 144 Phase 5A results.');

passCount = nnz(T.ProvisionalScreenPass);

fprintf('\n--- PREVIOUS SCREENING EVIDENCE ---\n');

fprintf('Completed simulations: %d\n',height(T));

fprintf('Provisional passes: %d\n',passCount);

fprintf('Provisional failures: %d\n', ...
    height(T)-passCount);

fprintf('Worst overspeed: %.3f %%\n', ...
    max(T.PeakOS_pct));

fprintf('Worst underspeed: %.3f %%\n', ...
    max(T.PeakUS_pct));

fprintf(['WARNING: Provisional criteria do not ' ...
         'represent turbine protection certification.\n']);

%% 11. PREPARE ENGINEERING FINDINGS REGISTER

ID = [
    "AERO-01"
    "AERO-02"
    "GEN-01"
    "GEN-02"
    "GEN-03"
    "ACT-01"
    "DYN-01"
    "SAFE-01"
    "VAL-01"
];

Finding = [
    "Cp maximum differs from original NREL reference"
    "Steady Cp sensitivities differ from frozen-wake FAST"
    "Generator speed-input architecture requires review"
    "Generator torque magnitude limits require verification"
    "Generator torque-rate limits require verification"
    "Actuator lag is a hypothetical research parameter"
    "Single equivalent-inertia drivetrain approximation"
    "No demonstrated supervisory overspeed protection"
    "Independent OpenFAST benchmark required"
];

Priority = [
    "High"
    "High"
    "High"
    "High"
    "High"
    "Medium"
    "Medium"
    "Critical"
    "High"
];

Status = [
    "Difference quantified"
    "Difference explained; not independently validated"
    generatorType
    "Implementation inspection required"
    "Implementation inspection required"
    "Assumption documented"
    "Reduced-order modeling limitation"
    "Not verified"
    "Pending"
];

AuditRegister = table( ...
    ID,Finding,Priority,Status);

fprintf('\n--- MODEL-FIDELITY REGISTER ---\n');
disp(AuditRegister);

%% 12. SAVE AUDIT DATA

writetable(ParameterAudit, ...
    'WIND_PITCH_5B3_ParameterAudit.csv');

writetable(AuditRegister, ...
    'WIND_PITCH_5B3_AuditRegister.csv');

save('WIND_PITCH_5B3_FidelityAudit.mat', ...
    'ref','ParameterAudit', ...
    'AuditRegister','generatorSource', ...
    'generatorType','genRateLimiter', ...
    'genSaturation','genDynamicSat', ...
    'filterFound','measuredTau', ...
    'actuatorFound','actRateLimiter', ...
    'actSaturation','modelCpMax', ...
    'cpDifference_pct');

%% 13. FINAL STATUS

fprintf('\n========================================\n');
fprintf(' PHASE 5B-3A SUMMARY\n');
fprintf('========================================\n');

fprintf('Aerodynamic Cp difference: %.3f %%\n', ...
    cpDifference_pct);

fprintf('Generator speed input: %s\n', ...
    generatorType);

fprintf('Generator rate limiter detected: %d\n', ...
    genRateLimiter);

fprintf('Generator saturation detected: %d\n', ...
    genSaturation || genDynamicSat);

fprintf('Measurement filter detected: %d\n', ...
    filterFound);

fprintf('\nMODEL ARCHITECTURE AUDIT COMPLETED.\n');

fprintf('No Simulink model modified.\n');
fprintf('No controller parameters modified.\n');
fprintf('No new simulations performed.\n');

fprintf('\nNEXT: Review the identified fidelity gaps.\n');



%% WIND-PITCH | PHASE 5B-3B
% Targeted generator implementation inspection
% READ ONLY - no simulations or model modifications

clc;

mdl = 'WIND_PITCH_Phase4B_GainScheduledPI_Auto_01';

load_system(mdl);

sub = [mdl '/Generator_Region3'];

assert(getSimulinkBlockHandle(sub)>0, ...
    'Generator subsystem not found.');

fprintf('\n====================================\n');
fprintf(' WIND-PITCH | PHASE 5B-3B\n');
fprintf(' GENERATOR IMPLEMENTATION INSPECTION\n');
fprintf('====================================\n');

%% 1. Inspect subsystem ports

blocks = find_system(sub, ...
    'LookUnderMasks','all', ...
    'FollowLinks','on', ...
    'Type','Block');

fprintf('\n--- GENERATOR INTERNAL BLOCKS ---\n');

fprintf('Total blocks: %d\n',numel(blocks));

for k = 1:numel(blocks)

    blk = blocks{k};

    typ = get_param(blk,'BlockType');

    fprintf('\n[%d] %s\n',k,blk);
    fprintf('    Type: %s\n',typ);

    % Print important physical/control parameters
    params = { ...
        'Value', ...
        'Gain', ...
        'Inputs', ...
        'Numerator', ...
        'Denominator', ...
        'UpperLimit', ...
        'LowerLimit', ...
        'RisingSlewLimit', ...
        'FallingSlewLimit', ...
        'InitialCondition', ...
        'Operator', ...
        'Expression'};

    dp = get_param(blk,'DialogParameters');

    if isstruct(dp)

        for p = 1:numel(params)

            name = params{p};

            if isfield(dp,name)

                try

                    value = get_param(blk,name);

                    if isnumeric(value)
                        value = mat2str(value);
                    elseif isstring(value)
                        value = char(value);
                    end

                    if ischar(value)

                        fprintf('    %s = %s\n', ...
                            name,value);

                    end

                catch
                    % Parameter not readable.
                end

            end

        end

    end

end

%% 2. Inspect MATLAB Function blocks

fprintf('\n--- EMBEDDED MATLAB FUNCTIONS ---\n');

try

    rt = sfroot;

    charts = rt.find('-isa','Stateflow.EMChart');

    foundCharts = 0;

    for k = 1:numel(charts)

        chartPath = char(charts(k).Path);

        if strcmp(chartPath,sub) || ...
           startsWith(chartPath,[sub '/'])

            foundCharts = foundCharts+1;

            fprintf('\nFunction: %s\n',chartPath);
            fprintf('%s\n',char(charts(k).Script));

        end

    end

    fprintf('\nMATLAB Function charts: %d\n', ...
        foundCharts);

catch ME

    fprintf('MATLAB Function inspection unavailable:\n');
    fprintf('%s\n',ME.message);

end

%% 3. Print filter subsystem details

filterSub = [mdl '/Speed_Measurement_Filter'];

fprintf('\n--- MEASUREMENT FILTER BLOCKS ---\n');

if getSimulinkBlockHandle(filterSub)>0

    fblocks = find_system(filterSub, ...
        'LookUnderMasks','all', ...
        'Type','Block');

    for k = 1:numel(fblocks)

        fprintf('%s | %s\n', ...
            fblocks{k}, ...
            get_param(fblocks{k},'BlockType'));

    end

end

fprintf('\n====================================\n');
fprintf(' PHASE 5B-3B INSPECTION COMPLETED\n');
fprintf('====================================\n');

fprintf('No blocks changed.\n');
fprintf('No new simulations performed.\n');
