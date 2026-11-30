
%% WIND-PITCH | PHASE 5B-2
% Aerodynamic pitch-sensitivity investigation
%
% Check local-model b coefficients directly against
% the original aerodynamic coefficient table.
%
% Does not modify any existing model or results.

clc;
close all;

fprintf('\n====================================\n');
fprintf(' WIND-PITCH | PHASE 5B-2\n');
fprintf(' AERODYNAMIC SENSITIVITY CHECK\n');
fprintf('====================================\n');

%% 1. LOAD DATA

assert(isfile('WIND_PITCH_AeroData_v01.mat'), ...
    'Aerodynamic data file missing.');

assert(isfile( ...
    'WIND_PITCH_Phase4A_OperatingPoints.mat'), ...
    'Phase 4A results missing.');

A = load('WIND_PITCH_AeroData_v01.mat');
P = load('WIND_PITCH_Phase4A_OperatingPoints.mat');

assert(isfield(A,'Cp') && ...
       isfield(A,'TSR') && ...
       isfield(A,'pitch_deg'), ...
       'Required aerodynamic data missing.');

assert(all(ismember( ...
    {'Wind_mps','BetaEq_deg','b'}, ...
    P.T.Properties.VariableNames)), ...
    'Operating-point coefficients missing.');

Cp = double(A.Cp);
TSR = double(A.TSR(:));
pitch = double(A.pitch_deg(:));

% Expected table: TSR x pitch
assert(isequal(size(Cp), ...
    [numel(TSR),numel(pitch)]), ...
    'Unexpected aerodynamic table dimensions.');

assert(all(diff(TSR)>0) && ...
       all(diff(pitch)>0), ...
       'Aerodynamic axes must be increasing.');

%% 2. REFERENCE TURBINE PARAMETERS

% NREL 5-MW reference values.
% Verify these against WIND_PITCH_Parameters.m.

rho = 1.225;       % kg/m^3
R = 63;            % m
J = 43784725.444; % kg*m^2, equivalent LSS inertia
ratedRPM = 12.1;

omega = ratedRPM*2*pi/60;

%% 3. BUILD TORQUE COEFFICIENT TABLE

% Cp = lambda*Cq.
% Avoid division at zero TSR.

assert(all(TSR>0), ...
    'TSR contains zero; special handling required.');

if isfield(A,'Cq')

    Cq = double(A.Cq);

    assert(isequal(size(Cq),size(Cp)), ...
        'Stored Cq has unexpected dimensions.');

    fprintf('Using stored Cq matrix.\n');

else

    Cq = Cp ./ TSR;

    fprintf('Reconstructing Cq = Cp/TSR.\n');

end

assert(all(isfinite(Cq(:))), ...
    'Nonfinite torque coefficients.');

%% 4. REFERENCE OPERATING POINTS

wind = [12;13;15;17;20;23];

referenceSlope = [
    -43.73
    -51.66
    -64.44
    -76.53
    -94.71
    -114.30
]; % MW/rad

n = numel(wind);

betaEq = zeros(n,1);
bLocal = zeros(n,1);
lambda = zeros(n,1);

for k = 1:n

    idx = find( ...
        abs(P.T.Wind_mps-wind(k))<1e-8);

    assert(numel(idx)==1, ...
        'Operating point missing.');

    betaEq(k) = P.T.BetaEq_deg(idx);
    bLocal(k) = P.T.b(idx);

    lambda(k) = omega*R/wind(k);

end

%% 5. FINITE-DIFFERENCE SENSITIVITY

% Perturbation sizes in degrees.
% All are smaller than typical table spacing.
% Values diagnose interpolation sensitivity.

steps = [0.01 0.05 0.10 0.20];

nSteps = numel(steps);

slopeMW = zeros(n,nSteps);
bFromTable = zeros(n,nSteps);

for k = 1:n

    U = wind(k);
    beta0 = betaEq(k);
    lam = lambda(k);

    assert(lam>=min(TSR) && lam<=max(TSR), ...
        'Operating TSR outside table.');

    for j = 1:nSteps

        h = steps(j);

        assert(beta0-h>=min(pitch) && ...
               beta0+h<=max(pitch), ...
               'Pitch perturbation outside table.');

        % MATLAB interp2:
        % X = pitch, Y = TSR
        cqPlus = interp2( ...
            pitch,TSR,Cq,beta0+h,lam,'linear');

        cqMinus = interp2( ...
            pitch,TSR,Cq,beta0-h,lam,'linear');

        dCq_dBetaDeg = ...
            (cqPlus-cqMinus)/(2*h);

        % Aerodynamic torque:
        % Ta = 0.5*rho*pi*R^3*U^2*Cq

        dTa_dBetaDeg = ...
            0.5*rho*pi*R^3*U^2*dCq_dBetaDeg;

        % Local rotor acceleration sensitivity
        bFromTable(k,j) = ...
            dTa_dBetaDeg/J;

        % Power derivative per radian
        slopeMW(k,j) = ...
            omega*dTa_dBetaDeg*(180/pi)/1e6;

    end

end

%% 6. COMPARE TO PHASE 4A COEFFICIENTS

% The h=0.01 degree calculation is our
% primary local derivative check.

bTable = bFromTable(:,1);

bRelativeDifference_pct = ...
    100*abs(bTable-bLocal)./max(abs(bLocal),1e-12);

% Reconstruct Phase 4A power sensitivity
slopeLocal = ...
    omega*J*bLocal*(180/pi)/1e6;

% Direct Cp/Cq lookup-derived power sensitivity
slopeTable = slopeMW(:,1);

% Difference from NREL FAST reference
fastDifference_pct = ...
    100*abs(slopeTable-referenceSlope) ./ ...
    abs(referenceSlope);

Results = table( ...
    wind,betaEq,lambda, ...
    bLocal,bTable,bRelativeDifference_pct, ...
    referenceSlope,slopeLocal,slopeTable, ...
    fastDifference_pct, ...
    'VariableNames',{ ...
    'Wind_mps', ...
    'BetaEq_deg', ...
    'TSR', ...
    'b_Phase4A', ...
    'b_DirectLookup', ...
    'bDifference_pct', ...
    'NREL_FAST_MWrad', ...
    'Phase4A_MWrad', ...
    'DirectLookup_MWrad', ...
    'DifferenceFromFAST_pct'});

fprintf('\n--- SENSITIVITY COMPARISON ---\n');
disp(Results);

%% 7. DIFFERENCE ACROSS PERTURBATION SIZES

figure('Name', ...
    'WIND-PITCH Phase 5B2 - Sensitivity');

subplot(2,1,1);

plot(wind,referenceSlope,'ko-', ...
    'LineWidth',1.5);
hold on;

plot(wind,slopeLocal,'bs-', ...
    'LineWidth',1.5);

plot(wind,slopeTable,'r--d', ...
    'LineWidth',1.5);

xlabel('Wind speed [m/s]');
ylabel('dP/dBeta [MW/rad]');

legend( ...
    'NREL FAST reference', ...
    'Phase 4A local model', ...
    'Direct aerodynamic lookup', ...
    'Location','best');

title('Aerodynamic Pitch-Control Authority');
grid on;

subplot(2,1,2);

plot(wind,bRelativeDifference_pct, ...
    'o-','LineWidth',1.5);

xlabel('Wind speed [m/s]');
ylabel('Difference [%]');

title('Local Model vs Direct Lookup');
grid on;

%% 8. PERTURBATION-SIZE DEPENDENCE

figure('Name', ...
    'WIND-PITCH Phase 5B2 - Derivative Sensitivity');

hold on;

for j = 1:nSteps

    plot(wind,slopeMW(:,j), ...
        'o-','LineWidth',1.2);

end

xlabel('Wind speed [m/s]');
ylabel('dP/dBeta [MW/rad]');

legend(compose('h = %.2f deg',steps), ...
    'Location','best');

title('Finite-Difference Step Sensitivity');
grid on;

%% 9. CLASSIFY INTERNAL CONSISTENCY

fprintf('\n--- ENGINEERING DIAGNOSIS ---\n');

fprintf('Maximum local-vs-lookup b difference: %.4f %%\n', ...
    max(bRelativeDifference_pct));

fprintf('Maximum lookup-vs-FAST difference: %.4f %%\n', ...
    max(fastDifference_pct));

% Tight agreement is expected when Phase 4A used
% the same lookup and interpolation method.
% Threshold here is a diagnostic heuristic.

if max(bRelativeDifference_pct)<1

    fprintf('INTERNAL SENSITIVITY: CONSISTENT\n');

else

    fprintf('INTERNAL SENSITIVITY: INVESTIGATE\n');

end

fprintf(['FAST comparison is diagnostic only; ' ...
         'linearization methods differ.\n']);

%% 10. SAVE EVIDENCE

writetable(Results, ...
    'WIND_PITCH_Phase5B2_Sensitivity.csv');

save('WIND_PITCH_Phase5B2_Sensitivity.mat', ...
    'Results','steps','slopeMW', ...
    'bFromTable','referenceSlope');

fprintf('\nPHASE 5B-2 COMPLETED\n');
fprintf('No controller gains modified.\n');
fprintf('No Simulink model modified.\n');
