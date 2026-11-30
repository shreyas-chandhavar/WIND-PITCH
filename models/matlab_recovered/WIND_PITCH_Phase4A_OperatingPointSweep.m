
%% WIND-PITCH | PHASE 4A
% Multi-operating-point analysis
% Physics-based gain scheduling investigation
%
% Uses verified NREL 5-MW aerodynamic data.
% No changes to existing Simulink models.
% Candidate gains only - nonlinear testing follows.

clc;
close all;

%% 1. LOAD EXISTING ENGINEERING DATA

mdl = 'WIND_PITCH_Phase3D_FixedPI_Auto';

load_system(mdl);

mws = get_param(mdl,'ModelWorkspace');

load('WIND_PITCH_AeroData_v01.mat', ...
    'Cq','TSR','pitch_deg');

TSR = double(TSR(:));
pitch_deg = double(pitch_deg(:));
Cq = double(Cq);

assert(isequal(size(Cq), ...
    [numel(TSR),numel(pitch_deg)]), ...
    'Unexpected aerodynamic table dimensions.');

assert(all(diff(TSR)>0));
assert(all(diff(pitch_deg)>0));

%% 2. REFERENCE PARAMETERS

R = 63;                     % Rotor radius [m]
rho = 1.225;                % Air density [kg/m^3]
Arotor = pi*R^2;             % Swept area [m^2]

J = double(evalin(mws,'J_eq_LSS'));

ratedRPM = 12.1;
omegaRated = ratedRPM*2*pi/60;

etaGen = 0.944;
Pelec = 5e6;
Pmech = Pelec/etaGen;

% Constant-power generator resisting torque at rated speed
TgenLSS = Pmech/omegaRated;

tauAct = 0.30;
tauMeas = 0.20;

KpFixed = double(evalin(mws,'Kp_PI'));
KiFixed = double(evalin(mws,'Ki_PI'));

% Same preliminary design targets as Phase 3C
zeta = 0.90;
wn = 0.20;

%% 3. OPERATING POINTS

Wind_mps = [12;13;15;17;20;23];

n = numel(Wind_mps);

BetaEq_deg = nan(n,1);
Lambda = nan(n,1);
CqRequired = nan(n,1);
TorqueResidual_Nm = nan(n,1);

a = nan(n,1);
b = nan(n,1);
d = nan(n,1);

KpCandidate = nan(n,1);
KiCandidate = nan(n,1);

FixedMaxPoleReal = nan(n,1);
ScheduledMaxPoleReal = nan(n,1);

DerivativeChange_pct = nan(n,1);

ValidEquilibrium = false(n,1);
FixedStable = false(n,1);
CandidateStable = false(n,1);

% Aerodynamic torque function
Ta = @(omega,beta,U) ...
    0.5*rho*Arotor*R*U.^2 .* ...
    interp2(pitch_deg,TSR,Cq, ...
    beta,omega*R/U,'linear');

fprintf('\n====================================\n');
fprintf(' WIND-PITCH | PHASE 4A\n');
fprintf(' MULTI-OPERATING-POINT ANALYSIS\n');
fprintf('====================================\n');

%% 4. ANALYSE EACH OPERATING POINT

for k = 1:n

    U = Wind_mps(k);

    Lambda(k) = omegaRated*R/U;

    CqRequired(k) = TgenLSS/ ...
        (0.5*rho*Arotor*R*U^2);

    % Check TSR lookup-table range
    if Lambda(k)<min(TSR) || ...
       Lambda(k)>max(TSR)

        fprintf('\n%.1f m/s: TSR outside map.\n',U);
        continue;

    end

    %% Find physical equilibrium pitch

    betaMin = max(0,min(pitch_deg));
    betaMax = min(90,max(pitch_deg));

    betaGrid = linspace(betaMin,betaMax,501);

    residual = @(beta) ...
        Ta(omegaRated,beta,U)-TgenLSS;

    fGrid = arrayfun(residual,betaGrid);

    % Identify downward torque crossings
    brackets = find( ...
        fGrid(1:end-1)>=0 & ...
        fGrid(2:end)<=0);

    if isempty(brackets)

        fprintf('\n%.1f m/s: No valid equilibrium.\n',U);
        continue;

    end

    rootsFound = zeros(numel(brackets),1);

    for j = 1:numel(brackets)

        p = brackets(j);

        rootsFound(j) = fzero(residual, ...
            [betaGrid(p),betaGrid(p+1)]);

    end

    % Remove duplicate roots at bracket boundaries
    rootsFound = unique(round(rootsFound,8));

    if numel(rootsFound)~=1

        fprintf('\n%.1f m/s: Ambiguous equilibrium.\n',U);
        continue;

    end

    beta0 = rootsFound(1);

    BetaEq_deg(k) = beta0;

    TorqueResidual_Nm(k) = residual(beta0);

    if abs(TorqueResidual_Nm(k))>1

        fprintf('\n%.1f m/s: Torque residual too large.\n',U);
        continue;

    end

    ValidEquilibrium(k) = true;

    %% 5. LOCAL AERODYNAMIC DERIVATIVES

    hOmega = 0.001;          % rad/s
    hBeta = 0.05;            % degrees
    hWind = 0.01;            % m/s

    deriv = @(hO,hB,hU) [ ...
        (Ta(omegaRated+hO,beta0,U) ...
        -Ta(omegaRated-hO,beta0,U))/(2*hO), ...
        (Ta(omegaRated,beta0+hB,U) ...
        -Ta(omegaRated,beta0-hB,U))/(2*hB), ...
        (Ta(omegaRated,beta0,U+hU) ...
        -Ta(omegaRated,beta0,U-hU))/(2*hU)];

    D1 = deriv(hOmega,hBeta,hWind);

    D2 = deriv(hOmega/2,hBeta/2,hWind/2);

    if any(~isfinite([D1,D2]))

        fprintf('\n%.1f m/s: Invalid derivatives.\n',U);
        continue;

    end

    DerivativeChange_pct(k) = ...
        100*max(abs(D1-D2)./max(abs(D2),1));

    dTa_dOmega = D2(1);
    dTa_dBeta = D2(2);
    dTa_dWind = D2(3);

    %% 6. LOCAL ROTOR DYNAMICS

    % Constant-power generator:
    % Tgen = Pmech / omega
    % Therefore dTgen/dOmega = -Pmech/omega^2

    a(k) = (dTa_dOmega + ...
        Pmech/omegaRated^2)/J;

    b(k) = dTa_dBeta/J;

    d(k) = dTa_dWind/J;

    %% 7. FIXED-GAIN CONTROLLER STABILITY

    AF = closedLoopMatrix( ...
        a(k),b(k),tauAct,tauMeas, ...
        KpFixed,KiFixed);

    FixedMaxPoleReal(k) = max(real(eig(AF)));

    FixedStable(k) = FixedMaxPoleReal(k)<0;

    %% 8. PHYSICS-BASED CANDIDATE GAINS

    if b(k)>=0

        fprintf('\n%.1f m/s: Unexpected pitch sensitivity.\n',U);
        continue;

    end

    % Ideal second-order pole matching
    KpCandidate(k) = ...
        (-2*zeta*wn-a(k))/b(k);

    KiCandidate(k) = -wn^2/b(k);

    if KpCandidate(k)<=0 || KiCandidate(k)<=0

        fprintf('\n%.1f m/s: Invalid candidate gains.\n',U);
        continue;

    end

    %% Include actuator and measurement lag

    AS = closedLoopMatrix( ...
        a(k),b(k),tauAct,tauMeas, ...
        KpCandidate(k),KiCandidate(k));

    ScheduledMaxPoleReal(k) = ...
        max(real(eig(AS)));

    CandidateStable(k) = ...
        ScheduledMaxPoleReal(k)<0;

    fprintf('\nOperating point: %.1f m/s\n',U);
    fprintf('Equilibrium pitch: %.5f deg\n',beta0);
    fprintf('a = %.8f 1/s\n',a(k));
    fprintf('b = %.8f (rad/s^2)/deg\n',b(k));
    fprintf('Kp candidate = %.6f\n',KpCandidate(k));
    fprintf('Ki candidate = %.6f\n',KiCandidate(k));
    fprintf('Fixed PI stable: %d\n',FixedStable(k));
    fprintf('Candidate PI stable: %d\n',CandidateStable(k));

end

%% 9. REPRODUCE THE VERIFIED 15 m/s CASE

idx15 = find(Wind_mps==15,1);

assert(ValidEquilibrium(idx15), ...
    'Original 15 m/s equilibrium not reproduced.');

assert(abs(BetaEq_deg(idx15)-10.374483)<0.001, ...
    '15 m/s pitch reproduction failed.');

assert(abs(a(idx15)-(-0.05727080))<1e-5, ...
    '15 m/s coefficient a mismatch.');

assert(abs(b(idx15)-(-0.01456499))<1e-5, ...
    '15 m/s coefficient b mismatch.');

fprintf('\n15 m/s reference reproduction: PASSED\n');

%% 10. ENGINEERING RESULTS

T = table(Wind_mps,BetaEq_deg,Lambda, ...
    CqRequired,TorqueResidual_Nm, ...
    a,b,d,KpCandidate,KiCandidate, ...
    FixedMaxPoleReal,ScheduledMaxPoleReal, ...
    DerivativeChange_pct, ...
    ValidEquilibrium,FixedStable,CandidateStable);

fprintf('\n====================================\n');
fprintf(' PHASE 4A | OPERATING-POINT RESULTS\n');
fprintf('====================================\n');

disp(T);

%% 11. ENGINEERING PLOTS

figure('Name','WIND-PITCH Phase 4A');

subplot(2,2,1);

plot(Wind_mps,BetaEq_deg,'o-', ...
    'LineWidth',1.5);

xlabel('Wind speed [m/s]');
ylabel('Equilibrium pitch [deg]');
title('Above-Rated Equilibrium');
grid on;

subplot(2,2,2);

plot(Wind_mps,-b,'o-', ...
    'LineWidth',1.5);

xlabel('Wind speed [m/s]');
ylabel('Absolute pitch sensitivity');
title('Pitch Control Authority');
grid on;

subplot(2,2,3);

plot(Wind_mps,KpCandidate,'o-', ...
    'LineWidth',1.5);

hold on;
yline(KpFixed,'--','Original Kp');

xlabel('Wind speed [m/s]');
ylabel('Kp [deg/(rad/s)]');
title('Proportional Gain');
grid on;

subplot(2,2,4);

plot(Wind_mps,KiCandidate,'o-', ...
    'LineWidth',1.5);

hold on;
yline(KiFixed,'--','Original Ki');

xlabel('Wind speed [m/s]');
ylabel('Ki [deg/rad]');
title('Integral Gain');
grid on;

%% 12. LOCAL STABILITY COMPARISON

figure('Name','Phase 4A - Local Stability');

plot(Wind_mps,FixedMaxPoleReal,'o-', ...
    'LineWidth',1.5);

hold on;

plot(Wind_mps,ScheduledMaxPoleReal,'s-', ...
    'LineWidth',1.5);

yline(0,'k--','Stability boundary');

xlabel('Wind speed [m/s]');
ylabel('Maximum real pole component [1/s]');

title('Fixed PI vs Operating-Point Candidate PI');

legend('Fixed PI','Candidate PI', ...
    'Location','best');

grid on;

%% 13. SAVE RESULTS

writetable(T,'WIND_PITCH_Phase4A_Results.csv');

save('WIND_PITCH_Phase4A_OperatingPoints.mat', ...
    'T','zeta','wn','tauAct','tauMeas', ...
    'KpFixed','KiFixed');

fprintf('\nPHASE 4A ANALYSIS COMPLETED\n');

fprintf('Candidate gains are not yet approved.\n');
fprintf('Review derivatives and stability first.\n');
fprintf('Nonlinear Simulink verification follows.\n');

%% LOCAL FUNCTION

function Acl = closedLoopMatrix(a,b,ta,tm,Kp,Ki)

    % States:
    % 1. Rotor-speed perturbation
    % 2. Actual pitch perturbation
    % 3. Filtered speed perturbation
    % 4. Integral of speed error

    Acl = [ ...
        a,    b,       0,      0;
        0, -1/ta,  Kp/ta,  Ki/ta;
        1/tm, 0,   -1/tm,      0;
        0,    0,       1,      0];

end
