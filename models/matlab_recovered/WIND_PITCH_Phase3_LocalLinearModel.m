%% WIND-PITCH | Phase 3A: local physics-based plant linearization
% Operating point: 15 m/s, 12.1 rpm, equilibrium collective pitch.
% Reads parameters from the verified Research Plant Rev B model workspace.
% Constructs a three-state linearization with UNSATURATED actuator lag
% and first-order speed measurement lag. Saturation is retained in the
% nonlinear Simulink plant for later closed-loop verification.
%
% State deviations x = [rotor speed rad/s; actual pitch deg;
%                        filtered speed rad/s].
% Inputs: [commanded pitch deviation deg; wind-speed deviation m/s].
%
% This is a LOCAL model, not a replacement for nonlinear Simulink.

clc;
mdl = 'WIND_PITCH_ResearchPlant_RevB_Fixed_Auto';
assert(isfile([mdl '.slx']) || bdIsLoaded(mdl), ...
    'Open/build the verified Research Plant Rev B model first.');
load_system(mdl);
mws = get_param(mdl,'ModelWorkspace');

% Read the SAME parameters and aerodynamic lookup table used by Simulink.
Cq = getVariable(mws,'Cq');
TSR = getVariable(mws,'TSR');
pitch_deg = getVariable(mws,'pitch_deg');
R = getVariable(mws,'R');
rho = getVariable(mws,'rho');
N = getVariable(mws,'N');
J = getVariable(mws,'J_eq_LSS');
omega0 = getVariable(mws,'omega_rated');
beta0 = getVariable(mws,'beta_eq');
U0 = getVariable(mws,'U_initial');
Pmech = getVariable(mws,'P_mech_rated_W');
TgenHSS = getVariable(mws,'T_gen_rated_HSS');
tau_act = getVariable(mws,'tau_act_s');
tau_meas = getVariable(mws,'tau_meas_s');
gen_mode = getVariable(mws,'generator_mode');
TgenMax = getVariable(mws,'T_gen_max_HSS');
omegaGuard = getVariable(mws,'omega_guard_gen_rad_s');

assert(gen_mode == 1, ...
    'This linearization assumes the constant-mechanical-power generator mode.');
assert(N*omega0 > omegaGuard && Pmech/(N*omega0) < TgenMax, ...
    'Generator guard or torque cap active: revise local linearization.');
assert(omega0*R/U0 > min(TSR) && omega0*R/U0 < max(TSR), ...
    'Operating TSR is outside interpolation domain.');
assert(beta0 > min(pitch_deg) && beta0 < max(pitch_deg), ...
    'Operating pitch is outside interpolation domain.');

% Aerodynamic torque with pitch in DEGREES and speed in rad/s.
Ta = @(omega,beta,U) 0.5*rho*pi*R^3*U.^2 .* ...
    interp2(pitch_deg,TSR,Cq,beta,omega.*R./U,'linear');

% Independent rated-condition torque equilibrium check.
Ta0 = Ta(omega0,beta0,U0);
Tgen0_LSS = N*TgenHSS;
residual = Ta0-Tgen0_LSS;
assert(abs(residual)<1.0, 'Steady operating point is not balanced.');
assert(abs(Pmech/omega0-Tgen0_LSS)<1.0, ...
    'Generator power setpoint inconsistent with rated torque.');

% Centered numerical derivatives. Perturbations remain in local LUT cells.
dO = 1e-3;  % rotor speed [rad/s]
dB = 0.05;  % collective pitch [deg]
dU = 0.02;  % wind [m/s]
dTa_dO = (Ta(omega0+dO,beta0,U0)-Ta(omega0-dO,beta0,U0))/(2*dO);
dTa_dB = (Ta(omega0,beta0+dB,U0)-Ta(omega0,beta0-dB,U0))/(2*dB);
dTa_dU = (Ta(omega0,beta0,U0+dU)-Ta(omega0,beta0,U0-dU))/(2*dU);

% Recheck derivatives at half the finite-difference increments.
dO2 = dO/2; dB2 = dB/2; dU2 = dU/2;
dTa_dO2 = (Ta(omega0+dO2,beta0,U0)-Ta(omega0-dO2,beta0,U0))/(2*dO2);
dTa_dB2 = (Ta(omega0,beta0+dB2,U0)-Ta(omega0,beta0-dB2,U0))/(2*dB2);
dTa_dU2 = (Ta(omega0,beta0,U0+dU2)-Ta(omega0,beta0,U0-dU2))/(2*dU2);
relDiff = abs([dTa_dO-dTa_dO2,dTa_dB-dTa_dB2,dTa_dU-dTa_dU2]) ./ ...
    max(abs([dTa_dO2,dTa_dB2,dTa_dU2]),1);
assert(all(relDiff<0.01), 'Local derivatives are sensitive to perturbation size.');

% For constant generator mechanical power, resisting torque is Pmech/omega.
% d(-Pmech/omega)/domega = +Pmech/omega^2.
a = (dTa_dO + Pmech/omega0^2)/J;   % [1/s]
b = dTa_dB/J;                       % [rad/s^2 per deg]
d = dTa_dU/J;                       % [rad/s^2 per m/s]
assert(a<0 && b<0 && d>0, 'Unexpected local dynamics: investigate.');

% 3-state small-signal plant, including actuator and measurement lag.
% x = [delta_omega; delta_beta; delta_omega_filtered]
% u = [delta_beta_command; delta_U]
A = [a, b, 0;
     0, -1/tau_act, 0;
     1/tau_meas, 0, -1/tau_meas];
B = [0, d;
     1/tau_act, 0;
     0, 0];
C = [0, 0, 1];    % filtered speed in rad/s
D = [0, 0];

% Control System Toolbox is available in your MATLAB Online environment.
plant_3state = ss(A,B,C,D);
plant_3state.InputName = {'pitch_command_deg','wind_speed_mps'};
plant_3state.OutputName = {'filtered_rotor_speed_rad_s'};
poles = eig(A);

fprintf('\n--- WIND-PITCH PHASE 3A | 15 m/s LOCAL MODEL ---\n');
fprintf('Equilibrium pitch: %.6f deg\n',beta0);
fprintf('Rated rotor speed: %.6f rad/s\n',omega0);
fprintf('Equilibrium torque residual: %.7g N*m\n',residual);
fprintf('dTa/dOmega: %.3f N*m/(rad/s)\n',dTa_dO);
fprintf('dTa/dBeta: %.3f N*m/deg\n',dTa_dB);
fprintf('dTa/dWind: %.3f N*m/(m/s)\n',dTa_dU);
fprintf('a = %.8f 1/s\n',a);
fprintf('b = %.8f (rad/s^2)/deg\n',b);
fprintf('d = %.8f (rad/s^2)/(m/s)\n',d);
fprintf('Finite-difference relative changes: %.4g, %.4g, %.4g\n',relDiff);
fprintf('Local 3-state poles [1/s]: ');
fprintf(' %.6f', sort(poles)); fprintf('\n');
fprintf('Limits NOT represented by local model: angle/rate saturation.\n');

save('WIND_PITCH_LinearModel_15ms.mat', 'a','b','d', ...
    'A','B','C','D','plant_3state','poles','omega0','beta0','U0', ...
    'tau_act','tau_meas','dTa_dO','dTa_dB','dTa_dU', ...
    'residual','relDiff','mdl');
fprintf('PHASE 3A: LOCAL MODEL CONSTRUCTED AND SAVED.\n');
fprintf('Next verification: compare local model against small nonlinear Simulink disturbances.\n');
