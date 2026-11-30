%% WIND-PITCH | Phase 3C - Preliminary fixed-gain PI design
% Purpose: Derive physically justified starting gains at the 15 m/s
% equilibrium, then check local CLOSED-LOOP pole locations including
% pitch-actuator lag and measurement-filter lag.
%
% No Control System Toolbox required.  This does NOT validate a controller,
% assess saturation, or claim acceptable turbine overspeed.
%
% Conventions:
%   e = measured rotor speed - rated rotor speed [rad/s]
%   pitch_command_deg = beta_eq_deg + Kp*e + Ki*integral(e dt)
%   Positive Kp and Ki: overspeed => increased pitch (toward feather).
%
% Required file (Phase 3A): WIND_PITCH_LinearModel_15ms.mat

clearvars; clc;

file = 'WIND_PITCH_LinearModel_15ms.mat';
assert(isfile(file), 'Phase 3A MAT file not found in current folder.');
s = load(file);
assert(isfield(s,'a') && isfield(s,'b'), ...
    'The Phase 3A file must contain the rotor coefficients a and b.');
a = double(s.a);       % [1/s]
b = double(s.b);       % [(rad/s^2)/deg]
assert(isscalar(a) && isfinite(a) && ...
       isscalar(b) && isfinite(b) && b < 0, ...
       'Invalid local coefficients or unexpected pitch sign.');

% Assumed dynamics from Research Plant Rev B.  These are hypothetical
% sensitivity parameters, NOT measured hardware time constants.
tau_act = 0.30;         % pitch-actuator time constant [s]
tau_meas = 0.20;        % rotor-speed measurement filter [s]
if isfield(s,'tau_act'), tau_act = double(s.tau_act); end
if isfield(s,'tau_meas'), tau_meas = double(s.tau_meas); end
assert(isscalar(tau_act) && tau_act > 0 && ...
       isscalar(tau_meas) && tau_meas > 0, ...
       'Invalid actuator/filter time constants.');

% Explicit preliminary design target for the idealized two-state plant
% (NOT yet an industry acceptance requirement):
zeta_target = 0.90;     % desired damping ratio [-]
wn_target = 0.20;       % desired natural frequency [rad/s]

% Ideal-loop characteristic polynomial:
%  s^2 - (a+b*Kp)*s - b*Ki = 0
% Match to s^2 + 2*zeta*wn*s + wn^2.
Kp = (-2*zeta_target*wn_target - a)/b;  % [deg/(rad/s)]
Ki = -(wn_target^2)/b;                  % [deg/rad]
assert(Kp > 0 && Ki > 0, ...
    'Unexpected PI gain signs; review the plant/error conventions.');

% Realistic local four-state model, still UNSATURATED:
% x = [delta_omega_r_rad_s; delta_beta_actual_deg; ...
%      delta_omega_filtered_rad_s; integral_e_rad].
% The generator strategy is already incorporated in coefficient a.
Acl = [ a,              b,              0,                0; ...
        0,       -1/tau_act,     Kp/tau_act,       Ki/tau_act; ...
        1/tau_meas,      0,       -1/tau_meas,              0; ...
        0,              0,              1,                0 ];

closed_loop_poles = eig(Acl);
locally_stable = all(real(closed_loop_poles) < 0);

% Conversion ONLY if the final Simulink PI uses rpm-based error instead.
% Never use these rpm gains with an error signal expressed in rad/s.
rad_s_per_rpm = 2*pi/60;
Kp_per_rpm = Kp*rad_s_per_rpm;  % [deg/rpm]
Ki_per_rpm = Ki*rad_s_per_rpm;  % [deg/(rpm*s)]

fprintf('\n=== WIND-PITCH | PHASE 3C PRELIMINARY PI DESIGN ===\n');
fprintf('a = %.8f 1/s; b = %.8f (rad/s^2)/deg\n',a,b);
fprintf('Actuator tau = %.3f s; measurement tau = %.3f s\n', ...
    tau_act,tau_meas);
fprintf('Ideal target: zeta = %.2f, wn = %.3f rad/s\n', ...
    zeta_target,wn_target);
fprintf('PI error sign: measured minus rated speed\n');
fprintf('PI gains for RAD/S speed error:\n');
fprintf('  Kp = %.8f deg/(rad/s)\n',Kp);
fprintf('  Ki = %.8f deg/rad\n',Ki);
fprintf('Equivalent PI gains for RPM speed error:\n');
fprintf('  Kp_rpm = %.8f deg/rpm\n',Kp_per_rpm);
fprintf('  Ki_rpm = %.8f deg/(rpm*s)\n',Ki_per_rpm);
fprintf('Four-state UNSATURATED local closed-loop poles [1/s]:\n');
disp(closed_loop_poles);
if ~locally_stable
    error('Local closed-loop dynamics unstable: do not integrate PI into Simulink.');
end
fprintf('PHASE 3C LOCAL POLE CHECK: PASSED\n');
fprintf('NOT YET VERIFIED: nonlinear response, rate/angle limits, anti-windup.\n');

save('WIND_PITCH_Phase3C_PI_Seed_15ms.mat', ...
     'Kp','Ki','Kp_per_rpm','Ki_per_rpm','a','b', ...
     'tau_act','tau_meas','zeta_target','wn_target', ...
     'Acl','closed_loop_poles','locally_stable');
fprintf('Saved: WIND_PITCH_Phase3C_PI_Seed_15ms.mat\n');
