
%% WIND-PITCH | PHASE 1C
% NREL 5-MW Wind Turbine
% Above-Rated Steady-State Operating Point
%
% Objective:
% Determine the collective blade pitch angle required
% to maintain rated rotor speed at U = 15 m/s.
%
% Model assumptions:
% - Rigid equivalent drivetrain
% - Ideal, lossless gearbox
% - Constant rated generator torque
% - Uniform rotor-effective wind
% - Collective pitch
%
% Aerodynamic source:
% NREL 5-MW ROSCO Cp/Ct/Cq performance table

clc;
clear;
close all;

%% 1. LOAD REFERENCE PARAMETERS

run('WIND_PITCH_Parameters.m');

assert(isfile('WIND_PITCH_AeroData_v01.mat'), ...
    'Aerodynamic data file not found.');

load('WIND_PITCH_AeroData_v01.mat', ...
    'Cq', 'TSR', 'pitch_deg');

fprintf('\n========================================\n');
fprintf(' WIND-PITCH | PHASE 1C\n');
fprintf(' ABOVE-RATED OPERATING POINT\n');
fprintf('========================================\n');

%% 2. PHYSICAL PARAMETERS

rho = 1.225;          % Air density [kg/m^3]
R = 63;               % Rotor radius [m]
U = 15;               % Wind speed [m/s]

omega_r = omega_rated;  % Rated rotor speed [rad/s]

%% 3. TIP-SPEED RATIO

lambda = omega_r * R / U;

fprintf('\n--- OPERATING CONDITIONS ---\n');
fprintf('Wind speed: %.3f m/s\n', U);
fprintf('Rotor speed: %.3f rpm\n', omega_rated_rpm);
fprintf('Tip-speed ratio: %.6f\n', lambda);

%% 4. GENERATOR TORQUE BALANCE

% Convert high-speed-shaft generator torque
% into low-speed-shaft resisting torque.

T_generator_LSS = N * T_gen_rated_HSS;

% Aerodynamic torque must equal generator
% resisting torque at steady equilibrium.

T_aero_required = T_generator_LSS;

%% 5. REQUIRED AERODYNAMIC TORQUE COEFFICIENT

Cq_required = T_aero_required / ...
    (0.5 * rho * pi * R^3 * U^2);

fprintf('\n--- TORQUE REQUIREMENTS ---\n');
fprintf('Generator torque HSS: %.3f N*m\n', ...
    T_gen_rated_HSS);
fprintf('Generator torque LSS: %.3f N*m\n', ...
    T_generator_LSS);
fprintf('Required Cq: %.8f\n', Cq_required);

%% 6. VERIFY LOOKUP TABLE LIMITS

assert(isequal(size(Cq), ...
    [numel(TSR), numel(pitch_deg)]), ...
    'Cq table dimensions are inconsistent.');

assert(all(isfinite(Cq(:))), ...
    'Non-finite values in Cq table.');

assert(lambda >= min(TSR) && lambda <= max(TSR), ...
    'Operating TSR is outside the reference table.');

assert(all(diff(TSR) > 0) && ...
       all(diff(pitch_deg) > 0), ...
       'Lookup table axes must increase.');

%% 7. INTERPOLATE AERODYNAMIC COEFFICIENT

Cq_at_pitch = @(beta) interp2( ...
    pitch_deg, TSR, Cq, beta, lambda, 'linear');

% Check that the selected pitch interval
% brackets the required torque coefficient.

beta_low = 10;
beta_high = 11;

f_low = Cq_at_pitch(beta_low) - Cq_required;
f_high = Cq_at_pitch(beta_high) - Cq_required;

assert(f_low * f_high <= 0, ...
    'Pitch interval does not bracket equilibrium.');

%% 8. SOLVE FOR EQUILIBRIUM PITCH

beta_eq = fzero( ...
    @(beta) Cq_at_pitch(beta) - Cq_required, ...
    [beta_low, beta_high]);

Cq_eq = Cq_at_pitch(beta_eq);

%% 9. INDEPENDENT TORQUE VERIFICATION

T_aero = 0.5 * rho * pi * R^3 * U^2 * Cq_eq;

torque_residual = T_aero - T_generator_LSS;

rotor_acceleration = torque_residual / J_eq_LSS;

%% 10. POWER CONSISTENCY

P_aero = T_aero * omega_r;

P_generator_mech = ...
    T_gen_rated_HSS * N * omega_r;

P_generator_elec = eta_gen * P_generator_mech;

power_residual = P_aero - P_generator_mech;

%% 11. DISPLAY RESULTS

fprintf('\n--- EQUILIBRIUM RESULTS ---\n');
fprintf('Equilibrium pitch: %.6f deg\n', beta_eq);
fprintf('Interpolated Cq: %.8f\n', Cq_eq);
fprintf('Aerodynamic torque: %.3f N*m\n', T_aero);
fprintf('Generator torque LSS: %.3f N*m\n', ...
    T_generator_LSS);
fprintf('Torque residual: %.8f N*m\n', ...
    torque_residual);
fprintf('Rotor acceleration: %.12f rad/s^2\n', ...
    rotor_acceleration);

fprintf('\n--- ENERGY CONSISTENCY ---\n');
fprintf('Aerodynamic power: %.6f MW\n', ...
    P_aero/1e6);
fprintf('Generator mechanical power: %.6f MW\n', ...
    P_generator_mech/1e6);
fprintf('Generator electrical power: %.6f MW\n', ...
    P_generator_elec/1e6);
fprintf('Mechanical power residual: %.6f W\n', ...
    power_residual);

%% 12. ENGINEERING ACCEPTANCE CHECKS

torque_tolerance = 1.0;   % N*m
power_tolerance = 2.0;    % W

assert(abs(torque_residual) < torque_tolerance, ...
    'Torque equilibrium verification FAILED.');

assert(abs(power_residual) < power_tolerance, ...
    'Power consistency verification FAILED.');

fprintf('\n========================================\n');
fprintf(' PHASE 1C VERIFICATION: PASSED\n');
fprintf('========================================\n');

%% 13. PLOT EQUILIBRIUM

beta_plot = linspace(0,20,201);

Cq_plot = arrayfun(Cq_at_pitch,beta_plot);

figure('Name','WIND-PITCH Operating Point');

plot(beta_plot,Cq_plot,'LineWidth',1.8);
hold on;

yline(Cq_required,'--','Required Cq');

plot(beta_eq,Cq_eq,'o', ...
    'MarkerSize',8,'LineWidth',1.8);

xlabel('Collective blade pitch [deg]');
ylabel('Aerodynamic torque coefficient Cq [-]');
title('NREL 5-MW | Equilibrium at 15 m/s');
grid on;

legend('Aerodynamic Cq', ...
       'Required Cq', ...
       'Equilibrium','Location','best');

%% 14. SAVE RESULTS

save('WIND_PITCH_OperatingPoint_15ms.mat', ...
    'U','lambda','beta_eq','Cq_eq', ...
    'T_aero','T_generator_LSS', ...
    'torque_residual','rotor_acceleration', ...
    'P_aero','P_generator_mech', ...
    'P_generator_elec');

fprintf('\nOperating-point results saved.\n');

