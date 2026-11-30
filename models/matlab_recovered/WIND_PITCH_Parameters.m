
%% WIND-PITCH | Phase 1A
% NREL 5-MW drivetrain reference parameters
% Sources: NREL/TP-500-38060 and Jonkman clarification

clear; clc;

% Gearbox
N = 97;

% Inertia [kg*m^2]
J_rotor_LSS = 38759228;
J_gen_HSS   = 534.116;

% Equivalent low-speed-shaft inertia
J_eq_LSS = J_rotor_LSS + N^2*J_gen_HSS;

% Rated rotational speed
omega_rated_rpm = 12.1;
omega_rated = omega_rated_rpm*2*pi/60;

% Generator parameters
T_gen_rated_HSS = 43093.55;  % N*m
eta_gen = 0.944;

% Required aerodynamic torque at equilibrium
% Assumption: ideal lossless gearbox
T_aero_balance_LSS = N*T_gen_rated_HSS;

% Mechanical and electrical power checks
P_mech = T_gen_rated_HSS*N*omega_rated;
P_elec = eta_gen*P_mech;

fprintf('\n--- WIND-PITCH PHASE 1A ---\n');
fprintf('Equivalent inertia: %.3f kg*m^2\n',J_eq_LSS);
fprintf('Rotor speed: %.6f rad/s\n',omega_rated);
fprintf('Generator speed: %.2f rpm\n',N*omega_rated_rpm);
fprintf('LSS resisting torque: %.2f N*m\n',T_aero_balance_LSS);
fprintf('Mechanical power: %.6f MW\n',P_mech/1e6);
fprintf('Electrical power: %.6f MW\n',P_elec/1e6);
fprintf('Net torque: %.6f N*m\n', ...
    T_aero_balance_LSS-N*T_gen_rated_HSS);
