
%% WIND-PITCH | Research Plant Rev B
% Generator and speed measurement verification

clc;

mdl = 'WIND_PITCH_ResearchPlant_RevB_Fixed_Auto';

out = sim(mdl);

% Retrieve logged signals
speed = out.get('WIND_PITCH_rotor_rpm');

power = out.get( ...
    'WIND_PITCH_generator_electric_power_W');

omega_meas = out.get( ...
    'WIND_PITCH_omega_measured_rad_s');

% Convert and calculate
rpm = squeeze(speed.Data);
Pe = squeeze(power.Data);
omega_f = squeeze(omega_meas.Data);

measured_rpm = omega_f*60/(2*pi);

fprintf('\n--- WIND-PITCH REV B CHECK ---\n');

fprintf('Initial rotor speed: %.5f rpm\n', ...
    rpm(1));

fprintf('Final rotor speed: %.5f rpm\n', ...
    rpm(end));

fprintf('Peak rotor speed: %.5f rpm\n', ...
    max(rpm));

fprintf('Final measured speed: %.5f rpm\n', ...
    measured_rpm(end));

fprintf('Final electrical power: %.5f MW\n', ...
    Pe(end)/1e6);

fprintf('Maximum power deviation: %.5f kW\n', ...
    max(abs(Pe-5e6))/1e3);



%% WIND-PITCH | REV B POWER CONSISTENCY AUDIT

clc;

mdl = 'WIND_PITCH_ResearchPlant_RevB_Fixed_Auto';

out = sim(mdl);

% Logged Simulink signals
speed = out.get('WIND_PITCH_rotor_rpm');

torque = out.get('WIND_PITCH_gen_torque_HSS_Nm');

power = out.get( ...
    'WIND_PITCH_generator_electric_power_W');

% Reference parameters
N = 97;
eta_gen = 0.944;

% Use power-signal time base
t = power.Time;

% Interpolate signals onto common time base
rpm_ts = resample(speed,t);
torque_ts = resample(torque,t);

omega_r = squeeze(rpm_ts.Data)*2*pi/60;
T_gen = squeeze(torque_ts.Data);
P_logged = squeeze(power.Data);

% Independent mechanical/electrical power calculation
P_calculated = eta_gen .* T_gen .* N .* omega_r;

% Power residual
residual = P_logged - P_calculated;

max_error_W = max(abs(residual));
relative_error_pct = ...
    100*max_error_W/max(abs(P_logged));

fprintf('\n--- REV B POWER AUDIT ---\n');
fprintf('Maximum power residual: %.6f W\n', ...
    max_error_W);
fprintf('Relative error: %.8f %%\n', ...
    relative_error_pct);

% Preliminary numerical acceptance threshold
assert(relative_error_pct < 0.01, ...
    'Generator power consistency check FAILED.');

fprintf('\nREV B POWER AUDIT: PASSED\n');
