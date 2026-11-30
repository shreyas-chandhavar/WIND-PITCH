%% WIND-PITCH | PHASE 3B - CORRECTED SIMULATION OVERRIDES
% Independent small-disturbance comparison:
% 15.00 -> 15.05 m/s wind step at t = 2 s,
% pitch command held at its 15 m/s equilibrium.
%
% Comparison: the local rotor-speed differential equation solved
% analytically versus the nonlinear Simulink Research Plant Rev B.
%
% Uses the existing editable Simulink plant. It DOES NOT modify or
% overwrite the model because all test inputs are simulation overrides.
%
% Prerequisites:
%   WIND_PITCH_ResearchPlant_RevB_Fixed_Auto.slx
%   WIND_PITCH_LinearModel_15ms.mat  (from Phase 3A)
%   Existing plant parameters/aerodynamic table in model/workspace.
%
% NOTE: This is numerical model-to-model verification, NOT field validation.
% FIX: one parameter per setBlockParameter() call; use model workspace beta_eq.

clc;

mdl = 'WIND_PITCH_ResearchPlant_RevB_Fixed_Auto';
linFile = 'WIND_PITCH_LinearModel_15ms.mat';
assert(isfile([mdl '.slx']), 'Simulink model .slx not found in current folder.');
assert(isfile(linFile), 'Phase 3A linear-model MAT file not found.');

linearModel = load(linFile,'a','d');
a = double(linearModel.a); % [1/s]
d = double(linearModel.d); % [(rad/s^2)/(m/s)]
assert(isscalar(a) && isfinite(a) && a < 0, 'Unexpected local a coefficient.');
assert(isscalar(d) && isfinite(d) && d > 0, 'Unexpected local d coefficient.');

U_before = 15.00;   % m/s: previously verified equilibrium
U_after  = 15.05;   % m/s: deliberately small validation disturbance
t_step   = 2.00;    % s
ratedRPM = 12.10;   % rpm: equilibrium rotor speed
stopTime = 10.00;   % s

load_system(mdl);
windBlock = [mdl '/Wind_Step_mps'];
assert(strcmp(get_param(windBlock,'BlockType'),'Step'), ...
    'The expected Wind_Step_mps block is not a Step block.');

% Check the pitch-command test remains a constant-command trajectory.
% For this comparison the reference pitch must NOT change.
pitchBlock = [mdl '/Pitch_Command_Step_deg'];
assert(strcmp(get_param(pitchBlock,'BlockType'),'Step'), ...
    'Expected Pitch_Command_Step_deg Step block not found.');

% Simulink.SimulationInput overrides only this run. Saved model is unchanged.
simIn = Simulink.SimulationInput(mdl);
% SimulationInput.setBlockParameter accepts one block path and one
% parameter name/value pair per call. Avoid grouped name/value pairs here.
simIn = simIn.setBlockParameter(windBlock, ...
    'Before', num2str(U_before,17));
simIn = simIn.setBlockParameter(windBlock, ...
    'After', num2str(U_after,17));
simIn = simIn.setBlockParameter(windBlock, ...
    'Time', num2str(t_step,17));
simIn = simIn.setModelParameter( ...
    'StopTime',num2str(stopTime), ...
    'Solver','ode45', ...
    'MaxStep','0.02', ...
    'RelTol','1e-7', ...
    'AbsTol','1e-9');

% Keep both values of pitch command equal, using the equilibrium
% defined in the saved Simulink MODEL WORKSPACE (not the base workspace).
% This avoids dependence on which MATLAB scripts the user ran previously.
mws = get_param(mdl,'ModelWorkspace');
beta_fixed = double(evalin(mws,'beta_eq'));
assert(isscalar(beta_fixed) && isfinite(beta_fixed), ...
    'The model workspace equilibrium pitch is invalid.');
% Use separate override calls for each parameter.
simIn = simIn.setBlockParameter(pitchBlock, ...
    'Before', num2str(beta_fixed,17));
simIn = simIn.setBlockParameter(pitchBlock, ...
    'After', num2str(beta_fixed,17));
simIn = simIn.setBlockParameter(pitchBlock, ...
    'Time', num2str(t_step,17));

out = sim(simIn);

% Nonlinear rotor speed logged by the existing Simulink model.
speedTS = out.get('WIND_PITCH_rotor_rpm');
assert(isa(speedTS,'timeseries'), 'Expected a timeseries rotor-speed log.');
t = double(speedTS.Time(:));
rpm_nonlinear = double(squeeze(speedTS.Data));
rpm_nonlinear = rpm_nonlinear(:);
assert(numel(t) == numel(rpm_nonlinear), 'Logged time and rotor speed sizes differ.');
assert(all(isfinite(rpm_nonlinear)), 'Non-finite rotor speed in simulation.');

% Analytical solution of the LOCAL speed model:
% deltaOmega_dot = a*deltaOmega + d*deltaU, deltaOmega(t_step)=0
% for a constant wind perturbation and fixed pitch.
deltaU = U_after - U_before;
tau = max(t-t_step,0);
deltaOmega_linear = (d*deltaU/a).*(exp(a*tau)-1); % rad/s
rpm_linear = ratedRPM + deltaOmega_linear*60/(2*pi);

% Compare actual speed *change*, not the 12.1 rpm baseline magnitude.
after = t >= t_step;
dev_nonlinear = rpm_nonlinear(after)-ratedRPM;
max_change = max(abs(dev_nonlinear));
max_error = max(abs(rpm_nonlinear(after)-rpm_linear(after)));
rel_error_pct = 100*max_error/max(max_change,eps);

fprintf('\n--- WIND-PITCH PHASE 3B | LOCAL vs NONLINEAR ---\n');
fprintf('Wind step: %.3f -> %.3f m/s at %.2f s\n', U_before,U_after,t_step);
fprintf('Pitch command held at %.6f deg\n', beta_fixed);
fprintf('Local a = %.8f 1/s; d = %.8f (rad/s^2)/(m/s)\n',a,d);
fprintf('Nonlinear final speed: %.8f rpm\n',rpm_nonlinear(end));
fprintf('Linear final speed:    %.8f rpm\n',rpm_linear(end));
fprintf('Maximum absolute error: %.8f rpm\n',max_error);
fprintf('Error relative to simulated speed change: %.4f %%\n',rel_error_pct);

figure('Name','WIND-PITCH Phase 3B: Small Disturbance Verification');
plot(t,rpm_nonlinear,'LineWidth',1.7);
hold on;
plot(t,rpm_linear,'--','LineWidth',1.7);
xlabel('Time [s]'); ylabel('Rotor speed [rpm]');
title('15.00 to 15.05 m/s: Nonlinear Simulink vs Local Linear Prediction');
legend('Nonlinear Simulink','Local linear model','Location','best');
grid on;

save('WIND_PITCH_Phase3B_Verification.mat', ...
    't','rpm_nonlinear','rpm_linear','max_error','rel_error_pct', ...
    'U_before','U_after','t_step','beta_fixed','a','d');

% Preliminary, transparent numerical verification gate.
if rel_error_pct < 1.0
    fprintf('PHASE 3B CHECK: PASSED (error < 1%% of speed excursion)\n');
else
    fprintf('PHASE 3B CHECK: REQUIRES INVESTIGATION (error >= 1%%)\n');
end
