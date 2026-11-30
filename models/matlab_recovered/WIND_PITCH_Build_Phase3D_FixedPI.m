%% WIND-PITCH | Phase 3D: Fixed-Gain PI Closed-Loop Baseline
% Produces a NEW editable .slx copy of the verified Research Plant Rev B.
% Uses MATLAB + core Simulink only. No Control System Toolbox necessary.
%
% Inputs (in same MATLAB Drive folder):
%   WIND_PITCH_ResearchPlant_RevB_Fixed_Auto.slx
%   WIND_PITCH_Phase3C_PI_Seed_15ms.mat
%
% PHYSICAL SETUP:
%   Rotor speed error = filtered low-speed rotor omega - rated omega [rad/s]
%   Commanded pitch [deg] = beta_eq + Kp*error + Ki*integral(error dt)
%   Actuator already limits command angle, actual angle and pitch rate.
%   Wind: uniform step 15.0 -> 15.5 m/s at t = 2 s.
%   Generator: Region 3, constant mechanical power (existing plant setting).
%
% Not yet validated: full-load control, protection, aeroelastic loads,
% turbine-specific hardware, anti-windup, industrial acceptance limits.

clc;
fprintf('\n=== WIND-PITCH | PHASE 3D: FIXED-GAIN PI BASELINE ===\n');

%% 1. Verify the two required inputs
sourceModel = 'WIND_PITCH_ResearchPlant_RevB_Fixed_Auto';
seedFile = 'WIND_PITCH_Phase3C_PI_Seed_15ms.mat';
assert(isfile([sourceModel '.slx']), ...
    'Rev B .slx is missing from the current MATLAB Drive folder.');
assert(isfile(seedFile), ...
    'PI seed .mat is missing. Run Phase 3C first.');

seed = load(seedFile,'Kp','Ki','a','b','tau_act','tau_meas','closed_loop_poles');
assert(isfinite(seed.Kp) && isfinite(seed.Ki) && ...
       isscalar(seed.Kp) && isscalar(seed.Ki) && ...
       seed.Kp>0 && seed.Ki>0, 'Invalid PI seed gains.');
assert(all(real(seed.closed_loop_poles)<0), ...
    'PI seed does not pass the local closed-loop pole check.');
load_system(sourceModel);

% Read the physical values stored in the existing self-contained model.
srcWS = get_param(sourceModel,'ModelWorkspace');
beta_eq = evalin(srcWS,'beta_eq');
refOmega = evalin(srcWS,'omega_rated');
tauA = evalin(srcWS,'tau_act_s');
tauF = evalin(srcWS,'tau_meas_s');
rateLimit = evalin(srcWS,'pitch_max_rate_deg_s');
windInitial = evalin(srcWS,'U_initial');
windFinal = evalin(srcWS,'U_final');
windStep = evalin(srcWS,'wind_step_time');
mode = evalin(srcWS,'generator_mode');
assert(abs(tauA-seed.tau_act)<1e-10 && ...
       abs(tauF-seed.tau_meas)<1e-10, ...
       'Actuator/filter parameters differ from the PI linear model.');
assert(mode==1, 'This baseline expects Region 3 constant-power generator mode.');
assert(abs(windInitial-15)<1e-10 && abs(windFinal-15.5)<1e-10, ...
       'Unexpected wind disturbance in source model.');
assert(abs(windStep-2)<1e-10, 'Unexpected wind step time.');

% Explicitly preserve the source model and any previous PI studies.
baseName = 'WIND_PITCH_Phase3D_FixedPI_Auto';
mdl = baseName;
kcopy = 1;
while isfile([mdl '.slx']) || bdIsLoaded(mdl)
    mdl = sprintf('%s_%02d',baseName,kcopy);
    kcopy = kcopy+1;
end
save_system(sourceModel,[mdl '.slx']);
load_system(mdl);

%% 2. Add PI gains to copied model workspace
mws = get_param(mdl,'ModelWorkspace');
assignin(mws,'Kp_PI',seed.Kp);
assignin(mws,'Ki_PI',seed.Ki);
set_param(mdl,'StopTime','40','Solver','ode45', ...
    'MaxStep','0.05','RelTol','1e-7','AbsTol','1e-9', ...
    'ReturnWorkspaceOutputs','on');

% The original Step drives the actuator, command scope and command logger.
% Delete it in the COPY only, leaving those three destination ports free.
assert(getSimulinkBlockHandle([mdl '/Pitch_Command_Step_deg'])~=-1, ...
    'Original pitch Step block not found; check the Rev B source model.');
% Explicitly free its three destination ports before attaching new PI
% connections. This prevents the 'destination already connected' error.
oldTargets = {'Collective_Pitch_Actuator',1; ...
              'Pitch_Overlay_Mux',1; ...
              'Pitch_Command_Log',1};
for j = 1:size(oldTargets,1)
    pth = [mdl '/' oldTargets{j,1}];
    ports = get_param(pth,'PortHandles');
    oldLine = get_param(ports.Inport(oldTargets{j,2}),'Line');
    if oldLine ~= -1
        delete_line(oldLine);
    end
end
delete_block([mdl '/Pitch_Command_Step_deg']);

%% 3. Build PI as an inspectable subsystem
piSys = [mdl '/Fixed_PI_No_AntiWindup'];
add_block('simulink/Ports & Subsystems/Subsystem',piSys, ...
    'Position',[85 910 345 1105]);
% Remove standard placeholder ports before creating the new interface.
inside = find_system(piSys,'SearchDepth',1,'Type','Block');
for k = 1:numel(inside)
    if ~strcmp(inside{k},piSys)
        delete_block(inside{k});
    end
end

add_block('simulink/Ports & Subsystems/In1',[piSys '/Measured_Omega_rad_s'], ...
    'Position',[30 125 60 145],'Port','1');
add_block('simulink/Sources/Constant',[piSys '/Rated_Omega_rad_s'], ...
    'Position',[30 215 110 245],'Value','omega_rated');
add_block('simulink/Math Operations/Sum',[piSys '/Speed_Error_meas_minus_rated'], ...
    'Position',[160 145 200 200],'Inputs','+-');

add_block('simulink/Math Operations/Gain',[piSys '/Kp_degrees_per_rad_s'], ...
    'Position',[280 95 385 140],'Gain','Kp_PI');
add_block('simulink/Continuous/Integrator',[piSys '/Integral_of_Error_rad'], ...
    'Position',[280 230 320 270],'InitialCondition','0');
add_block('simulink/Math Operations/Gain',[piSys '/Ki_degrees_per_rad'], ...
    'Position',[385 230 490 270],'Gain','Ki_PI');
add_block('simulink/Math Operations/Sum',[piSys '/PI_Correction_Sum'], ...
    'Position',[565 148 600 198],'Inputs','++');
add_block('simulink/Sources/Constant',[piSys '/Equilibrium_Pitch_deg'], ...
    'Position',[565 255 650 285],'Value','beta_eq');
add_block('simulink/Math Operations/Sum',[piSys '/Add_Equilibrium_Bias'], ...
    'Position',[720 150 755 205],'Inputs','++');
add_block('simulink/Ports & Subsystems/Out1',[piSys '/Pitch_Command_deg'], ...
    'Position',[860 166 890 186],'Port','1');
add_block('simulink/Ports & Subsystems/Out1',[piSys '/Speed_Error_rad_s'], ...
    'Position',[860 330 890 350],'Port','2');
add_block('simulink/Ports & Subsystems/Out1',[piSys '/Integral_Error_rad'], ...
    'Position',[860 425 890 445],'Port','3');
add_block('simulink/Ports & Subsystems/Out1',[piSys '/PI_Correction_deg'], ...
    'Position',[860 520 890 540],'Port','4');

% Internal signal connections (each destination receives exactly one line).
add_line(piSys,'Measured_Omega_rad_s/1', ...
    'Speed_Error_meas_minus_rated/1','autorouting','smart');
add_line(piSys,'Rated_Omega_rad_s/1', ...
    'Speed_Error_meas_minus_rated/2','autorouting','smart');
add_line(piSys,'Speed_Error_meas_minus_rated/1', ...
    'Kp_degrees_per_rad_s/1','autorouting','smart');
add_line(piSys,'Speed_Error_meas_minus_rated/1', ...
    'Integral_of_Error_rad/1','autorouting','smart');
add_line(piSys,'Integral_of_Error_rad/1', ...
    'Ki_degrees_per_rad/1','autorouting','smart');
add_line(piSys,'Kp_degrees_per_rad_s/1', ...
    'PI_Correction_Sum/1','autorouting','smart');
add_line(piSys,'Ki_degrees_per_rad/1', ...
    'PI_Correction_Sum/2','autorouting','smart');
add_line(piSys,'PI_Correction_Sum/1', ...
    'Add_Equilibrium_Bias/1','autorouting','smart');
add_line(piSys,'Equilibrium_Pitch_deg/1', ...
    'Add_Equilibrium_Bias/2','autorouting','smart');
add_line(piSys,'Add_Equilibrium_Bias/1', ...
    'Pitch_Command_deg/1','autorouting','smart');
add_line(piSys,'Speed_Error_meas_minus_rated/1', ...
    'Speed_Error_rad_s/1','autorouting','smart');
add_line(piSys,'Integral_of_Error_rad/1', ...
    'Integral_Error_rad/1','autorouting','smart');
add_line(piSys,'PI_Correction_Sum/1', ...
    'PI_Correction_deg/1','autorouting','smart');

%% 4. Connect filtered-speed feedback to PI and PI output to actuator
% Note: Speed_Measurement_Filter already receives ACTUAL rotor speed.
% The controller must instead receive its FILTERED speed output.
add_line(mdl,'Speed_Measurement_Filter/1', ...
    'Fixed_PI_No_AntiWindup/1','autorouting','smart');
add_line(mdl,'Fixed_PI_No_AntiWindup/1', ...
    'Collective_Pitch_Actuator/1','autorouting','smart');
add_line(mdl,'Fixed_PI_No_AntiWindup/1', ...
    'Pitch_Overlay_Mux/1','autorouting','smart');
add_line(mdl,'Fixed_PI_No_AntiWindup/1', ...
    'Pitch_Command_Log/1','autorouting','smart');

add_block('simulink/Sinks/To Workspace',[mdl '/PI_Error_Log'], ...
    'Position',[470 920 700 955], ...
    'VariableName','WIND_PITCH_PI_speed_error_rad_s', ...
    'SaveFormat','Timeseries');
add_block('simulink/Sinks/To Workspace',[mdl '/PI_Integral_Log'], ...
    'Position',[470 980 700 1015], ...
    'VariableName','WIND_PITCH_PI_integral_error_rad', ...
    'SaveFormat','Timeseries');
add_block('simulink/Sinks/To Workspace',[mdl '/PI_Correction_Log'], ...
    'Position',[470 1040 700 1075], ...
    'VariableName','WIND_PITCH_PI_correction_deg', ...
    'SaveFormat','Timeseries');
add_line(mdl,'Fixed_PI_No_AntiWindup/2', ...
    'PI_Error_Log/1','autorouting','smart');
add_line(mdl,'Fixed_PI_No_AntiWindup/3', ...
    'PI_Integral_Log/1','autorouting','smart');
add_line(mdl,'Fixed_PI_No_AntiWindup/4', ...
    'PI_Correction_Log/1','autorouting','smart');

%% 5. Save and execute a smoke test; retain the results
save_system(mdl,[mdl '.slx']);
fprintf('New editable Simulink model: %s.slx\n',mdl);
fprintf('Kp = %.8f deg/(rad/s); Ki = %.8f deg/rad\n',seed.Kp,seed.Ki);
fprintf('Wind step: %.2f -> %.2f m/s at %.2f s\n', ...
    windInitial,windFinal,windStep);
fprintf('Actuator rate limit: +/-%.2f deg/s; no controller anti-windup\n',rateLimit);

try
    set_param(mdl,'SimulationCommand','update');
    result = sim(mdl);

    rpmTS = result.get('WIND_PITCH_rotor_rpm');
    pitchTS = result.get('WIND_PITCH_pitch_actual_deg');
    cmdTS = result.get('WIND_PITCH_pitch_command_deg');
    rateTS = result.get('WIND_PITCH_pitch_rate_deg_s');
    powerTS = result.get('WIND_PITCH_generator_electric_power_W');
    errorTS = result.get('WIND_PITCH_PI_speed_error_rad_s');
    tsrTS = result.get('WIND_PITCH_TSR');
    tsrGrid = double(evalin(mws,'TSR'));
    pitchGrid = double(evalin(mws,'pitch_deg'));
    tsr = double(tsrTS.Data(:));

    time = double(rpmTS.Time(:));
    rpm = double(rpmTS.Data(:));
    pitch = double(pitchTS.Data(:));
    command = double(cmdTS.Data(:));
    rate = double(rateTS.Data(:));
    powerW = double(powerTS.Data(:));
    err = double(errorTS.Data(:));

    assert(all(isfinite([rpm;pitch;command;rate;powerW;err])), ...
        'Non-finite outputs occurred.');
    assert(abs(rpm(1)-12.1)<1e-4, ...
        'Initial rotor speed differs from rated equilibrium.');
    assert(abs(pitch(1)-beta_eq)<1e-4 && ...
        abs(command(1)-beta_eq)<1e-4, ...
        'Controller/actuator does not initialize at equilibrium.');
    assert(max(abs(rate))<=rateLimit+1e-5, ...
        'Pitch actuator rate limit violated.');
    assert(min(pitch)>=-1e-5 && max(pitch)<=90+1e-5, ...
        'Pitch-angle limits violated.');
    assert(max(abs(powerW-5e6))<1e4, ...
        'Generator electric power deviated by more than 10 kW.');
    assert(all(tsr>=min(tsrGrid)-1e-7 & tsr<=max(tsrGrid)+1e-7), ...
        'TSR outside the aerodynamic-table domain; stop and review.');
    assert(all(pitch>=min(pitchGrid)-1e-7 & ...
               pitch<=max(pitchGrid)+1e-7), ...
        'Pitch outside the aerodynamic-table domain; stop and review.');

    rpmAt10 = interp1(time,rpm,10,'linear');
    peakRPM = max(rpm);
    overspeed = 100*(peakRPM/12.1-1);
    totalTravel = trapz(time,abs(rate)); % actuator activity, not wear
    atRateLimit = trapz(time,double(abs(rate)>=rateLimit-0.01));
    fprintf('\n--- PHASE 3D | PRELIMINARY NONLINEAR RESULTS ---\n');
    fprintf('Rotor speed at t=10 s: %.6f rpm\n',rpmAt10);
    fprintf('Final rotor speed at t=40 s: %.6f rpm\n',rpm(end));
    fprintf('Peak rotor speed in 40 s: %.6f rpm\n',peakRPM);
    fprintf('Peak overspeed in 40 s: %.4f %%\n',overspeed);
    fprintf('Final actual pitch: %.5f deg\n',pitch(end));
    fprintf('Maximum absolute pitch rate: %.5f deg/s\n',max(abs(rate)));
    fprintf('Approximate total pitch travel: %.5f deg\n',totalTravel);
    fprintf('Approximate time at rate limit: %.4f s\n',atRateLimit);
    fprintf('Final speed error (filtered): %.7f rad/s\n',err(end));
    fprintf('INITIAL SMOKE TEST: PASSED (not an industrial controller acceptance).\n');
    fprintf('No anti-windup; saturation may cause integrator windup in stronger tests.\n');

    save('WIND_PITCH_Phase3D_FirstRun_Results.mat', ...
        'time','rpm','pitch','command','rate','powerW','err', ...
        'rpmAt10','peakRPM','overspeed','totalTravel','atRateLimit');
    open_system(mdl);
    open_system([mdl '/Rotor_Speed_Scope']);
catch ME
    fprintf(2,'Model saved but first-run test failed: %s\n',ME.message);
    rethrow(ME);
end



%% WIND-PITCH | Phase 3E
% First held-out wind disturbance
% Existing nonlinear PI model remains unchanged

clc;

mdl = 'WIND_PITCH_Phase3D_FixedPI_Auto';
load_system(mdl);

simIn = Simulink.SimulationInput(mdl);

% Change only the test disturbance
simIn = simIn.setBlockParameter( ...
    [mdl '/Wind_Step_mps'], 'Before', '15');

simIn = simIn.setBlockParameter( ...
    [mdl '/Wind_Step_mps'], 'After', '17');

simIn = simIn.setBlockParameter( ...
    [mdl '/Wind_Step_mps'], 'Time', '2');

simIn = simIn.setModelParameter( ...
    'StopTime', '40');

out = sim(simIn);

% Read logged physical variables
speed = out.get('WIND_PITCH_rotor_rpm');
pitch = out.get('WIND_PITCH_pitch_actual_deg');
rate = out.get('WIND_PITCH_pitch_rate_deg_s');
tsr = out.get('WIND_PITCH_TSR');

rpm = squeeze(speed.Data);
beta = squeeze(pitch.Data);
beta_rate = squeeze(rate.Data);
lambda = squeeze(tsr.Data);

% Metrics
rated = 12.1;

peakRPM = max(rpm);
overspeed = 100*(peakRPM/rated-1);

maxRate = max(abs(beta_rate));
travel = sum(abs(diff(beta)));

% Check aerodynamic lookup range
load('WIND_PITCH_AeroData_v01.mat', ...
    'TSR', 'pitch_deg');

withinTable = ...
    min(lambda)>=min(TSR) && ...
    max(lambda)<=max(TSR) && ...
    min(beta)>=min(pitch_deg) && ...
    max(beta)<=max(pitch_deg);

fprintf('\n--- PHASE 3E STRESS TEST ---\n');
fprintf('Wind step: 15 -> 17 m/s\n');
fprintf('Peak rotor speed: %.5f rpm\n',peakRPM);
fprintf('Peak overspeed: %.4f %%\n',overspeed);
fprintf('Final rotor speed: %.5f rpm\n',rpm(end));
fprintf('Maximum pitch rate: %.5f deg/s\n',maxRate);
fprintf('Total pitch travel: %.5f deg\n',travel);
fprintf('Aerodynamic table range valid: %d\n', ...
    withinTable);

if ~withinTable
    warning('Aerodynamic lookup range exceeded.');
end


