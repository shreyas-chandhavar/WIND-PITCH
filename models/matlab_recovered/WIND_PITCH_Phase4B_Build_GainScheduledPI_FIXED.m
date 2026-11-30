
%% WIND-PITCH | PHASE 4B
% Pitch-scheduled PI with actuator-aware anti-windup
% Automatic Simulink construction
%
% Integral contribution is stored directly in degrees.
% Actual collective pitch is the scheduling variable.
% Original fixed-gain models remain unchanged.
%
% MATLAB + core Simulink only.

clc;
close all;

%% 1. LOAD OPERATING-POINT RESULTS

src = 'WIND_PITCH_Phase3H_TrackingAW_Auto';

assert(isfile([src '.slx']), ...
    'Phase 3H model not found.');

P = load('WIND_PITCH_Phase4A_OperatingPoints.mat');

OP = P.T;

assert(all(OP.ValidEquilibrium));
assert(all(OP.CandidateStable));
assert(all(isfinite(OP.KpCandidate)));
assert(all(isfinite(OP.KiCandidate)));
assert(all(diff(OP.BetaEq_deg)>0));
assert(all(OP.KpCandidate>0));
assert(all(OP.KiCandidate>0));

betaGrid = OP.BetaEq_deg(:)';
kpGrid = OP.KpCandidate(:)';
kiGrid = OP.KiCandidate(:)';

load_system(src);

%% 2. CREATE NEW MODEL

base = 'WIND_PITCH_Phase4B_GainScheduledPI_Auto';

mdl = base;
copyNumber = 1;

while isfile([mdl '.slx']) || bdIsLoaded(mdl)

    mdl = sprintf('%s_%02d',base,copyNumber);

    copyNumber = copyNumber+1;

end

save_system(src,[mdl '.slx']);
load_system(mdl);

mws = get_param(mdl,'ModelWorkspace');

assignin(mws,'WP_BetaGrid',betaGrid);
assignin(mws,'WP_KpGrid',kpGrid);
assignin(mws,'WP_KiGrid',kiGrid);

assignin(mws,'Tt_aw_s',1.0);

fprintf('\n=== WIND-PITCH PHASE 4B ===\n');

fprintf('New model: %s.slx\n',mdl);

%% 3. LOCATE EXISTING CONTROLLER

oldPI = [mdl '/Fixed_PI_TrackingAW'];

assert(getSimulinkBlockHandle(oldPI)~=-1, ...
    'Phase 3H controller subsystem not found.');

% Preserve existing external port connections
set_param(oldPI,'Name','GainScheduled_PI_AW');

sys = [mdl '/GainScheduled_PI_AW'];

inBlocks = find_system(sys, ...
    'SearchDepth',1,'BlockType','Inport');

outBlocks = find_system(sys, ...
    'SearchDepth',1,'BlockType','Outport');

assert(numel(inBlocks)==2, ...
    'Unexpected controller input structure.');

assert(numel(outBlocks)==4, ...
    'Unexpected controller output structure.');

inNames = cell(2,1);
outNames = cell(4,1);

for k=1:numel(inBlocks)

    p = str2double(get_param(inBlocks{k},'Port'));

    inNames{p} = get_param(inBlocks{k},'Name');

end

for k=1:numel(outBlocks)

    p = str2double(get_param(outBlocks{k},'Port'));

    outNames{p} = get_param(outBlocks{k},'Name');

end

%% 4. REMOVE OLD INTERNAL PI IMPLEMENTATION
% Keep original input/output blocks.

blocks = find_system(sys, ...
    'SearchDepth',1,'Type','Block');

blocks = blocks(~strcmp(blocks,sys));

% Remove internal connections from their source ports.
for k=1:numel(blocks)

    ph = get_param(blocks{k},'PortHandles');

    for j=1:numel(ph.Outport)

        lh = get_param(ph.Outport(j),'Line');

        if lh~=-1
            delete_line(lh);
        end

    end

end

% Remove internal blocks except the interface ports.
for k=1:numel(blocks)

    bt = get_param(blocks{k},'BlockType');

    if ~strcmp(bt,'Inport') && ...
       ~strcmp(bt,'Outport')

        delete_block(blocks{k});

    end

end

%% 5. REPOSITION EXISTING PORTS

set_param([sys '/' inNames{1}], ...
    'Position',[25 75 55 95]);

set_param([sys '/' inNames{2}], ...
    'Position',[25 400 55 420]);

for k=1:4

    y = 60+100*(k-1);

    set_param([sys '/' outNames{k}], ...
        'Position',[850 y 880 y+20]);

end

% Third input: actual collective pitch
add_block('simulink/Ports & Subsystems/In1', ...
    [sys '/Actual_Pitch_deg'], ...
    'Port','3', ...
    'Position',[25 225 55 245]);

%% 6. SPEED ERROR

add_block('simulink/Sources/Constant', ...
    [sys '/Rated_Speed'], ...
    'Value','12.1*2*pi/60', ...
    'Position',[35 125 100 155]);

add_block('simulink/Math Operations/Sum', ...
    [sys '/Speed_Error'], ...
    'Inputs','+-', ...
    'Position',[155 75 190 125]);

%% 7. PITCH-DEPENDENT GAIN TABLES

add_block('simulink/Lookup Tables/1-D Lookup Table', ...
    [sys '/Kp_Schedule'], ...
    'Table','WP_KpGrid', ...
    'BreakpointsForDimension1','WP_BetaGrid', ...
    'InterpMethod','Linear point-slope', ...
    'ExtrapMethod','Clip', ...
    'Position',[125 195 245 245]);

add_block('simulink/Lookup Tables/1-D Lookup Table', ...
    [sys '/Ki_Schedule'], ...
    'Table','WP_KiGrid', ...
    'BreakpointsForDimension1','WP_BetaGrid', ...
    'InterpMethod','Linear point-slope', ...
    'ExtrapMethod','Clip', ...
    'Position',[125 275 245 325]);

%% 8. PROPORTIONAL AND INTEGRAL ACTION

add_block('simulink/Math Operations/Product', ...
    [sys '/Proportional_Pitch_deg'], ...
    'Inputs','**', ...
    'Position',[320 95 360 145]);

add_block('simulink/Math Operations/Product', ...
    [sys '/Integral_Pitch_Rate_deg_s'], ...
    'Inputs','**', ...
    'Position',[320 265 360 315]);

add_block('simulink/Math Operations/Gain', ...
    [sys '/AW_Tracking_Gain'], ...
    'Gain','1/Tt_aw_s', ...
    'Position',[150 390 245 430]);

add_block('simulink/Math Operations/Sum', ...
    [sys '/Integral_Rate_Sum'], ...
    'Inputs','++', ...
    'Position',[415 285 450 335]);

add_block('simulink/Continuous/Integrator', ...
    [sys '/Integral_Pitch_State_deg'], ...
    'InitialCondition','0', ...
    'Position',[500 285 545 335]);

%% 9. PITCH COMMAND

add_block('simulink/Math Operations/Sum', ...
    [sys '/PI_Correction_Sum_deg'], ...
    'Inputs','++', ...
    'Position',[605 100 640 150]);

add_block('simulink/Sources/Constant', ...
    [sys '/Equilibrium_Pitch_deg'], ...
    'Value','beta_eq', ...
    'Position',[590 30 645 60]);

add_block('simulink/Math Operations/Sum', ...
    [sys '/Pitch_Command_Sum_deg'], ...
    'Inputs','++', ...
    'Position',[720 75 755 125]);

%% 10. INTERNAL CONTROLLER CONNECTIONS

wire(sys,[inNames{1} '/1'],'Speed_Error/1');

wire(sys,'Rated_Speed/1','Speed_Error/2');

wire(sys,'Actual_Pitch_deg/1','Kp_Schedule/1');
wire(sys,'Actual_Pitch_deg/1','Ki_Schedule/1');

wire(sys,'Speed_Error/1','Proportional_Pitch_deg/1');
wire(sys,'Kp_Schedule/1','Proportional_Pitch_deg/2');

wire(sys,'Speed_Error/1','Integral_Pitch_Rate_deg_s/1');
wire(sys,'Ki_Schedule/1','Integral_Pitch_Rate_deg_s/2');

wire(sys,[inNames{2} '/1'],'AW_Tracking_Gain/1');

wire(sys,'Integral_Pitch_Rate_deg_s/1', ...
    'Integral_Rate_Sum/1');

wire(sys,'AW_Tracking_Gain/1','Integral_Rate_Sum/2');

wire(sys,'Integral_Rate_Sum/1', ...
    'Integral_Pitch_State_deg/1');

wire(sys,'Proportional_Pitch_deg/1', ...
    'PI_Correction_Sum_deg/1');

wire(sys,'Integral_Pitch_State_deg/1', ...
    'PI_Correction_Sum_deg/2');

wire(sys,'Equilibrium_Pitch_deg/1', ...
    'Pitch_Command_Sum_deg/1');

wire(sys,'PI_Correction_Sum_deg/1', ...
    'Pitch_Command_Sum_deg/2');

%% 11. ORIGINAL CONTROLLER OUTPUT PORTS

wire(sys,'Pitch_Command_Sum_deg/1', ...
    [outNames{1} '/1']);

wire(sys,'Speed_Error/1', ...
    [outNames{2} '/1']);

wire(sys,'Integral_Pitch_State_deg/1', ...
    [outNames{3} '/1']);

wire(sys,'PI_Correction_Sum_deg/1', ...
    [outNames{4} '/1']);

%% 12. CONNECT ACTUAL PITCH FEEDBACK

wire(mdl,'Collective_Pitch_Actuator/1', ...
    'GainScheduled_PI_AW/3');

% Integral output now has units of degrees, not radians.
set_param([mdl '/PI_Integral_Log'], ...
    'VariableName', ...
    'WIND_PITCH_PI_integral_pitch_deg');

set_param([sys '/' outNames{3}], ...
    'Name','Integral_Pitch_Output_deg');

%% 13. LOG SCHEDULED GAINS

add_block('simulink/Sinks/To Workspace', ...
    [sys '/Kp_Log'], ...
    'VariableName','WIND_PITCH_Kp_scheduled', ...
    'SaveFormat','Timeseries', ...
    'Position',[430 175 555 205]);

add_block('simulink/Sinks/To Workspace', ...
    [sys '/Ki_Log'], ...
    'VariableName','WIND_PITCH_Ki_scheduled', ...
    'SaveFormat','Timeseries', ...
    'Position',[430 220 555 250]);

wire(sys,'Kp_Schedule/1','Kp_Log/1');
wire(sys,'Ki_Schedule/1','Ki_Log/1');

%% 14. SOLVER SETTINGS

set_param(mdl, ...
    'StopTime','60', ...
    'Solver','ode45', ...
    'MaxStep','0.05', ...
    'RelTol','1e-7', ...
    'AbsTol','1e-9');

set_param(mdl,'SimulationCommand','update');

save_system(mdl);

fprintf('Scheduled PI model constructed.\n');

%% 15. LOCATE ACTUATOR STATE

actInts = find_system( ...
    [mdl '/Collective_Pitch_Actuator'], ...
    'LookUnderMasks','all', ...
    'SearchDepth',1, ...
    'BlockType','Integrator');

assert(numel(actInts)==1, ...
    'Could not uniquely identify actuator integrator.');

actState = actInts{1};

rated = 12.1;

%% 16. FIXED-GAIN REPRODUCTION TEST

% Same architecture with constant gain tables.
% Replicates Phase 3J with Tt=1 s.

si = Simulink.SimulationInput(mdl);

si = si.setVariable('WP_KpGrid', ...
    P.KpFixed*ones(size(betaGrid)), ...
    'Workspace',mdl);

si = si.setVariable('WP_KiGrid', ...
    P.KiFixed*ones(size(betaGrid)), ...
    'Workspace',mdl);

si = si.setVariable('tau_act_s',0.30, ...
    'Workspace',mdl);

si = si.setVariable('pitch_max_rate_deg_s',0.5, ...
    'Workspace',mdl);

beta15 = OP.BetaEq_deg(OP.Wind_mps==15);

si = si.setVariable('beta_eq',beta15, ...
    'Workspace',mdl);

si = si.setBlockParameter(actState, ...
    'InitialCondition',num2str(beta15,16));

wb = [mdl '/Wind_Step_mps'];

si = si.setBlockParameter(wb,'Before','15');
si = si.setBlockParameter(wb,'After','16');
si = si.setBlockParameter(wb,'Time','2');

si = si.setModelParameter('StopTime','50');

out = sim(si);

rpmTS = out.get('WIND_PITCH_rotor_rpm');

baseOS = 100*(max(rpmTS.Data(:))/rated-1);

fprintf('\nPhase 3J reproduction: %.5f %%\n',baseOS);

assert(abs(baseOS-3.8169)<0.03, ...
    'Fixed-gain reproduction failed.');

fprintf('Fixed-gain reproduction: PASSED\n');

%% 17. INITIAL NONLINEAR COMPARISON

% Same nominal actuator capability for both controllers.
% Small disturbances at three operating points.
% The 23 m/s test uses a wind decrease to stay within
% the initial schedule's design interval.

U0 = [12;15;23];
U1 = [12.5;15.5;22.5];

nCases = 6;

Controller = strings(nCases,1);
WindInitial_mps = zeros(nCases,1);
WindFinal_mps = zeros(nCases,1);
PeakOS_pct = zeros(nCases,1);
PeakUnderspeed_pct = zeros(nCases,1);
RMSError_rpm = zeros(nCases,1);
Recovery1pct_s = nan(nCases,1);
Travel_deg = zeros(nCases,1);
MaxRate_deg_s = zeros(nCases,1);
ScheduleClipped = false(nCases,1);
AeroDomainOK = false(nCases,1);

S = cell(nCases,1);

idx = 0;

tsrGrid = double(evalin(mws,'TSR'));
aeroPitchGrid = double(evalin(mws,'pitch_deg'));

for j=1:numel(U0)

    opIndex = find(OP.Wind_mps==U0(j),1);

    beta0 = OP.BetaEq_deg(opIndex);

    for mode=1:2

        idx = idx+1;

        si = Simulink.SimulationInput(mdl);

        if mode==1

            Controller(idx) = "Fixed PI + AW";

            kp = P.KpFixed*ones(size(betaGrid));
            ki = P.KiFixed*ones(size(betaGrid));

        else

            Controller(idx) = "Scheduled PI + AW";

            kp = kpGrid;
            ki = kiGrid;

        end

        si = si.setVariable('WP_KpGrid',kp, ...
            'Workspace',mdl);

        si = si.setVariable('WP_KiGrid',ki, ...
            'Workspace',mdl);

        si = si.setVariable('beta_eq',beta0, ...
            'Workspace',mdl);

        si = si.setVariable('tau_act_s',0.30, ...
            'Workspace',mdl);

        si = si.setVariable( ...
            'pitch_max_rate_deg_s',8, ...
            'Workspace',mdl);

        si = si.setBlockParameter(actState, ...
            'InitialCondition',num2str(beta0,16));

        si = si.setBlockParameter(wb,'Before', ...
            num2str(U0(j)));

        si = si.setBlockParameter(wb,'After', ...
            num2str(U1(j)));

        si = si.setBlockParameter(wb,'Time','2');

        out = sim(si);

        %% Extract signals

        rpmTS = out.get('WIND_PITCH_rotor_rpm');

        betaTS = out.get( ...
            'WIND_PITCH_pitch_actual_deg');

        rateTS = out.get( ...
            'WIND_PITCH_pitch_rate_deg_s');

        tsrTS = out.get('WIND_PITCH_TSR');

        kpTS = out.get('WIND_PITCH_Kp_scheduled');

        kiTS = out.get('WIND_PITCH_Ki_scheduled');

        rpm = double(rpmTS.Data(:));
        t = double(rpmTS.Time(:));

        beta = double(betaTS.Data(:));
        rate = double(rateTS.Data(:));

        lambda = double(tsrTS.Data(:));

        %% Verification

        assert(all(isfinite( ...
            [rpm;beta;rate;lambda])), ...
            'Invalid numerical simulation data.');

        assert(abs(beta(1)-beta0)<1e-4, ...
            'Incorrect actuator initial condition.');

        assert(all(abs(rpm(t<2)-rated)<1e-3), ...
            'Initial wind operating point not balanced.');

        assert(max(abs(rate))<=8.0001, ...
            'Pitch rate limit exceeded.');

        %% Engineering metrics

        WindInitial_mps(idx) = U0(j);
        WindFinal_mps(idx) = U1(j);

        PeakOS_pct(idx) = ...
            max(0,100*(max(rpm)/rated-1));

        PeakUnderspeed_pct(idx) = ...
            max(0,100*(1-min(rpm)/rated));

        post = t>=2;

        tt = t(post);
        ee = rpm(post)-rated;

        RMSError_rpm(idx) = ...
            sqrt(trapz(tt,ee.^2)/(tt(end)-tt(1)));

        Travel_deg(idx) = trapz( ...
            double(rateTS.Time(:)),abs(rate));

        MaxRate_deg_s(idx) = max(abs(rate));

        outside = find(t>=2 & ...
            abs(rpm-rated)>0.01*rated);

        if isempty(outside)

            Recovery1pct_s(idx) = 0;

        elseif outside(end)<numel(t)

            Recovery1pct_s(idx) = ...
                t(outside(end)+1)-2;

        end

        ScheduleClipped(idx) = ...
            mode==2 && ...
            any(beta<min(betaGrid)-1e-6 | ...
                beta>max(betaGrid)+1e-6);

        AeroDomainOK(idx) = ...
            all(lambda>=min(tsrGrid)-1e-7 & ...
                lambda<=max(tsrGrid)+1e-7) && ...
            all(beta>=min(aeroPitchGrid)-1e-7 & ...
                beta<=max(aeroPitchGrid)+1e-7);

        S{idx}.rpm = rpmTS;
        S{idx}.pitch = betaTS;
        S{idx}.rate = rateTS;
        S{idx}.kp = kpTS;
        S{idx}.ki = kiTS;

        fprintf('\n%s | %.1f -> %.1f m/s\n', ...
            char(Controller(idx)),U0(j),U1(j));

        fprintf('Peak overspeed: %.4f %%\n', ...
            PeakOS_pct(idx));

        fprintf('Peak underspeed: %.4f %%\n', ...
            PeakUnderspeed_pct(idx));

        fprintf('RMS speed error: %.5f rpm\n', ...
            RMSError_rpm(idx));

        fprintf('Pitch travel: %.5f deg\n', ...
            Travel_deg(idx));

    end

end

%% 18. COMPARISON TABLE

T = table(Controller,WindInitial_mps, ...
    WindFinal_mps,PeakOS_pct,PeakUnderspeed_pct, ...
    RMSError_rpm,Recovery1pct_s,Travel_deg, ...
    MaxRate_deg_s,ScheduleClipped,AeroDomainOK);

fprintf('\n=== PHASE 4B | RESULTS ===\n');

disp(T);

%% 19. ROTOR SPEED PLOTS

figure('Name','WIND-PITCH Phase 4B');

for j=1:3

    subplot(3,1,j);
    hold on;

    i1 = 2*j-1;
    i2 = 2*j;

    plot(S{i1}.rpm.Time,S{i1}.rpm.Data, ...
        'LineWidth',1.5);

    plot(S{i2}.rpm.Time,S{i2}.rpm.Data, ...
        'LineWidth',1.5);

    yline(rated,'--','Rated');

    ylabel('Speed [rpm]');

    title(sprintf('Wind: %.1f to %.1f m/s', ...
        U0(j),U1(j)));

    legend('Fixed PI + AW','Scheduled PI + AW', ...
        'Location','best');

    grid on;

end

xlabel('Time [s]');

%% 20. GAIN SCHEDULING PLOTS

figure('Name','Phase 4B - Scheduled Gains');

subplot(2,1,1);
hold on;

for j=1:3

    k = 2*j;

    plot(S{k}.kp.Time,S{k}.kp.Data, ...
        'LineWidth',1.5);

end

ylabel('Kp [deg/(rad/s)]');
title('Actual Proportional Gain');
legend('12 m/s','15 m/s','23 m/s');
grid on;

subplot(2,1,2);
hold on;

for j=1:3

    k = 2*j;

    plot(S{k}.ki.Time,S{k}.ki.Data, ...
        'LineWidth',1.5);

end

xlabel('Time [s]');
ylabel('Ki [deg/rad]');
title('Actual Integral Gain');
legend('12 m/s','15 m/s','23 m/s');
grid on;

%% 21. SAVE ENGINEERING RESULTS

writetable(T,'WIND_PITCH_Phase4B_Results.csv');

save('WIND_PITCH_Phase4B_Results.mat', ...
    'T','S','mdl','betaGrid','kpGrid','kiGrid');

open_system(mdl);

fprintf('\nPHASE 4B COMPLETED\n');

fprintf('Saved model: %s.slx\n',mdl);

fprintf('Candidate schedule requires further verification.\n');

%% LOCAL CONNECTION FUNCTION

function wire(sys,source,destination)

    add_line(sys,source,destination, ...
        'autorouting','on');

end
