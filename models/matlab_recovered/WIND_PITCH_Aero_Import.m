
%% WIND-PITCH | Phase 1B
% NREL 5-MW aerodynamic data inspection
% Source: NREL ROSCO Cp_Ct_Cq.NREL5MW.txt

clc;

filename = 'Cp_Ct_Cq.NREL5MW.txt';
assert(isfile(filename), 'Reference file not found.');

lines = splitlines(string(fileread(filename)));

% Locate table headers
iPitch = find(startsWith(strtrim(lines), ...
    "# Pitch angle vector"), 1);
iTSR = find(startsWith(strtrim(lines), ...
    "# TSR vector"), 1);
iCp = find(startsWith(strtrim(lines), ...
    "# Power coefficient"), 1);

assert(~isempty(iPitch) && ~isempty(iTSR) && ...
    ~isempty(iCp), 'Unexpected file format.');

% Extract coordinate axes
pitch_deg = sscanf(char(lines(iPitch+1)), '%f').';
TSR = sscanf(char(lines(iTSR+1)), '%f').';

% Extract Cp table
Cp = zeros(numel(TSR), numel(pitch_deg));
n = 0;

for k = iCp+1:numel(lines)
    line = strtrim(lines(k));

    if strlength(line) == 0
        continue;
    end

    if startsWith(line, "#")
        if n > 0
            break;
        end
        continue;
    end

    values = sscanf(char(line), '%f').';

    assert(numel(values) == numel(pitch_deg), ...
        'Unexpected number of Cp columns.');

    n = n + 1;
    Cp(n,:) = values;

    if n == numel(TSR)
        break;
    end
end

% Data integrity checks
assert(n == numel(TSR), 'Missing Cp rows.');
assert(all(isfinite(Cp(:))), 'Non-finite Cp data.');
assert(all(diff(TSR)>0), 'TSR axis not increasing.');
assert(all(diff(pitch_deg)>0), ...
    'Pitch axis not increasing.');

fprintf('\n--- NREL 5-MW AERODYNAMIC DATA ---\n');
fprintf('Pitch points: %d\n', numel(pitch_deg));
fprintf('TSR points: %d\n', numel(TSR));
fprintf('Cp matrix: %d x %d\n', size(Cp));
fprintf('Minimum Cp: %.5f\n', min(Cp(:)));
fprintf('Maximum Cp: %.5f\n', max(Cp(:)));

% Plot Cp surface
figure('Name','WIND-PITCH Aerodynamic Data');
imagesc(pitch_deg, TSR, Cp);
set(gca,'YDir','normal');

xlabel('Collective pitch angle [deg]');
ylabel('Tip-speed ratio [-]');
title('NREL 5-MW Aerodynamic Power Coefficient');
colorbar;

% Save checked data for later Simulink integration
save('WIND_PITCH_AeroData_v01.mat', ...
    'Cp','TSR','pitch_deg');



%% Phase 1B - Torque coefficient consistency check

iCq = find(startsWith(strtrim(lines), ...
    "# Torque coefficient"), 1);

assert(~isempty(iCq), 'Cq table not found.');

Cq = zeros(numel(TSR),numel(pitch_deg));
n = 0;

for k = iCq+1:numel(lines)
    line = strtrim(lines(k));

    if strlength(line)==0 || startsWith(line,"#")
        continue;
    end

    values = sscanf(char(line),'%f').';

    assert(numel(values)==numel(pitch_deg), ...
        'Incorrect Cq row width.');

    n = n+1;
    Cq(n,:) = values;

    if n==numel(TSR)
        break;
    end
end

assert(n==numel(TSR),'Incomplete Cq table.');
assert(all(isfinite(Cq(:))),'Non-finite Cq values.');

% Check aerodynamic power-torque relationship
Cp_from_Cq = TSR(:).*Cq;

% Positive-power operating-region subset
mask = Cp>0.05 & pitch_deg>=0 & ...
    TSR(:)>=4 & TSR(:)<=11;

relative_error = abs(Cp(mask)-Cp_from_Cq(mask)) ...
    ./abs(Cp(mask));

fprintf('\n--- Cp/Cq CONSISTENCY CHECK ---\n');
fprintf('Cq matrix: %d x %d\n',size(Cq));
fprintf('Checked points: %d\n',nnz(mask));
fprintf('Mean discrepancy: %.4f %%\n', ...
    100*mean(relative_error));
fprintf('Maximum discrepancy: %.4f %%\n', ...
    100*max(relative_error));

save('WIND_PITCH_AeroData_v01.mat', ...
    'Cp','Cq','TSR','pitch_deg');

