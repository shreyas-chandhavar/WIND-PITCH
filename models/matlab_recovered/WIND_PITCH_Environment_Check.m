clc;
clear;

fprintf('\n========================================\n');
fprintf(' WIND-PITCH | MATLAB ENVIRONMENT CHECK\n');
fprintf('========================================\n\n');

% MATLAB release and version
fprintf('MATLAB Release: %s\n', version('-release'));
fprintf('MATLAB Version: %s\n', version);
fprintf('Computer Architecture: %s\n\n', computer);

% Installed MathWorks products
fprintf('--- INSTALLED PRODUCTS ---\n');
ver;

% Simulink availability
fprintf('\n--- SIMULINK CHECK ---\n');
simulinkPath = which('simulink');

if isempty(simulinkPath)
    fprintf('Simulink not found on MATLAB path.\n');
else
    fprintf('Simulink found:\n%s\n', simulinkPath);
end

% License availability check
fprintf('\nSimulink license test: %d\n', ...
    license('test','Simulink'));

% Optional functions for future development
fprintf('\n--- OPTIONAL CONTROL TOOLS ---\n');

functionsToCheck = {
    'tf'
    'ss'
    'pidtune'
    'linearize'
    'sim'
    };

for k = 1:numel(functionsToCheck)
    f = functionsToCheck{k};
    location = which(f);

    if isempty(location)
        fprintf('%-12s : NOT FOUND\n', f);
    else
        fprintf('%-12s : FOUND\n', f);
    end
end

fprintf('\nEnvironment inspection complete.\n');
