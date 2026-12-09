function modelName = build_es2c6_simscape(outputFolder)
%BUILD_ES2C6_SIMSCAPE Generate the R2026b Simscape Multibody arm model.
%   MODELNAME = BUILD_ES2C6_SIMSCAPE() imports the delivered URDF into a
%   native Simscape Multibody .slx file and runs the controller regression
%   checks. The model uses gravity and the four reconstructed arm joints.
%
%   BUILD_ES2C6_SIMSCAPE(OUTPUTFOLDER) writes the .slx to OUTPUTFOLDER.
%   The generated model is deliberately a kinematic/dynamic starting model:
%   CAD mate axes, material mass properties, payload and gripper stroke must be
%   calibrated before relying on forces or servo torque numbers.

here = fileparts(mfilename('fullpath'));
if nargin < 1 || strlength(string(outputFolder)) == 0
    outputFolder = fullfile(here, 'generated');
end
outputFolder = char(outputFolder);
if ~isfolder(outputFolder)
    mkdir(outputFolder);
end

assert(license('test', 'Simulink'), 'ES2C6:NoSimulink', ...
    'Simulink is required.');
assert(license('test', 'Simscape'), 'ES2C6:NoSimscape', ...
    'Simscape is required.');
% The Simscape Multibody license feature is named SimMechanics even in R2026b.
assert(license('test', 'SimMechanics'), 'ES2C6:NoMultibody', ...
    'Simscape Multibody is required.');

urdfFile = fullfile(here, 'ES2C6_arm_kinematics.urdf');
assert(isfile(urdfFile), 'ES2C6:MissingURDF', 'Missing URDF: %s', urdfFile);

% The virtual test validates the control translation separately from the
% Multibody import. It must finish with no assertion errors.
addpath(here);
run_es2c6_virtual_test();

modelName = 'ES2C6_Arm_Simscape';
modelFile = fullfile(outputFolder, modelName + ".slx");
if bdIsLoaded(modelName)
    close_system(modelName, 0);
end
if isfile(modelFile)
    delete(modelFile);
end

oldFolder = pwd;
cleanup = onCleanup(@() cd(oldFolder)); %#ok<NASGU>
cd(outputFolder);

% R2026b smimport maps continuous/revolute URDF joints to Revolute Joint
% blocks, carries the three pitch-joint limits, and builds body subsystems.
smimport(urdfFile, 'ModelName', modelName);
set_param(modelName, 'StopTime', '10', 'Solver', 'ode15s');
save_system(modelName, modelFile);

fprintf(['Generated %s\n\n' ...
    'Controller integration:\n' ...
    '  1. Use es2c6_firmware_control inside a MATLAB Function block or test it\n' ...
    '     from MATLAB at the desired simulation sample time.\n' ...
    '  2. Feed shoulder/elbow/wrist commands (deg -> rad) through Simulink-PS\n' ...
    '     Converters into the J1/J2/J3 Revolute Joint motion inputs.\n' ...
    '  3. Treat baseVelocityCommand as a speed command for a calibrated FS90R\n' ...
    '     actuator; it is not a base angle setpoint.\n' ...
    '  4. The gripper output is a command-level placeholder until its jaw stroke\n' ...
    '     and hard stops are measured.\n'], modelFile);

open_system(modelName);
end
