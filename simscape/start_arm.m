% Open the packaged arm and run its example. Results stay in armRun.
armFolder = fullfile(fileparts(mfilename('fullpath')), 'simscape');
addpath(armFolder);
cd(fullfile(armFolder, 'generated'));
if ~batchStartupOptionUsed
    open_system('ES2C6_Controlled');
    set_param('ES2C6_Controlled','SimMechanicsOpenEditorOnUpdate','on');
else
    load_system('ES2C6_Controlled');
end
armRun = sim('ES2C6_Controlled');
fprintf('Arm simulation finished at %.3f s. Results are in armRun.\n', armRun.tout(end));
