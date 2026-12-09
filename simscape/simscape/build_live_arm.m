function build_live_arm
% Prepare a separate live model from the tested demo in the same CAD folder.
model = 'ES2C6_Live';
assert(~bdIsLoaded(model) && ~isfile([model '.slx']),'Live model already exists.');
copyfile('ES2C6_Controlled.slx',[model '.slx']);
try
    load_system(model);
    set_param(model,'InitFcn','','StopTime','inf','EnablePacing','on', ...
        'PacingRate','1','SimMechanicsOpenEditorOnUpdate','on','SaveTime','off');
    delete_line(model,'Virtual inputs/1','Arduino controller/1');
    delete_block([model '/Virtual inputs']);
    set_param([model '/Arduino controller'],'FunctionName','es2c6_live_block');
    logs = find_system(model,'SearchDepth',1,'BlockType','ToWorkspace');
    for i=1:numel(logs)
        set_param(logs{i},'MaxDataPoints','20000');
    end
    save_system(model);
catch err
    if bdIsLoaded(model), close_system(model,0); end
    delete([model '.slx']);
    rethrow(err)
end
end
