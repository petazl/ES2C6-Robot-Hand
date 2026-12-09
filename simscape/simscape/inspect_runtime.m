function inspect_runtime
here=fileparts(mfilename('fullpath'));
cd(fullfile(here,'generated'));
smimport(fullfile(here,'ES2C6_measured.urdf'),'ModelName','ES2C6_Measured');
save_system('ES2C6_Measured');
b='ES2C6_Measured/J1_shoulder';
disp(get_param(b,'DialogParameters'));
disp(get_param(b,'PortHandles'));
disp(get_param(b,'MaskNames'));
disp(get_param(b,'MaskValues'));
load_system('nesl_utility');
b=add_block('nesl_utility/Simulink-PS Converter','ES2C6_Measured/testconv');
disp(get_param(b,'DialogParameters'));
disp(get_param(b,'MaskNames')); disp(get_param(b,'MaskValues'));
end
