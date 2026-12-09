function build_measured_arm
% R2026b. Measured CAD, firmware controller, ideal motion actuators and logs.
here=fileparts(mfilename('fullpath')); addpath(here);
cd(fullfile(here,'generated'));
model='ES2C6_Controlled';
if bdIsLoaded(model), close_system(model,0); end
smimport(fullfile(here,'ES2C6_measured.urdf'),'ModelName',model);
load_system('nesl_utility');
set_param(model,'StopTime','2','Solver','ode15s','MaxStep','0.005');
assignin('base','ES2C6_inputs',es2c6_inputs());
set_param(model,'InitFcn','ES2C6_inputs=es2c6_inputs();');
add_block('simulink/Sources/From Workspace',[model '/Virtual inputs'],'VariableName','ES2C6_inputs','Interpolate','off','OutputAfterFinalValue','Holding final value');
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[model '/Arduino controller'],'FunctionName','es2c6_controller_block');
add_block('simulink/Signal Routing/Demux',[model '/Commands'],'Outputs','10');
add_line(model,'Virtual inputs/1','Arduino controller/1');
add_line(model,'Arduino controller/1','Commands/1');
add_block('simulink/Sinks/To Workspace',[model '/Firmware log'],'VariableName','firmware','SaveFormat','Structure With Time');
add_line(model,'Arduino controller/1','Firmware log/1');
names={'J0_base_yaw','J1_shoulder','J2_elbow','J3_wrist_tilt'};
for k=1:4
    joint=[model '/' names{k}];
    set_param(joint,'TorqueActuationMode','ComputedTorque','MotionActuationMode','InputMotion', ...
        'SensePosition','on','SenseVelocity','on','SenseTorqueForce','on');
    bias=[model '/Neutral' num2str(k)];
    gain=[model '/Scale' num2str(k)];
    if k==1, offset='-1450'; else, offset='-1500'; end
    add_block('simulink/Math Operations/Bias',bias,'Bias',offset);
    if k==1, scale='1/300'; else, scale='pi/2000'; end
    add_block('simulink/Math Operations/Gain',gain,'Gain',scale);
    add_line(model,['Commands/' num2str(k)],['Neutral' num2str(k) '/1']);
    add_line(model,['Neutral' num2str(k) '/1'],['Scale' num2str(k) '/1']);
    source=['Scale' num2str(k) '/1'];
    if k==1
        % Assumed full-stick speed 1 rad/s. Calibrate the FS90R response.
        add_block('simulink/Continuous/Integrator',[model '/Base angle']);
        add_line(model,source,'Base angle/1'); source='Base angle/1';
    end
    converter=[model '/Actuator' num2str(k)];
    add_block('nesl_utility/Simulink-PS Converter',converter,'Unit','rad', ...
        'FilteringAndDerivatives','filter','SimscapeFilterOrder','2','InputFilterTimeConstant','0.03');
    add_line(model,source,['Actuator' num2str(k) '/1']);
    jh=get_param(joint,'PortHandles'); ch=get_param(converter,'PortHandles');
    add_line(model,ch.RConn(1),jh.LConn(2),'autorouting','on');
    units={'rad','rad/s','N*m'};
    for n=1:3
        label=sprintf('Sense%d_%d',k,n);
        block=[model '/' label];
        add_block('nesl_utility/PS-Simulink Converter',block,'Unit',units{n});
        ph=get_param(block,'PortHandles');
        add_line(model,jh.RConn(n+1),ph.LConn(1),'autorouting','on');
        add_block('simulink/Sinks/To Workspace',[block '_log'], ...
            'VariableName',sprintf('joint%d_%d',k-1,n),'SaveFormat','Structure With Time');
        add_line(model,[label '/1'],[label '_log/1']);
    end
end
Simulink.BlockDiagram.arrangeSystem(model);
add_payload(model);
save_system(model,fullfile(pwd,[model '.slx']));
out=sim(model);
save('simulation_results.mat','out');
fprintf('SIMULATION PASSED, final time %.3f seconds\n',out.tout(end));
close_system(model,0);
end
