function es2c6_controller_block(block)
% Interpreted Level-2 MATLAB S-function. Simulink owns one state vector per
% instance, so a replay always begins at the same firmware setup() state.
block.NumInputPorts = 1;
block.NumOutputPorts = 1;
block.SetPreCompPortInfoToDefaults;
block.InputPort(1).Dimensions = 7;
block.InputPort(1).DirectFeedthrough = true;
block.OutputPort(1).Dimensions = 10;
block.SampleTimes = [0.001 0];
block.SimStateCompliance = 'DefaultSimState';
block.RegBlockMethod('PostPropagationSetup',@register);
block.RegBlockMethod('InitializeConditions',@reset);
block.RegBlockMethod('Outputs',@outputs);
block.RegBlockMethod('Update',@update);
end

function register(b)
s = stateTemplate();
b.NumDworks = 1;
b.Dwork(1).Name = 'UnoState';
b.Dwork(1).Dimensions = numel(fieldnames(s));
b.Dwork(1).DatatypeID = 0;
b.Dwork(1).Complexity = 'Real';
b.Dwork(1).UsedAsDiscState = true;
end

function s = stateTemplate()
persistent initState
if isempty(initState)
    [~,initState] = es2c6_firmware_control(inputs([512 512 512 512 0 0 0],0),[]);
end
s = initState;
end

function reset(b)
b.Dwork(1).Data = structfun(@double,stateTemplate());
end

function [o,new] = step(b)
s = stateTemplate();
names = fieldnames(s);
v = b.Dwork(1).Data;
for i=1:numel(names)
    s.(names{i}) = v(i);
end
u = inputs(b.InputPort(1).Data,round(1000*b.CurrentTime));
[o,new] = es2c6_firmware_control(u,s);
end

function u = inputs(v,t)
u = struct('timeMs',t,'joystickXAdc',v(1),'shoulderPotAdc',v(2), ...
    'elbowPotAdc',v(3),'wristPotAdc',v(4),'forceAdc',v(5), ...
    'echoUs',v(6),'buttonRawDown',logical(v(7)));
end

function outputs(b)
[o,~] = step(b);
% Exactly the pulse the Uno sends is the actuator interface. The position
% servos' 500--2500 us span represents 0--180 degrees on the nominal bench map.
b.OutputPort(1).Data = [o.basePulseUs;o.shoulderPulseUs;o.elbowPulseUs; ...
    o.wristTiltPulseUs;o.gripperPwm;double(o.gripperDirection);o.gripperState; ...
    o.shoulderCommandDeg;o.elbowCommandDeg;o.wristTiltCommandDeg];
end

function update(b)
[~,s] = step(b);
b.Dwork(1).Data = structfun(@double,s);
end
