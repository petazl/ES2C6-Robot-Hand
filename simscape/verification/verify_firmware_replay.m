function verify_firmware_replay
% Compare every sampled output with a host-compiled replay of the local repository sketch.
d = fileparts(mfilename('fullpath'));
addpath(fullfile(d,'..','simscape'));
trace = readmatrix(fullfile(d,'firmware','reference.csv'));
state = [];
for k = 1:size(trace,1)
    r = trace(k,:);
    u = struct('timeMs',r(1),'forceAdc',r(2),'shoulderPotAdc',r(3), ...
        'elbowPotAdc',r(4),'wristPotAdc',r(5),'joystickXAdc',r(6), ...
        'echoUs',r(7),'buttonRawDown',logical(r(8)));
    [o,state] = es2c6_firmware_control(u,state);
    actual = [o.basePulseUs,o.shoulderPulseUs,o.elbowPulseUs,o.wristTiltPulseUs, ...
              o.gripperState,o.gripperPwm,o.gripperDirection,o.statusLed];
    assert(isequal(actual,r(9:16)), 'At %d ms expected %s, got %s', ...
        r(1),mat2str(r(9:16)),mat2str(actual));
end
fprintf('%d firmware replay samples matched on all eight output channels.\n', size(trace,1));
end
