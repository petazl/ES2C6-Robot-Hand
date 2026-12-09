function output = arm_live_io(action,value)
% Shared only within the local MATLAB session, between the panel and live model.
persistent channels releaseUntil lastTime feedback state pending
switch action
    case 'reset'
        channels = [512 512 512 512 0 0];
        releaseUntil = -1;
        pending = false;
        lastTime = -1;
        feedback = [];
        state = [];
    case 'set'
        channels(value(1)) = round(value(2));
    case 'release'
        pending = true;
    case 'read'
        output = feedback;
    case 'tick'
        if value > lastTime
            if pending
                releaseUntil = value + 100;
                pending = false;
            end
            u = struct('timeMs',value,'joystickXAdc',channels(1), ...
                'shoulderPotAdc',channels(2),'elbowPotAdc',channels(3), ...
                'wristPotAdc',channels(4),'forceAdc',channels(5), ...
                'echoUs',channels(6),'buttonRawDown',value < releaseUntil);
            [o,state] = es2c6_firmware_control(u,state);
            feedback = [value o.basePulseUs o.shoulderPulseUs o.elbowPulseUs ...
                o.wristTiltPulseUs o.gripperPwm double(o.gripperDirection) ...
                o.gripperState o.shoulderCommandDeg o.elbowCommandDeg o.wristTiltCommandDeg];
            lastTime = value;
        end
        output = feedback(2:end);
end
end
