function run_es2c6_virtual_test
% Check startup, the first slew step, pulse limits and gripper thresholds.
u = struct('timeMs',0,'forceAdc',29,'shoulderPotAdc',1023,'elbowPotAdc',0, ...
    'wristPotAdc',512,'joystickXAdc',1023,'echoUs',584,'buttonRawDown',false);
[o,state] = es2c6_firmware_control(u,[]);
assert(~o.statusLed && o.basePulseUs==1450 && o.shoulderPulseUs==1500);
u.timeMs = 1000;
[o,state] = es2c6_firmware_control(u,state);
assert(o.statusLed && o.shoulderPulseUs==2500 && o.elbowPulseUs==500);
assert(o.gripperState==0 && o.basePulseUs==1450);
u.shoulderPotAdc = 0;
u.timeMs = 1020;
[o,state] = es2c6_firmware_control(u,state);
assert(abs(o.shoulderCommandDeg-179.1)<1e-4 && o.basePulseUs==1750);
u.joystickXAdc = 0;
u.echoUs = 583;
u.timeMs = 1249;
[o,state] = es2c6_firmware_control(u,state);
assert(o.basePulseUs==1200 && o.gripperState==0);
u.timeMs = 1250;
[o,state] = es2c6_firmware_control(u,state);
assert(o.gripperState==1 && o.gripperPwm==150);
u.forceAdc = 30;
u.timeMs = 1255;
o = es2c6_firmware_control(u,state);
assert(o.gripperState==2 && o.gripperPwm==0);
disp('Startup, servo, joystick, echo and force tests passed.');
end
