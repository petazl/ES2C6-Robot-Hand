function [out, state] = es2c6_firmware_control(u, state)
%ES2C6_FIRMWARE_CONTROL Firmware-equivalent controller for the supplied sketch.
%   [OUT, STATE] = ES2C6_FIRMWARE_CONTROL(U, STATE) is a stateful MATLAB
%   implementation of main.ino. Call it at any fixed step; the function keeps
%   the original 20 ms joint-control interval, 250 ms range interval, 25 ms
%   debouncer, 45 deg/s pot slew, and gripper state machine.
%
%   Required U fields (all scalars):
%     timeMs, forceAdc, shoulderPotAdc, elbowPotAdc, wristPotAdc,
%     joystickXAdc, echoUs, buttonRawDown
%
%   echoUs must be zero for a timeout/no echo. buttonRawDown is true while the
%   physical button is held. `state=[]` initializes exactly like setup().
%
%   OUT provides servo pulses plus simulation-friendly commands. The base servo
%   has no encoder: baseVelocityCommand is a normalized speed command, not an
%   angle. `gripperVelocityCommand` is a normalized command for a provisional
%   prismatic jaw model; calibrate it from real jaw stroke before using it.

if nargin < 2 || isempty(state)
    state = initial_state();
end
validate_input(u);

% Constants copied from main.ino.
C.forceThreshold = 30;
C.gripperPwm = 150;
C.closeDirection = true;       % HIGH
C.closeTimeMs = 2000;
C.fullOpenTimeMs = 10000;
C.stickCenter = 512;
C.stickDeadband = 32;
C.baseStopUs = 1450;
C.manualSwingUs = 300;
C.baseMinUs = 1200;
C.baseMaxUs = 1800;
C.pitchMinUs = 500;
C.pitchMaxUs = 2500;
C.settleMs = 1000;
C.potSlewRate = 45;
C.controlIntervalMs = 20;
C.rangeIntervalMs = 250;
C.buttonDebounceMs = 25;
C.nearEchoUs = 583;

now = u.timeMs;
% While the servos are detached, hold the simulated arm at the CAD pose.
if ~state.started && now >= C.settleMs
    state.started = true;
    state.lastControlMs = now;
    [state.shoulderDeg,state.shoulderPulseUs] = follow_pot(u.shoulderPotAdc,90,Inf,C);
    [state.elbowDeg,state.elbowPulseUs] = follow_pot(u.elbowPotAdc,90,Inf,C);
    [state.wristDeg,state.wristPulseUs] = follow_pot(u.wristPotAdc,90,Inf,C);
end
if state.started
    state = run_loop(u,state,C);
end

out = struct();
out.basePulseUs = round(state.basePulseUs);
out.baseVelocityCommand = (state.basePulseUs - C.baseStopUs) / C.manualSwingUs;
out.shoulderCommandDeg = state.shoulderDeg;
out.elbowCommandDeg = state.elbowDeg;
out.wristTiltCommandDeg = state.wristDeg;
out.shoulderPulseUs = round(state.shoulderPulseUs);
out.elbowPulseUs = round(state.elbowPulseUs);
out.wristTiltPulseUs = round(state.wristPulseUs);
out.gripperState = state.gripperState;
out.gripperStateName = state_name(state.gripperState);
out.gripperPwm = state.gripperPwm;
out.gripperDirection = state.gripperDirection;
out.gripperVelocityCommand = gripper_velocity_command(state, C);
out.statusLed = logical(state.started);
end

function state = run_loop(u,state,C)
now = u.timeMs;
[releaseEvent, state] = release_pressed(u.buttonRawDown, now, state, C);

rangeUpdated = (now - state.lastRangeMs) >= C.rangeIntervalMs;
if rangeUpdated
    state.lastRangeMs = now;
    state.objectNear = u.echoUs > 0 && u.echoUs <= C.nearEchoUs;
end

state = update_gripper(now, releaseEvent, rangeUpdated, state.objectNear, ...
    u.forceAdc, state, C);

elapsed = now - state.lastControlMs;
if elapsed >= C.controlIntervalMs
    state.lastControlMs = now;
    seconds = min(single(elapsed) * single(0.001), single(0.05));
    stick = stick_command(u.joystickXAdc, C);
    state.basePulseUs = double(clamp(C.baseStopUs + single(stick) * C.manualSwingUs, ...
        C.baseMinUs, C.baseMaxUs));
    [state.shoulderDeg, state.shoulderPulseUs] = follow_pot( ...
        u.shoulderPotAdc, state.shoulderDeg, seconds, C);
    [state.elbowDeg, state.elbowPulseUs] = follow_pot( ...
        u.elbowPotAdc, state.elbowDeg, seconds, C);
    [state.wristDeg, state.wristPulseUs] = follow_pot( ...
        u.wristPotAdc, state.wristDeg, seconds, C);
end

end

function state = initial_state()
state = struct( ...
    'shoulderDeg', 90, 'elbowDeg', 90, 'wristDeg', 90, ...
    'shoulderPulseUs', 1500, 'elbowPulseUs', 1500, 'wristPulseUs', 1500, ...
    'basePulseUs', 1450, 'started', false, 'lastRangeMs', 0, 'lastControlMs', 0, ...
    'objectNear', false, 'lastRawDown', false, 'buttonDown', false, ...
    'buttonChangedAtMs', 0, ...
    'gripperState', 0, ... % 0 READY, 1 CLOSING, 2 HOLDING, 3 OPENING, 4 WAIT_CLEAR
    'gripperStartedAtMs', 0, 'gripperClosingMs', 0, 'gripperOpeningMs', 0, ...
    'gripperReleased', false, 'clearSamples', 0, ...
    'gripperPwm', 0, 'gripperDirection', false);
end

function validate_input(u)
required = {'timeMs', 'forceAdc', 'shoulderPotAdc', 'elbowPotAdc', ...
    'wristPotAdc', 'joystickXAdc', 'echoUs', 'buttonRawDown'};
for i = 1:numel(required)
    assert(isfield(u, required{i}), 'es2c6:MissingInput', ...
        'Input struct is missing u.%s.', required{i});
end
assert(isscalar(u.timeMs) && isfinite(u.timeMs) && u.timeMs >= 0, ...
    'es2c6:Time', 'u.timeMs must be a non-negative finite scalar.');
end

function [event, state] = release_pressed(rawDown, now, state, C)
event = false;
rawDown = logical(rawDown);
if rawDown ~= state.lastRawDown
    state.lastRawDown = rawDown;
    state.buttonChangedAtMs = now;
end
if rawDown ~= state.buttonDown && (now - state.buttonChangedAtMs) >= C.buttonDebounceMs
    state.buttonDown = rawDown;
    event = state.buttonDown;  % one event per press, matching the sketch
end
end

function command = stick_command(reading, C)
offset = reading - C.stickCenter;
if offset > C.stickDeadband
    command = (offset - C.stickDeadband) / (1023 - C.stickCenter - C.stickDeadband);
elseif offset < -C.stickDeadband
    command = (offset + C.stickDeadband) / (C.stickCenter - C.stickDeadband);
else
    command = 0;
end
command = clamp(command, -1, 1);
end

function [angle, pulse] = follow_pot(reading, angle, seconds, C)
% Match float operations in followPot and writeAngle before lroundf.
target = 180 * (single(reading) / 1023);
step = single(C.potSlewRate) * single(seconds);
angle = single(angle);
angle = clamp(angle + clamp(target - angle, -step, step), 0, 180);
pulse = C.pitchMinUs + (C.pitchMaxUs - C.pitchMinUs) * (90 + (angle - 90)) / 180;
pulse = double(pulse);
angle = double(angle);
end

function state = update_gripper(now, release, rangeUpdated, objectNear, force, state, C)
READY = 0; CLOSING = 1; HOLDING = 2; OPENING = 3; WAIT_CLEAR = 4;

if release && state.gripperState ~= OPENING
    if state.gripperState == CLOSING
        state = record_gripper_close(now, state, C);
    end
    state.gripperOpeningMs = state.gripperClosingMs;
    if state.gripperOpeningMs == 0 && ~state.gripperReleased
        state.gripperOpeningMs = C.fullOpenTimeMs;
    end
    if state.gripperOpeningMs > 0
        state.gripperState = OPENING;
        state.gripperStartedAtMs = now;
        state.gripperDirection = ~C.closeDirection;
        state.gripperPwm = C.gripperPwm;
    else
        state = wait_for_gripper_clear(state);
    end
    return
end

switch state.gripperState
    case READY
        if rangeUpdated && objectNear
            if force >= C.forceThreshold
                state.gripperState = HOLDING;
            else
                state.gripperState = CLOSING;
                state.gripperStartedAtMs = now;
                state.gripperDirection = C.closeDirection;
                state.gripperPwm = C.gripperPwm;
            end
        end
    case CLOSING
        if force >= C.forceThreshold
            state = record_gripper_close(now, state, C);
            state.gripperPwm = 0;
            state.gripperState = HOLDING;
        elseif now - state.gripperStartedAtMs >= C.closeTimeMs
            state = record_gripper_close(now, state, C);
            state = wait_for_gripper_clear(state);
        end
    case HOLDING
        % Deliberately hold with PWM 0, as in main.ino.
    case OPENING
        if now - state.gripperStartedAtMs >= state.gripperOpeningMs
            state.gripperClosingMs = 0;
            state.gripperReleased = true;
            state = wait_for_gripper_clear(state);
        end
    case WAIT_CLEAR
        if rangeUpdated
            if objectNear
                state.clearSamples = 0;
            else
                state.clearSamples = state.clearSamples + 1;
                if state.clearSamples >= 3
                    state.gripperState = READY;
                end
            end
        end
end
end

function state = record_gripper_close(now, state, C)
elapsed = now - state.gripperStartedAtMs;
remaining = max(0, C.fullOpenTimeMs - state.gripperClosingMs);
state.gripperClosingMs = state.gripperClosingMs + min(elapsed, remaining);
end

function state = wait_for_gripper_clear(state)
state.gripperPwm = 0;
state.gripperState = 4;
state.clearSamples = 0;
end

function output = gripper_velocity_command(state, C)
if state.gripperPwm == 0
    output = 0;
elseif state.gripperDirection == C.closeDirection
    output = state.gripperPwm / 255;
else
    output = -state.gripperPwm / 255;
end
end

function value = clamp(value, low, high)
value = max(low, min(value, high));
end

function name = state_name(value)
names = {'READY', 'CLOSING', 'HOLDING', 'OPENING', 'WAIT_CLEAR'};
name = names{value + 1};
end
