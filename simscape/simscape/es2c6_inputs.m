function trace = es2c6_inputs()
% Columns after time (seconds): joystick X, shoulder/elbow/wrist pot ADC,
% force ADC, echo width in us (zero is no echo), button down (0 or 1).
% Power settles for one second, then the controls move and grip.
trace = [ ...
    0.00 512 512 512 512  0   0 0
    1.05 800 600 430 580  0 500 0
    1.40 800 600 430 580 30 500 0
    1.50 512 600 430 580 30   0 1
    1.60 512 512 512 512  0   0 0
    2.00 512 512 512 512  0   0 0];
end
