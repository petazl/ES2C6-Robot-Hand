function es2c6_live_block(block)
block.NumInputPorts = 0;
block.NumOutputPorts = 1;
block.SetPreCompPortInfoToDefaults;
block.OutputPort(1).Dimensions = 10;
% Five milliseconds divides the 20, 25 and 250 ms firmware schedules exactly.
block.SampleTimes = [0.005 0];
block.SimStateCompliance = 'DisallowSimState';
block.RegBlockMethod('Start',@start);
block.RegBlockMethod('Outputs',@outputs);
end

function start(~)
arm_live_io('reset');
end

function outputs(block)
block.OutputPort(1).Data = arm_live_io('tick',round(1000*block.CurrentTime));
end
