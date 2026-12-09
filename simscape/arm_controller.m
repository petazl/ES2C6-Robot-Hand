function arm_controller
% Local simulation only. The panel sends virtual ADC readings to Simscape.
model = 'ES2C6_Live';
existing = findall(groot,'Type','figure','Tag','ES2C6Panel');
if ~isempty(existing), figure(existing(1)); return; end
root = fullfile(fileparts(mfilename('fullpath')),'simscape');
addpath(root);
cd(fullfile(root,'generated'));
if ~isfile([model '.slx']), build_live_arm; end
load_system(model);
assert(strcmp(get_param(model,'SimulationStatus'),'stopped'),'Stop the existing live run first.');
paper = [0.96 0.97 0.98];
ink = [0.08 0.16 0.24];
teal = [0.01 0.39 0.36];
panel = uifigure('Name','ES2C6  |  Arm controller','Tag','ES2C6Panel', ...
    'Position',[40 55 430 658],'Resize','off','Color',paper);
label('Arm controller',20,610,270,24);
status = label('Starting',265,610,145,14);
status.HorizontalAlignment = 'right';
status.FontColor = teal;
label('BASE SPEED    /    Hold and drag, release to stop',21,570,390,13);
stick = uislider(panel,'Position',[35 554 360 3],'Limits',[-100 100], ...
    'MajorTicks',[-100 0 100],'MajorTickLabels',{'Left','Stop','Right'}, ...
    'MinorTicks',[],'Value',0,'Tag','Base');
stick.ValueChangingFcn = @(~,e)arm_live_io('set',[1 512+e.Value*(5.11+0.01*(e.Value<0))]);
stick.ValueChangedFcn = @(~,~)centerStick();
names = {'Shoulder','Elbow','Wrist'};
limits = repmat([0 180],3,1);
for k=1:3
    y = 476-(k-1)*76;
    label(names{k},20,y,140,16);
    readout(k) = label('90°',268,y,140,15);
    readout(k).HorizontalAlignment = 'right';
    pots(k) = uislider(panel,'Position',[35 y-10 360 3],'Limits',limits(k,:), ...
        'Value',90,'MajorTicks',[limits(k,1) 90 limits(k,2)],'MinorTicks',[], ...
        'Tag',names{k});
    pots(k).ValueChangingFcn = @(~,e)setPot(k,e.Value);
    pots(k).ValueChangedFcn = @(s,~)setPot(k,s.Value);
end
label('GRIPPER    /    Virtual sensors',20,246,320,13);
near = uicheckbox(panel,'Text','Object within 10 cm','Position',[21 210 210 30], ...
    'ValueChangedFcn',@(s,~)arm_live_io('set',[6 500*s.Value]),'Tag','Object');
release = uibutton(panel,'Text','Release','Position',[258 209 150 32], ...
    'ButtonPushedFcn',@(~,~)arm_live_io('release'),'Tag','Release');
forceText = label('Force sensor   0 ADC',20,174,385,14);
force = uislider(panel,'Position',[35 162 360 3],'Limits',[0 1023], ...
    'MajorTicks',[0 30 1023],'MajorTickLabels',{'','30  hold','1023'}, ...
    'MinorTicks',[],'Tag','Force');
force.ValueChangingFcn = @(~,e)setForce(e.Value);
force.ValueChangedFcn = @(s,~)setForce(s.Value);
motor = label('Waiting for simulation',20,93,390,15);
motor.FontColor = teal;
neutral = uibutton(panel,'Text','Centre arm controls','Position',[20 34 196 41], ...
    'ButtonPushedFcn',@(~,~)centreArm());
runButton = uibutton(panel,'Text','Stop','Position',[226 34 182 41], ...
    'FontColor',[1 1 1],'BackgroundColor',teal,'FontWeight','bold', ...
    'ButtonPushedFcn',@(~,~)toggleRun());
controls = {stick,pots(1),pots(2),pots(3),force,near,release,neutral};
clock = timer('ExecutionMode','fixedSpacing','Period',0.1,'BusyMode','drop', ...
    'TimerFcn',@(~,~)refresh());
panel.CloseRequestFcn = @(~,~)shutdown();
panel.DeleteFcn = @(~,~)cleanupTimer();
start(clock);
beginRun();

    function h = label(txt,x,y,w,size)
        h = uilabel(panel,'Text',txt,'Position',[x y w 32],'FontSize',size, ...
            'FontWeight','bold','FontColor',ink);
    end
    function setPot(index,degrees)
        adc = 1023*(degrees-limits(index,1))/diff(limits(index,:));
        arm_live_io('set',[index+1 adc]);
    end
    function centerStick()
        stick.Value = 0;
        arm_live_io('set',[1 512]);
    end
    function centreArm()
        centerStick();
        for j=1:3
            pots(j).Value = 90;
            setPot(j,90);
        end
    end
    function setForce(v)
        arm_live_io('set',[5 v]);
        forceText.Text = sprintf('Force sensor   %d ADC',round(v));
    end
    function beginRun()
        arm_live_io('reset');
        centreArm();
        near.Value = false;
        force.Value = 0;
        setForce(0);
        status.Text = 'Starting…';
        motor.Text = 'Loading the 3D arm…';
        drawnow limitrate nocallbacks
        try
            set_param(model,'SimulationCommand','start');
        catch err
            uialert(panel,err.message,'Simulation could not start');
            rethrow(err)
        end
    end
    function toggleRun()
        if strcmp(get_param(model,'SimulationStatus'),'stopped')
            beginRun();
        else
            centerStick();
            set_param(model,'SimulationCommand','stop');
        end
    end
    function refresh()
        if ~isvalid(panel), return; end
        if ~bdIsLoaded(model), delete(panel); return; end
        mode = get_param(model,'SimulationStatus');
        live = strcmp(mode,'running');
        stopped = strcmp(mode,'stopped');
        for n=1:numel(controls), controls{n}.Enable = live; end
        runButton.Enable = live || stopped;
        if stopped
            runButton.Text = 'Start';
            status.Text = 'Stopped';
        elseif live
            runButton.Text = 'Stop';
        else
            status.Text = 'Starting…';
        end
        f = arm_live_io('read');
        if isempty(f) || ~live, return; end
        if f(1) < 1000
            status.Text = 'Power settling';
            motor.Text = 'Waiting for servo startup�';
            return
        end
        status.Text = sprintf('Live   %.1f s',f(1)/1000);
        for j=1:3
            readout(j).Text = sprintf('Cmd   %.1f°',f(8+j));
        end
        states = {'Ready','Closing','Holding','Opening','Waiting for clearance'};
        motor.Text = sprintf('%s     |     PWM %d',states{f(8)+1},f(6));
    end
    function cleanupTimer()
        if isvalid(clock), stop(clock); delete(clock); end
    end
    function shutdown()
        centerStick();
        if bdIsLoaded(model) && ~strcmp(get_param(model,'SimulationStatus'),'stopped')
            set_param(model,'SimulationCommand','stop');
        end
        delete(panel);
    end
end
