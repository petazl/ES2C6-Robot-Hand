function verify_measured_arm
here=fileparts(mfilename('fullpath')); addpath(here);
cd(fullfile(here,'generated'));
model='ES2C6_Controlled'; load_system(model);
add_payload(model);
set_param([model '/Virtual inputs'],'OutputAfterFinalValue','Holding final value');
save_system(model);
out=sim(model);
save('simulation_results.mat','out');
fprintf('SIMULATION PASSED, final time %.3f seconds\n',out.tout(end));
for k=0:3
    for n=1:3
        data=out.get(sprintf('joint%d_%d',k,n));
        assert(all(isfinite(data.signals.values),'all'));
        fprintf('joint%d_%d range %g to %g\n',k,n,min(data.signals.values,[],'all'),max(data.signals.values,[],'all'));
    end
end
close_system(model,0);
end
