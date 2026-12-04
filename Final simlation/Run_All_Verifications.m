function Run_All_Verifications(startStage)
% Run the team's verification scripts against one preserved final model.
folder = fileparts(mfilename('fullpath'));
addpath(folder);
addpath(fullfile(folder,'rpc_client'));
set(groot, 'defaultFigureVisible', 'off');
diary(fullfile(folder,'verification_diary.log'));
diary on;
fprintf('VERIFICATION_STARTED %s\n', char(datetime('now','TimeZone','America/New_York')));
fprintf('MATLAB_VERSION %s\n', version);
stages = {'Automated6PointVerification.m','Verify_R4_LoadStep.m', ...
          'Verify_R6_Thermal.m','Verify_R7_PeakVoltages.m'};
if nargin == 0, startStage = 1; end
assert(startStage >= 1 && startStage <= numel(stages));
completed = stages(1:startStage-1);
for k = startStage:numel(stages)
    stage = stages{k};
    write_status(folder,'running',stage,completed,'');
    fprintf('\n===== STAGE %d/%d: %s =====\n', k, numel(stages), stage);
    started = tic;
    try
        execute_script(fullfile(folder,stage));
        completed{end+1} = stage; %#ok<AGROW>
        fprintf('STAGE_COMPLETE %s elapsed_s=%.3f\n',stage,toc(started));
        close all;
    catch err
        fprintf(2,'STAGE_FAILED %s\n%s\n',stage,getReport(err,'extended','hyperlinks','off'));
        write_status(folder,'failed',stage,completed,getReport(err,'extended','hyperlinks','off'));
        diary off;
        rethrow(err);
    end
end
write_status(folder,'complete','',completed,'');
fprintf('ALL_VERIFICATIONS_COMPLETE\n');
diary off;
end

function execute_script(scriptPath)
% Script clear/clc statements affect only this temporary workspace.
run(scriptPath);
end

function write_status(folder,state,stage,completed,message)
s = struct('state',state,'stage',stage,'completed',{completed}, ...
           'timestamp',char(datetime('now','TimeZone','America/New_York')), ...
           'message',message);
f = fopen(fullfile(folder,'status.json'),'w');
assert(f>=0,'Cannot write status file');
cleanup = onCleanup(@() fclose(f));
fprintf(f,'%s',jsonencode(s));
end
