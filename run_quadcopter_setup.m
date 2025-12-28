
% run_quadcopter_setup.m
% Auto-setup script for Quadcopter Simulink model.
% What it does:
% 1) Adds current folder to MATLAB path
% 2) Attempts to run parameter scripts found in the project folder
% 3) Loads the Simulink model and sets its InitFcn to load the same parameter scripts
% 4) Checks that key variables (like m) exist in base workspace and reports status
% 5) Gives instructions to run the simulation
%
% Usage:
%   1) Put this file in the same folder as your Quadcopter files (Quadcopter_model.slx, quad_parameters.m, thongsodrone.m, ...)
%   2) In MATLAB, run: run_quadcopter_setup
%   3) Then in Simulink you can press Run; the model will auto-load the parameters each time.

function run_quadcopter_setup()
    % Ensure current folder is on path
    projectFolder = pwd;
    addpath(projectFolder);
    fprintf('Project folder added to path: %s\n', projectFolder);

    % Candidate parameter scripts (order matters if some define same variables)
    paramScripts = {'quad_parameters','thongsodrone','thongsodrone.m','Drone_Dynamic','Gain_Motor__to_Ftau','thongsodrone.m'};
    % Normalize by removing extensions for exist check
    scriptsToRun = {};

    for i = 1:length(paramScripts)
        s = paramScripts{i};
        if endsWith(s,'.m')
            [~,name,~] = fileparts(s);
        else
            name = s;
        end
        if exist(fullfile(projectFolder,[name '.m']),'file')==2
            scriptsToRun{end+1} = name; %#ok<AGROW>
        end
    end

    if isempty(scriptsToRun)
        warning('No parameter scripts found in the folder. Please ensure quad_parameters.m or thongsodrone.m exist.');
    else
        fprintf('Parameter scripts found (will be executed in order):\n');
        for i=1:length(scriptsToRun)
            fprintf('  %d) %s\n', i, scriptsToRun{i});
        end
    end

    % Try to run each script into base workspace
    for i=1:length(scriptsToRun)
        name = scriptsToRun{i};
        try
            fprintf('Running %s ... ', name);
            run(name); % runs in caller workspace, but inside function so variables go to current workspace
            % copy variables from function workspace to base workspace
            vars = whos;
            for k=1:length(vars)
                varname = vars(k).name;
                evalin('base', sprintf('assignin(''base'', ''%s'', %s);', varname, varname));
            end
            fprintf('done.\n');
        catch ME
            fprintf('FAILED: %s\n', ME.message);
        end
    end

    % Check for key variable 'm'
    has_m = evalin('base', 'exist(''m'',''var'')==1');
    if has_m
        mval = evalin('base','m');
        fprintf('Found variable m in base workspace. m = %g\n', mval);
    else
        warning('Variable ''m'' not found in base workspace. The Gravity block may error. Consider verifying parameter scripts.');
    end

    % Determine model name candidates and set InitFcn
    modelCandidates = {'Quadcopter_model_debug','Quadcopter_model'};
    foundModel = '';
    for i=1:length(modelCandidates)
        mdl = modelCandidates{i};
        if exist([mdl '.slx'],'file')==2 || exist([mdl '.mdl'],'file')==2
            foundModel = mdl;
            break;
        end
    end

    if isempty(foundModel)
        warning('No recognized Simulink model file found in folder. Please ensure Quadcopter_model.slx (or _debug) is present.');
        return;
    end

    % Compose InitFcn string (will call the parameter scripts when the model initializes)
    if ~isempty(scriptsToRun)
        initFcnStr = strjoin(scriptsToRun, ';');
    else
        initFcnStr = '';
    end

    try
        load_system(foundModel);
        fprintf('Loaded model: %s\n', foundModel);
        if ~isempty(initFcnStr)
            set_param(foundModel,'InitFcn',initFcnStr);
            fprintf('Set model InitFcn to: %s\n', initFcnStr);
            save_system(foundModel);
            fprintf('Saved model with updated InitFcn.\n');
        else
            fprintf('No InitFcn set because no parameter scripts found.\n');
        end
    catch ME
        warning('Failed to set InitFcn or load model: %s', ME.message);
    end

    fprintf('\nSetup complete.\n');
    fprintf('Now open the model in Simulink (e.g., open_system(''%s'')) and press Run.\n', foundModel);
    fprintf('If you still see "Variable ''m'' does not exist", run the parameter script(s) manually in the base workspace by typing:\n');
    for i=1:length(scriptsToRun)
        fprintf('   %s\n', scriptsToRun{i});
    end
    fprintf('\n');
end
