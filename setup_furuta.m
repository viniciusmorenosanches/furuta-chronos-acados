function root = setup_furuta()
%SETUP_FURUTA Adds the project folders, CHRONOS and (if installed) acados to the path.
%
%   Run once per MATLAB session, from any folder. Returns the project root.

root = fileparts(mfilename('fullpath'));
addpath(fullfile(root, 'config'), fullfile(root, 'model'), fullfile(root, 'chronos'), ...
        fullfile(root, 'acados'), fullfile(root, 'sim'));

gen = fullfile(root, 'chronos', 'generated');
if ~exist(gen, 'dir'), mkdir(gen); end
addpath(gen);

chronos = fullfile(root, 'external', 'CHRONOS-MPC');
if ~exist(fullfile(chronos, 'solver', 'mpc_solve.m'), 'file')
    error(['CHRONOS not found in %s.\nClone it with:\n' ...
           '  git clone https://github.com/arielmb94/CHRONOS-MPC external/CHRONOS-MPC\n' ...
           '  git -C external/CHRONOS-MPC checkout fdb0e84'], chronos);
end
addpath(genpath(fullfile(chronos, 'mpc_definition_api')), genpath(fullfile(chronos, 'solver')));

% acados (optional): MATLAB interface + CasADi
acados = fullfile(root, 'external', 'acados');
if exist(fullfile(acados, 'interfaces', 'acados_matlab_octave'), 'dir')
    setenv('ACADOS_INSTALL_DIR', acados);
    addpath(fullfile(acados, 'interfaces', 'acados_matlab_octave'));
    addpath(fullfile(acados, 'external', 'jsonlab'));
    setenv('ENV_RUN', 'true');
    casadi = fullfile(acados, 'external', 'casadi-matlab');
    if exist(casadi, 'dir'), addpath(casadi); end
    if ~usejava('jvm')
        % without Java, acados' hash_struct breaks the session (see acados/compat/hash_struct.m)
        addpath(fullfile(root, 'acados', 'compat'));
    end
    if ispc
        % acados builds each solver with cmake + MATLAB's MinGW (the same used for the MEX)
        extra = {fullfile(acados, 'lib')};
        d = dir(fullfile(root, 'external', 'tools', 'cmake-*'));
        if ~isempty(d), extra{end+1} = fullfile(d(1).folder, d(1).name, 'bin'); end
        cc = mex.getCompilerConfigurations('C', 'Selected');
        if ~isempty(cc), extra{end+1} = fullfile(cc.Location, 'bin'); end
        for i = 1:numel(extra)
            if ~contains(getenv('PATH'), extra{i})
                setenv('PATH', [extra{i} ';' getenv('PATH')]);
            end
        end
    else
        setenv('LD_LIBRARY_PATH', [fullfile(acados, 'lib') ':' getenv('LD_LIBRARY_PATH')]);
    end
end
end
