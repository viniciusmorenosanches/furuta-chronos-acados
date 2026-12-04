function install_acados(target)
%INSTALL_ACADOS Builds acados (v0.6.0) in external/acados and downloads CasADi and t_renderer.
%
%   Prerequisites (once):
%     git clone --branch v0.6.0 --depth 1 https://github.com/acados/acados.git external/acados
%     git -C external/acados submodule update --init --depth 1 external/blasfeo external/hpipm
%     CMake: on the PATH or portable in external/tools/cmake-*/bin (zip from cmake.org)
%   Compiler: MATLAB's MinGW-w64 (mex -setup C), the same one that builds the MEX files.
%
%   INSTALL_ACADOS(target) selects the linear-algebra target (BLASFEO/HPIPM):
%     'X64_INTEL_HASWELL' (default) AVX2/FMA assembly kernels, recommended by acados for
%                         performance on x86-64 (any CPU with AVX2: Intel >= 2013, AMD Zen)
%     'X64_AUTOMATIC'     BLASFEO detects the CPU
%     'GENERIC'           plain C (the same as the ESP32 firmware; slower on a PC)
%
%   Uses the official installer (interfaces/acados_matlab_octave/acados_install_windows.m),
%   static libraries and no OpenMP (CHRONOS also runs on 1 core).
%   After changing the target, regenerate the solvers (acados_furuta_ocp): the MEX files
%   link the libraries statically.

if nargin < 1 || isempty(target), target = 'X64_INTEL_HASWELL'; end
switch target
    case 'GENERIC',            hp = 'GENERIC';
    case 'X64_INTEL_HASWELL',  hp = 'AVX';
    otherwise,                 hp = 'X64_AUTOMATIC';
end
root = fileparts(fileparts(mfilename('fullpath')));
acados = fullfile(root, 'external', 'acados');
if ~exist(fullfile(acados, 'CMakeLists.txt'), 'file')
    error('acados not found in %s (see the header of this file).', acados);
end

% portable CMake, if present
d = dir(fullfile(root, 'external', 'tools', 'cmake-*'));
if ~isempty(d)
    setenv('PATH', [fullfile(d(1).folder, d(1).name, 'bin') ';' getenv('PATH')]);
end
[st, out] = system('cmake --version');
if st ~= 0
    error('CMake not found. Put it on the PATH or in external/tools/.');
end
fprintf('%s', out);

addpath(fullfile(acados, 'interfaces', 'acados_matlab_octave'));
before = pwd;
restore = onCleanup(@() cd(before));
acados_install_windows(['-DBUILD_SHARED_LIBS=OFF -DACADOS_WITH_OSQP=OFF -DACADOS_WITH_OPENMP=OFF ' ...
                        '-DBLASFEO_TARGET=' target ' -DHPIPM_TARGET=' hp ' -DCMAKE_POLICY_VERSION_MINIMUM=3.5']);
% the generic MEX interface (ocp_get, ocp_set, ...) links the libraries: rebuild it
d = dir(fullfile(root, 'acados', 'generated', '*', 'build', ['ocp_*.' mexext]));
for i = 1:numel(d), delete(fullfile(d(i).folder, d(i).name)); end
end
