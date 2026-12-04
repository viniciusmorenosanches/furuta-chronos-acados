function chronos_furuta_codegen(cfg, varargin)
%CHRONOS_FURUTA_CODEGEN Generates the C code of the qLPV NMPC + CHRONOS with MATLAB Coder.
%
%   CHRONOS_FURUTA_CODEGEN(cfg) builds the problem (CHRONOS_FURUTA_BUILD), saves it to
%   chronos/generated/chronos_furuta_data.mat and generates:
%     - MEX  chronos/generated/chronos_furuta_mex  (used in the simulation; times the C code)
%     - LIB  chronos/generated/lib/                (C code for embedding, e.g. ESP32)
%
%   Options (name/value pairs):
%     'mex'    (true)  generate the MEX
%     'lib'    (true)  generate the library C code (source only, not compiled)
%     'single' (false) single-precision library (float), as on the ESP32-S3
%
%   cfg.build.cflags (e.g. '-O3 -march=native') is appended to the MEX compiler flags,
%   after MATLAB's default -O2, so it takes precedence.
%
%   Run it again whenever the configuration changes (the problem is a compile-time
%   constant: fixed sizes and no dynamic allocation in the generated C).

if nargin < 1 || isempty(cfg), cfg = furuta_config(); end
op = struct('mex', true, 'lib', true, 'single', false);
for i = 1:2:numel(varargin), op.(varargin{i}) = varargin{i+1}; end

root = fileparts(fileparts(mfilename('fullpath')));
gen = fullfile(root, 'chronos', 'generated');
if ~exist(gen, 'dir'), mkdir(gen); end
addpath(gen);

datafile = fullfile(gen, 'chronos_furuta_data.mat');
chronos_furuta_build(cfg, datafile);
fprintf('CHRONOS: problem built (N = %d, Ts = %g s) -> %s\n', cfg.mpc.N, cfg.mpc.Ts, datafile);

% entry-point arguments: x (4x1), u_prev, ref (4x1), reset, method (1..4)
args = {zeros(4,1), 0, zeros(4,1), false, 0};

before = pwd;
restore = onCleanup(@() cd(before));
cd(gen);   % coder.load finds the .mat in the working folder

if op.mex
    clear chronos_furuta_mex
    c = coder.config('mex');
    c.IntegrityChecks = false;        % no index/size checks: times the "real" C code
    c.ResponsivenessChecks = false;
    c.ExtrinsicCalls = false;
    c.EnableDebugging = false;
    c.GenerateReport = false;
    c.EnableDynamicMemoryAllocation = false;
    if isfield(cfg, 'build') && ~isempty(cfg.build.cflags)
        c.PostCodeGenCommand = sprintf('chronos_add_cflags(buildInfo, ''%s'')', cfg.build.cflags);
    end
    t0 = tic;
    codegen('chronos_furuta_step', '-args', args, '-config', c, ...
            '-o', 'chronos_furuta_mex', '-d', fullfile(gen, 'codegen_mex'));
    fprintf('CHRONOS: MEX generated in %.0f s\n', toc(t0));
end

if op.lib
    c = coder.config('lib');
    c.TargetLang = 'C';
    c.GenCodeOnly = true;
    c.GenerateReport = true;
    c.EnableDynamicMemoryAllocation = false;
    c.SupportNonFinite = true;
    c.FilePartitionMethod = 'SingleFile';
    dlib = fullfile(gen, 'lib');
    t0 = tic;
    if op.single
        % single precision (-singleC: all arithmetic and data in single)
        dlib = [dlib '_single'];
        codegen('chronos_furuta_step', '-args', args, '-config', c, '-singleC', '-d', dlib);
    else
        codegen('chronos_furuta_step', '-args', args, '-config', c, '-d', dlib);
    end
    fprintf('CHRONOS: library C code in %s (%.0f s)\n', dlib, toc(t0));
end
end
