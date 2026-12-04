function chronos_add_cflags(buildInfo, flags)
%CHRONOS_ADD_CFLAGS PostCodeGenCommand hook: appends C compiler flags to the MEX build.
%   Used by CHRONOS_FURUTA_CODEGEN when cfg.build.cflags is set (e.g. '-O3 -march=native').
buildInfo.addCompileFlags(flags);
fprintf('CHRONOS: extra compile flags for the MEX: %s\n', flags);
end
