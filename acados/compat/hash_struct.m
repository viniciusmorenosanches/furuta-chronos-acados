function h = hash_struct(s)
%HASH_STRUCT Replaces acados' (v0.6.0) hash_struct when MATLAB runs without Java.
%
%   The original computes an MD5 with java.security.MessageDigest. In MATLAB R2026b without
%   the JVM the attempt fails (acados only warns and returns ''), but it leaves the session
%   in a state where the next solver creation (acados_mex_create_*) crashes MATLAB with
%   "std::exception: invalid vector subscript". This version uses keyHash (R2022b+), no Java.
%   The hash only names the OCP and decides code reuse; it does not enter the solver.
%   setup_furuta adds this folder to the path only when usejava('jvm') is false.

skip = {'external_function_files_model', 'external_function_files_ocp', 'json_loaded'};
for i = 1:numel(skip)
    if isfield(s, skip{i})
        s = rmfield(s, skip{i});
    end
end
str = savejson(s);
h = lower(dec2hex(keyHash(str), 16));
end
