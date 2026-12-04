function M = furuta_metrics(L)
%FURUTA_METRICS Metrics of one simulated run (same definitions as ensaio_real/graficos.py).
%
%   M = FURUTA_METRICS(L), with L from SIM_FURUTA. theta2 is what the controller saw
%   (0 = upright), wrapped to (-pi, pi].
%     swung_up  - true if |theta2| < 0.3 rad at some instant
%     t_up      - first instant with |theta2| < 0.3 rad [s]
%     capture   - start of the first interval of >= 1 s with |theta2| < 0.35 rad [s]
%     upright   - % of the time upright (|theta2| < 0.35) after t_up
%     falls     - exits from the upright region after t_up
%     rms_t2    - RMS of theta2 while balancing (upright, 1 s after t_up) [deg]
%     rms_du    - RMS of du while balancing
%     max_t1    - max |theta1| [rad]
%     tc_mean, tc_max, tc_p99 [ms], above_Ts [%] - NMPC computation time
%     nqp_mean, nit_mean - outer (QPs / SQP) and inner (Newton / HPIPM) iterations per sample

UPRIGHT = 0.35; CAPTURE = 0.3;
ok = ~isnan(L.u);
t = L.t(ok); th = L.x(2,ok); u = L.u(ok); th1 = L.x(1,ok);
w = th - 2*pi*floor((th + pi)/(2*pi));
up = abs(w) < UPRIGHT;

M.swung_up = false; M.t_up = NaN; M.capture = NaN; M.upright = NaN; M.falls = NaN;
M.rms_t2 = NaN; M.rms_du = NaN;
M.max_t1 = max(abs(th1));
i_up = find(abs(w) < CAPTURE, 1);
if ~isempty(i_up)
    M.swung_up = true;
    t_up = t(i_up);
    M.t_up = t_up;
    [i0, i1] = intervals(up);
    dur = t(i1) - t(i0);
    j = find(dur >= 1.0, 1);
    if ~isempty(j), M.capture = t(i0(j)); end
    M.falls = sum(i1 < numel(t) & t(i1) > t_up);
    after = t >= t_up;
    M.upright = 100*mean(up(after));
    msk = up & (t > t_up + 1.0);
    if any(msk)
        M.rms_t2 = rad2deg(sqrt(mean(w(msk).^2)));
        du = diff([u(1), u]);
        M.rms_du = sqrt(mean(du(msk).^2));
    end
end

tc = L.tc_ms(ok);
M.tc_mean = mean(tc);
M.tc_max = max(tc);
s = sort(tc);
M.tc_p99 = s(max(1, ceil(0.99*numel(s))));
M.above_Ts = 100*mean(tc > 1e3*(L.t(2) - L.t(1)));
M.tc_int_mean = mean(L.tc_int_ms(ok));
M.nqp_mean = mean(L.n_qp(ok));
M.nit_mean = mean(L.n_it(ok));
M.finite = L.finite;
end

function [i0, i1] = intervals(mask)
d = diff([false, mask(:)', false]);
i0 = find(d == 1);
i1 = find(d == -1) - 1;
end
