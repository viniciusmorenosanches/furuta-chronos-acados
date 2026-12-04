function make_experiment_figures(tag)
%MAKE_EXPERIMENT_FIGURES Figures and table of the experiments on the real pendulum (Sec. 6 of the paper).
%
%   MAKE_EXPERIMENT_FIGURES(tag) reads experiments/data/<tag>/ (written by experiments/run_campaign.py; default:
%   the newest folder). Runs excluded by the criteria of <tag>/exclusions.md (disturbed, not started) are not in
%   runs.csv. Every valid run counts in the success rates: balanced (captured and held) and clean (balanced with
%   no fall). Swing-up time, upright fraction, falls and RMS are medians over the balanced runs; t_c is over all
%   valid runs. For each arm the representative run is its balanced run with the swing-up time closest to the
%   arm's median. Writes, to paper/LPVS27_Furuta_CHRONOS/img (or results/), with .png previews in results/:
%     exp_states  - theta1, theta2 and u of the representative run of each arm
%     exp_timing  - (a) t_c per sample of those runs, (b) distribution of t_c over all runs
%     exp_temp    - swing-up time and falls against the driver temperature at the start of each run
%   and results/exp_table.tex (Table 4) and results/exp_summary.md (all numbers, per run and per arm).
%   The metrics are those of the simulation (sim/furuta_metrics.m).

root = setup_furuta();
data = fullfile(root, 'experiments', 'data');
if nargin < 1 || isempty(tag)
    d = dir(data); d = d([d.isdir] & ~startsWith({d.name}, '.'));
    [~, i] = max([d.datenum]); tag = d(i).name;
end
dd = fullfile(data, tag);
T = readtable(fullfile(dd, 'runs.csv'), 'TextType', 'string', 'Delimiter', ',');
T = T(T.file ~= "" & ~ismissing(T.file), :);
arms = intersect(["esp32", "chronos_pc6", "chronos_pc", "acados_pc"], unique(T.arm), 'stable');
label = containers.Map({'esp32', 'chronos_pc6', 'chronos_pc', 'acados_pc'}, ...
                       {'CHRONOS (ESP32), N6', 'CHRONOS (PC), N6', 'CHRONOS (PC), N40', 'acados (PC), N40'});

%% load and evaluate every run
R = struct('arm', {}, 'round', {}, 'L', {}, 'M', {}, 'temp', {});
for i = 1:height(T)
    S = load(fullfile(dd, T.file(i)));
    L = struct();
    L.t = row(S.t); L.u = row(S.u); L.a = row(S.a);
    L.x = [row(S.theta1); row(S.theta2_ctl); row(S.dtheta1); row(S.dtheta2_ctl)];
    % same convention as the simulation figures: upright at the end of the run = 0 (hanging at the start = +-pi)
    L.x(2,:) = L.x(2,:) - 2*pi*round(L.x(2,end)/(2*pi));
    L.tc_ms = row(S.t_calc_ms); L.tc_int_ms = NaN(size(L.t));
    L.n_qp = row(S.n_qp); L.n_it = row(S.n_it); L.finite = true;
    L.dur = S.duracao; if isnan(L.dur), L.dur = L.t(end); end
    temp = [NaN NaN];
    if isfield(S, 'temp_driver_ini'), temp = [double(S.temp_driver_ini) double(S.temp_driver_fim)]; end
    R(end+1) = struct('arm', T.arm(i), 'round', T.round(i), 'L', L, 'M', furuta_metrics(L), 'temp', temp); %#ok<AGROW>
end

%% representative run of each arm: balanced, swing-up time closest to the arm's median
repk = zeros(1, numel(arms));
for a = 1:numel(arms)
    k = find([R.arm] == arms(a));
    c = arrayfun(@(z) z.M.capture, R(k));
    ok = ~isnan(c);
    [~, j] = min(abs(c - median(c(ok))) + Inf*~ok);
    repk(a) = k(j);
    fprintf('Representative run of %s: round %d (swing-up %.2f s, median %.2f s)\n', label(char(arms(a))), ...
            R(k(j)).round, c(j), median(c(ok)));
end

%% summary per arm
s = strings(0);
s(end+1) = sprintf('# Real pendulum: %s (%d runs)\n', tag, numel(R));
s(end+1) = ['Balanced = captured and held; clean = balanced with no fall. Swing-up, upright, falls and RMS: ' ...
             'median over the balanced runs (range of the swing-up time in parentheses). t_c: all valid runs.'];
s(end+1) = '';
s(end+1) = '| arm | balanced | clean | swing-up [s] | upright [%] | falls | RMS theta2 [deg] | t_c mean / median / p99 / max [ms] | t_c > Ts [%] | QPs or SQP it. | driver [degC] |';
s(end+1) = '|---|---|---|---|---|---|---|---|---|---|---|';
A = struct();
for a = 1:numel(arms)
    q = R([R.arm] == arms(a));
    M = [q.M];
    bal = ~isnan([M.capture]);
    clean = bal & [M.falls] == 0;
    tc = cell2mat(arrayfun(@(z) z.L.tc_ms(~isnan(z.L.tc_ms)), q, 'UniformOutput', false));
    tcs = sort(tc);
    tp = reshape([q.temp], 2, []);
    A(a).name = label(char(arms(a)));
    A(a).n = numel(q); A(a).nbal = sum(bal); A(a).nclean = sum(clean);
    A(a).cap = median([M(bal).capture]); A(a).cap_rng = [min([M(bal).capture]) max([M(bal).capture])];
    A(a).up = median([M(bal).upright]); A(a).falls = median([M(bal).falls]);
    A(a).rms = median([M(bal).rms_t2]);
    A(a).tc = [mean(tc) median(tc) tcs(ceil(0.99*numel(tcs))) max(tc)];
    A(a).above = 100*mean(tc > 20);
    A(a).nqp = mean([M.nqp_mean]);
    A(a).temp = [min(tp(:)) max(tp(:))];
    s(end+1) = sprintf('| %s | %d/%d | %d/%d | %.2f (%.2f-%.2f) | %.0f | %.0f | %.2f | %.2f / %.2f / %.2f / %.2f | %.2f | %.2f | %.0f-%.0f |', ...
        A(a).name, A(a).nbal, A(a).n, A(a).nclean, A(a).n, A(a).cap, A(a).cap_rng, A(a).up, A(a).falls, A(a).rms, ...
        A(a).tc, A(a).above, A(a).nqp, A(a).temp); %#ok<AGROW>
end
s(end+1) = sprintf('\nRepresentative runs: %s.\n', strjoin(arrayfun(@(a) sprintf('%s round %d', A(a).name, ...
    R(repk(a)).round), 1:numel(arms), 'UniformOutput', false), '; '));
s(end+1) = '| round | arm | swing-up [s] | upright [%] | falls | RMS theta2 [deg] | t_c mean / max [ms] | driver start / end [degC] |';
s(end+1) = '|---|---|---|---|---|---|---|---|';
for k = 1:numel(R)
    M = R(k).M;
    s(end+1) = sprintf('| %d | %s | %.2f | %.0f | %d | %.2f | %.2f / %.2f | %.1f / %.1f |', R(k).round, label(char(R(k).arm)), ...
        M.capture, M.upright, M.falls, M.rms_t2, M.tc_mean, M.tc_max, R(k).temp); %#ok<AGROW>
end
ex = fullfile(dd, 'exclusions.md');
if exist(ex, 'file'), s = [s, "", readlines(ex)']; end
writelines(s, fullfile(root, 'results', 'exp_summary.md'));
fprintf('%s\n', s(1:5+numel(arms)));

%% Table 4 (LaTeX)
c = @(f) strjoin(arrayfun(f, 1:numel(A), 'UniformOutput', false), ' & ');
tex = strings(0);
tex(end+1) = sprintf('\\begin{tabular}{l%s}', repmat('c', 1, numel(A)));
tex(end+1) = '\hline';
tex(end+1) = sprintf(' & %s \\\\', c(@(a) A(a).name));
tex(end+1) = '\hline';
tex(end+1) = sprintf('Balanced runs & %s \\\\', c(@(a) sprintf('$%d/%d$', A(a).nbal, A(a).n)));
tex(end+1) = sprintf('Swing-up with no fall & %s \\\\', c(@(a) sprintf('$%d/%d$', A(a).nclean, A(a).n)));
tex(end+1) = sprintf('Swing-up time [s] & %s \\\\', c(@(a) sprintf('$%.2f$', A(a).cap)));
tex(end+1) = sprintf('Falls & %s \\\\', c(@(a) sprintf('$%.0f$', A(a).falls)));
tex(end+1) = sprintf('Upright [\\%%] & %s \\\\', c(@(a) sprintf('$%.0f$', A(a).up)));
tex(end+1) = sprintf('RMS of $\\theta_2$ in upright [$^\\circ$] & %s \\\\', c(@(a) sprintf('$%.2f$', A(a).rms)));
tex(end+1) = sprintf('$\\overline{t}_c$ [ms] & %s \\\\', c(@(a) sprintf('$%.2f$', A(a).tc(1))));
tex(end+1) = sprintf('99th perc. / max $t_c$ [ms] & %s \\\\', c(@(a) sprintf('$%.1f$ / $%.1f$', A(a).tc(3:4))));
tex(end+1) = sprintf('Samples with $t_c > T_s$ [\\%%] & %s \\\\', c(@(a) sprintf('$%.1f$', A(a).above)));
tex(end+1) = sprintf('Driver temperature [$^\\circ$C] & %s \\\\', c(@(a) sprintf('$%.0f$--$%.0f$', A(a).temp)));
tex(end+1) = '\hline';
tex(end+1) = '\end{tabular}';
writelines(tex, fullfile(root, 'results', 'exp_table.tex'));

%% figures
outdir = fullfile(root, 'paper', 'LPVS27_Furuta_CHRONOS', 'img');
if ~exist(outdir, 'dir'), outdir = fullfile(root, 'results'); end
set(groot, 'defaultAxesFontSize', 8, 'defaultTextInterpreter', 'latex', ...
    'defaultAxesTickLabelInterpreter', 'latex', 'defaultLegendInterpreter', 'latex');
Ts = 0.02;

% Fig.: closed loop of the representative run of each arm
f = new_figure(3.5, 3.6);   % 3.2 of the simulation figure + the legend above
tl = tiledlayout(f, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = gobjects(3, 1);
for p = 1:3, ax(p) = nexttile(tl); hold(ax(p), 'on'); grid(ax(p), 'on'); box(ax(p), 'on'); end
th2 = [];
for a = 1:numel(arms)
    L = R(repk(a)).L;
    cl = color_of(arms(a)); st = style_of(arms(a));
    plot(ax(1), L.t, L.x(1,:), st, 'Color', cl, 'LineWidth', 0.8);
    plot(ax(2), L.t, L.x(2,:), st, 'Color', cl, 'LineWidth', 0.8, 'DisplayName', A(a).name);
    plot(ax(3), L.t, L.u, st, 'Color', cl, 'LineWidth', 0.6);
    th2 = [th2 L.x(2,:)]; %#ok<AGROW>
end
if any(arms == "esp32")   % only the embedded firmware applies the 45 deg step of theta1 at half of the run
    L = R(repk(arms == "esp32")).L;
    plot(ax(1), L.t, 45*pi/180*(L.t >= L.dur/2), ':k', 'LineWidth', 0.8);
    plot(ax(2), NaN, NaN, ':k', 'LineWidth', 0.8, 'DisplayName', 'Reference (ESP32)');
end
ylabel(ax(1), '$\theta_1$ [rad]'); ylabel(ax(2), '$\theta_2$ [rad]'); ylabel(ax(3), '$u$ [N\,m]');
xlabel(ax(3), 'Time [s]');
title(ax(1), '(a)', 'FontWeight', 'normal'); title(ax(2), '(b)', 'FontWeight', 'normal');
title(ax(3), '(c)', 'FontWeight', 'normal');
lo = floor(min(th2)/pi + 0.1); hi = ceil(max(th2)/pi - 0.1);
ylim(ax(2), [min(lo*pi, min(th2)) max(hi*pi, max(th2))]);
tk = lo:hi; if numel(tk) > 4, tk = tk(mod(tk, 2) == 0 | tk == lo); end
yticks(ax(2), tk*pi); yticklabels(ax(2), arrayfun(@pi_label, tk, 'UniformOutput', false));
ylim(ax(3), [-2.75 2.75]);
lg = legend(ax(2), 'NumColumns', 2, 'Box', 'off', 'FontSize', 7); lg.Layout.Tile = 'north';   % 5 entries: above, as in the t_c figures
linkaxes(ax, 'x'); xlim(ax(1), [0 L.t(end)]);
save_fig(f, fullfile(outdir, 'exp_states'));

% Fig.: computation time (representative runs and all runs)
f = new_figure(3.5, 2.8);
tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax1 = nexttile(tl); hold on; grid on; box on;
for a = 1:numel(arms)
    L = R(repk(a)).L;
    stairs(ax1, L.t, L.tc_ms, style_of(arms(a)), 'Color', color_of(arms(a)), 'LineWidth', 0.7, ...
           'DisplayName', A(a).name);
end
set(ax1, 'YScale', 'log'); ylim(ax1, [0.1 30]); yticks(ax1, [0.1 1 10]); yticklabels(ax1, {'0.1', '1', '10'});
yline(ax1, 1e3*Ts, ':k', 'HandleVisibility', 'off'); xlim(ax1, [0 L.t(end)]);
text(ax1, 0.99*L.t(end), 1e3*Ts, '$T_s$', 'VerticalAlignment', 'top', 'HorizontalAlignment', 'right', 'FontSize', 8);
ylabel(ax1, '$t_c$ [ms]'); xlabel(ax1, 'Time [s]');
title(ax1, '(a) Computational time per sample', 'FontWeight', 'normal');
lg = legend(ax1, 'NumColumns', 2, 'Box', 'off'); lg.Layout.Tile = 'north';
ax2 = nexttile(tl); hold on; grid on; box on;
for a = 1:numel(arms)
    q = R([R.arm] == arms(a));
    tc = sort(cell2mat(arrayfun(@(z) z.L.tc_ms(~isnan(z.L.tc_ms)), q, 'UniformOutput', false)));
    stairs(ax2, tc, (1:numel(tc))/numel(tc), style_of(arms(a)), 'Color', color_of(arms(a)), 'LineWidth', 0.9);
end
set(ax2, 'XScale', 'log'); xline(ax2, 1e3*Ts, ':k');
xlim(ax2, [0.1 30]); xticks(ax2, [0.1 1 10]); xticklabels(ax2, {'0.1', '1', '10'});
text(ax2, 1e3*Ts, 0.05, '$T_s$\ ', 'HorizontalAlignment', 'right', 'VerticalAlignment', 'bottom', 'FontSize', 8);
xlabel(ax2, '$t_c$ [ms]'); ylabel(ax2, 'Fraction of samples');
title(ax2, sprintf('(b) Distribution of $t_c$ over all %d runs', numel(R)), 'FontWeight', 'normal');
save_fig(f, fullfile(outdir, 'exp_timing'));

% Fig.: conditions, swing-up time and falls against the driver temperature at the start of each run
f = new_figure(3.5, 2.6);
tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax1 = nexttile(tl); hold on; grid on; box on;
ax2 = nexttile(tl); hold on; grid on; box on;
for a = 1:numel(arms)
    q = R([R.arm] == arms(a));
    tp = arrayfun(@(z) z.temp(1), q); cp = arrayfun(@(z) z.M.capture, q); fl = arrayfun(@(z) z.M.falls, q);
    mk = marker_of(arms(a));
    plot(ax1, tp, cp, mk, 'Color', color_of(arms(a)), 'MarkerSize', 4, 'DisplayName', A(a).name);
    plot(ax1, tp(isnan(cp)), 0*tp(isnan(cp)) + 10.5, 'x', 'Color', color_of(arms(a)), 'MarkerSize', 5, ...
         'HandleVisibility', 'off');   % not balanced
    plot(ax2, tp, fl, mk, 'Color', color_of(arms(a)), 'MarkerSize', 4, 'HandleVisibility', 'off');
end
ylabel(ax1, 'Swing-up [s]'); ylabel(ax2, 'Falls'); xlabel(ax2, 'Driver temperature at the start [$^\circ$C]');
ylim(ax1, [0 11]); linkaxes([ax1 ax2], 'x');
lg = legend(ax1, 'NumColumns', 2, 'Box', 'off', 'FontSize', 7); lg.Layout.Tile = 'north';
save_fig(f, fullfile(outdir, 'exp_temp'));
fprintf('Figures in %s; table in results/exp_table.tex\n', outdir);
end

function v = row(v)
v = double(v(:)');
end

function s = pi_label(n)
switch n
    case 0,  s = '$0$';
    case 1,  s = '$\pi$';
    case -1, s = '$-\pi$';
    otherwise, s = sprintf('$%d\\pi$', n);
end
end

function c = color_of(arm)
% as the simulation figures: CHRONOS iterative N40 blue, acados RTI orange dashed; CHRONOS N6 (not in the
% simulation) purple, solid on the ESP32 and dotted on the PC (same controller, other hardware)
pal = struct('esp32', '#7b5cd6', 'chronos_pc6', '#7b5cd6', 'chronos_pc', '#257de0', 'acados_pc', '#f47230');
h = pal.(char(arm));
c = sscanf(h(2:end), '%2x%2x%2x')'/255;
end

function s = style_of(arm)
if startsWith(arm, 'acados'), s = '--'; elseif arm == "chronos_pc6", s = ':'; else, s = '-'; end
end

function m = marker_of(arm)
switch char(arm)
    case 'esp32', m = 'o';
    case 'chronos_pc6', m = 's';
    case 'chronos_pc', m = '^';
    otherwise, m = 'd';
end
end

function f = new_figure(w, h)
f = figure('Color', 'w', 'Units', 'inches', 'Position', [1 1 w h]);
end

function save_fig(f, base)
exportgraphics(f, [base '.eps'], 'ContentType', 'vector');
[~, name] = fileparts(base);
exportgraphics(f, fullfile(fileparts(mfilename('fullpath')), 'results', [name '.png']), 'Resolution', 200);
end
