%MAKE_PAPER_FIGURES Simulation figures of the paper, from results/comparison.mat.
%
%   Run compare_chronos_acados first. This script picks a representative run (the seed whose
%   swing-up times are closest to the medians of the controllers shown), re-runs the three
%   CHRONOS methods on it to log the estimated scheduling trajectory (same closed loop, so
%   the same trajectories), and writes four column-width .eps files to paper/.../img (or
%   results/), with .png previews in results/:
%     sim_methods_states, sim_methods_timing, sim_chronos_acados_states, sim_chronos_acados_timing
%   The data of the re-run is saved in results/paper_figures_data.mat (delete it to re-run).

clear; clc;
root = setup_furuta();
D = load(fullfile(root, 'results', 'comparison.mat'));
R = D.R; cfg = D.cfg; seeds = D.seeds;
outdir = fullfile(root, 'paper', 'LPVS27_Furuta_CHRONOS', 'img');
if ~exist(outdir, 'dir'), outdir = fullfile(root, 'results'); end

names = {R.name};
idx = @(n) find(strcmp(names, n), 1);
methods = {'CHRONOS warm-start', 'CHRONOS Taylor', 'CHRONOS iterative'};
versus  = {'CHRONOS iterative', 'acados RTI', 'acados SQP5'};
timing  = {'CHRONOS warm-start', 'CHRONOS iterative', 'acados RTI', 'acados SQP5'};
label = containers.Map( ...
    {'CHRONOS warm-start', 'CHRONOS Taylor', 'CHRONOS iterative', 'acados RTI', 'acados SQP5'}, ...
    {'Warm-start', 'Taylor', 'Iterative', 'acados RTI', 'acados SQP'});
label_vs = containers.Map( ...
    {'CHRONOS warm-start', 'CHRONOS iterative', 'acados RTI', 'acados SQP5'}, ...
    {'CHRONOS warm-start', 'CHRONOS iterative', 'acados RTI', 'acados SQP'});

%% representative run
shown = unique([methods versus]);
cap = zeros(numel(shown), numel(seeds));
for a = 1:numel(shown)
    cap(a,:) = [R(idx(shown{a})).met.capture];
end
dev = sum(abs(cap - median(cap, 2, 'omitnan'))./median(cap, 2, 'omitnan'), 1);
dev(any(isnan(cap), 1)) = Inf;
[~, j] = min(dev);
fprintf('Representative run: seed %d (swing-up: %s)\n', seeds(j), ...
        strjoin(arrayfun(@(a) sprintf('%s %.2f s', shown{a}, cap(a,j)), 1:numel(shown), 'UniformOutput', false), ', '));

%% scheduling-trajectory norms (re-run of the three methods on seed j)
% saved in results/paper_figures_data.mat; delete that file to re-run
datafile = fullfile(root, 'results', 'paper_figures_data.mat');
if exist(datafile, 'file') && load(datafile).seed == seeds(j)
    P_norm = load(datafile).P_norm;
else
    chronos_furuta_codegen(cfg, 'lib', false);
    P_norm = struct('method', methods, 'estimate', [], 'true', []);
    for a = 1:numel(methods)
        mt = erase(methods{a}, 'CHRONOS ');
        n = ChronosFurutaNMPC(cfg, mt);
        n.reset([0; -pi; 0; 0]); n.step([0; -pi; 0; 0], zeros(4,1));
        L = sim_furuta(cfg, n, seeds(j));
        assert(max(abs(L.x(:) - R(idx(methods{a})).log(j).x(:))) < 1e-9, 'run differs from comparison.mat');
        P_norm(a).estimate = L.P_norm;
        P_norm(a).true = true_P_norm(cfg, L.x);
    end
    seed = seeds(j);
    save(datafile, 'P_norm', 'seed');
end
Pn = struct('est', {P_norm.estimate}, 'true', {P_norm.true});

%% numbers quoted in the text
it = R(idx('CHRONOS iterative'));
nq = cell2mat(arrayfun(@(L, M) L.n_qp(L.t > M.capture + 1), it.log, it.met, 'UniformOutput', false));
fprintf('Iterative: %.1f%% of the samples after the swing-up use a single QP (max %d QPs)\n', ...
        100*mean(nq == 1), max(cell2mat(arrayfun(@(L) L.n_qp, it.log, 'UniformOutput', false))));

%% figures
set(groot, 'defaultAxesFontSize', 8, 'defaultTextInterpreter', 'latex', ...
    'defaultAxesTickLabelInterpreter', 'latex', 'defaultLegendInterpreter', 'latex');
Ts = cfg.mpc.Ts;

% Fig.: closed loop of the three methods
f = states_figure(R, cfg, methods, label, j);
save_pdf(f, fullfile(outdir, 'sim_methods_states'));

% Fig.: computation time and scheduling-trajectory norms of the three methods
f = new_figure(3.5, 2.6);
tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax1 = nexttile(tl); hold on; grid on; box on;
for a = 1:numel(methods)
    L = R(idx(methods{a})).log(j);
    stairs(ax1, L.t, L.tc_ms, '-', 'Color', color_of(methods{a}), 'LineWidth', 0.7, ...
           'DisplayName', label(methods{a}));
end
log_ticks(ax1); ylim(ax1, [0.1 10]); ylabel(ax1, '$t_c$ [ms]');
title(ax1, '(a) Computational time per sample', 'FontWeight', 'normal');
lg = legend(ax1, 'NumColumns', 3, 'Box', 'off'); lg.Layout.Tile = 'north';
ax2 = nexttile(tl); hold on; grid on; box on;
for a = 1:numel(methods)
    L = R(idx(methods{a})).log(j);
    plot(ax2, L.t, Pn(a).true, '-', 'Color', color_of(methods{a}), 'LineWidth', 0.8, 'HandleVisibility', 'off');
    plot(ax2, L.t, Pn(a).est, '--', 'Color', color_of(methods{a}), 'LineWidth', 0.8, 'HandleVisibility', 'off');
end
ylabel(ax2, '$\|P_k\|_2$, $\|\widehat{P}_k\|_2$'); xlabel(ax2, 'Time [s]');
title(ax2, '(b) Scheduling trajectory norms (first 4 s)', 'FontWeight', 'normal');
xlim(ax1, [0 L.t(end)]); xlim(ax2, [0 4]);
save_pdf(f, fullfile(outdir, 'sim_methods_timing'));

% Fig.: CHRONOS x acados, closed loop
f = states_figure(R, cfg, versus, label_vs, j);
save_pdf(f, fullfile(outdir, 'sim_chronos_acados_states'));

% Fig.: CHRONOS x acados, computation time (one run and all runs)
f = new_figure(3.5, 2.8);
tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax1 = nexttile(tl); hold on; grid on; box on;
for a = 1:numel(timing)
    L = R(idx(timing{a})).log(j);
    stairs(ax1, L.t, L.tc_ms, style_of(timing{a}), 'Color', color_of(timing{a}), 'LineWidth', 0.7, ...
           'DisplayName', label_vs(timing{a}));
end
log_ticks(ax1); ylabel(ax1, '$t_c$ [ms]'); xlabel(ax1, 'Time [s]');
yline(ax1, 1e3*Ts, ':k', 'HandleVisibility', 'off');
ylim(ax1, [0.1 30]); xlim(ax1, [0 L.t(end)]);
text(ax1, 14.8, 1e3*Ts, '$T_s$', 'VerticalAlignment', 'top', 'HorizontalAlignment', 'right', 'FontSize', 8);
title(ax1, '(a) Computational time per sample', 'FontWeight', 'normal');
lg = legend(ax1, 'NumColumns', 2, 'Box', 'off'); lg.Layout.Tile = 'north';
ax2 = nexttile(tl); hold on; grid on; box on;
for a = 1:numel(timing)
    r = R(idx(timing{a}));
    tc = sort(cell2mat(arrayfun(@(L) L.tc_ms(~isnan(L.tc_ms)), r.log, 'UniformOutput', false)));
    stairs(ax2, tc, (1:numel(tc))/numel(tc), style_of(timing{a}), 'Color', color_of(timing{a}), ...
           'LineWidth', 0.9, 'HandleVisibility', 'off');
end
set(ax2, 'XScale', 'log'); xline(ax2, 1e3*Ts, ':k');
xlim(ax2, [0.1 30]); xticks(ax2, [0.1 1 10]); xticklabels(ax2, {'0.1', '1', '10'});
text(ax2, 1e3*Ts, 0.05, '$T_s$\ ', 'HorizontalAlignment', 'right', 'VerticalAlignment', 'bottom', 'FontSize', 8);
xlabel(ax2, '$t_c$ [ms]'); ylabel(ax2, 'Fraction of samples');
title(ax2, sprintf('(b) Distribution of $t_c$ over all %d runs', numel(seeds)), 'FontWeight', 'normal');
save_pdf(f, fullfile(outdir, 'sim_chronos_acados_timing'));
fprintf('Figures in %s\n', outdir);

%% ------------------------------------------------------------------------------------
function f = states_figure(R, cfg, list, label, j)
f = new_figure(3.5, 3.2);
tl = tiledlayout(f, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = gobjects(3, 1);
for p = 1:3, ax(p) = nexttile(tl); hold(ax(p), 'on'); grid(ax(p), 'on'); box(ax(p), 'on'); end
for a = 1:numel(list)
    r = R(find(strcmp({R.name}, list{a}), 1));
    L = r.log(j);
    c = color_of(list{a}); s = style_of(list{a});
    plot(ax(1), L.t, L.x(1,:), s, 'Color', c, 'LineWidth', 0.8);
    plot(ax(2), L.t, L.x(2,:), s, 'Color', c, 'LineWidth', 0.8, 'DisplayName', label(list{a}));
    plot(ax(3), L.t, L.u, s, 'Color', c, 'LineWidth', 0.6);
end
plot(ax(1), L.t, L.ref, ':k', 'LineWidth', 0.8);
plot(ax(2), NaN, NaN, ':k', 'LineWidth', 0.8, 'DisplayName', 'Reference');   % legend entry only
ylabel(ax(1), '$\theta_1$ [rad]'); ylabel(ax(2), '$\theta_2$ [rad]'); ylabel(ax(3), '$u$ [N\,m]');
xlabel(ax(3), 'Time [s]');
title(ax(1), '(a)', 'FontWeight', 'normal'); title(ax(2), '(b)', 'FontWeight', 'normal');
title(ax(3), '(c)', 'FontWeight', 'normal');
th2 = cell2mat(arrayfun(@(a) R(find(strcmp({R.name}, list{a}), 1)).log(j).x(2,:), 1:numel(list), ...
                        'UniformOutput', false));
lo = floor(min(th2)/pi + 0.1); hi = ceil(max(th2)/pi - 0.1);
ylim(ax(2), [min(lo*pi, min(th2)) max(hi*pi, max(th2))]);
tk = lo:hi; if numel(tk) > 4, tk = tk(mod(tk, 2) == 0 | tk == lo); end
yticks(ax(2), tk*pi); yticklabels(ax(2), arrayfun(@pi_label, tk, 'UniformOutput', false));
ylim(ax(3), [cfg.mpc.u_min cfg.mpc.u_max]*1.1);
legend(ax(2), 'Location', 'northeast', 'NumColumns', 2, 'Box', 'off', 'FontSize', 7);
linkaxes(ax, 'x'); xlim(ax(1), [0 L.t(end)]);
end

function s = pi_label(n)
switch n
    case 0,  s = '$0$';
    case 1,  s = '$\pi$';
    case -1, s = '$-\pi$';
    otherwise, s = sprintf('$%d\\pi$', n);
end
end

function log_ticks(ax)
set(ax, 'YScale', 'log'); yticks(ax, [0.1 1 10]); yticklabels(ax, {'0.1', '1', '10'});
end

function n = true_P_norm(cfg, X)
% ||col(rho(k), ..., rho(k+N-1))||_2 along the closed-loop trajectory. The NMPC predicts from
% the delay-compensated state (about one sample ahead), so the window starts at k+1.
m = furuta_lumped(cfg.phys, cfg.mpc.dtheta_max);
N = cfg.mpc.N; K = size(X, 2);
r = zeros(8, K);
for k = 1:K, r(:,k) = furuta_rho(m, X(:,k)); end
n = NaN(1, K);
for k = 1:K-N
    w = r(:, k+1:k+N);
    n(k) = norm(w(:));
end
end

function c = color_of(name)
pal = {'CHRONOS iterative', '#257de0'; 'acados RTI', '#f47230'; 'CHRONOS warm-start', '#00b894'; ...
       'acados SQP', '#f2a600'; 'CHRONOS Taylor', '#ee7fac'; 'CHRONOS frozen', '#008a17'};
k = find(cellfun(@(q) startsWith(name, q), pal(:,1)), 1);
c = sscanf(pal{k,2}(2:end), '%2x%2x%2x')'/255;
end

function s = style_of(name)
if startsWith(name, 'acados'), s = '--'; else, s = '-'; end
end

function f = new_figure(w, h)
f = figure('Color', 'w', 'Units', 'inches', 'Position', [1 1 w h]);
end

function save_pdf(f, base)
% vector .eps for the paper; .png preview in results/
exportgraphics(f, [base '.eps'], 'ContentType', 'vector');
[~, name] = fileparts(base);
exportgraphics(f, fullfile(fileparts(mfilename('fullpath')), 'results', [name '.png']), 'Resolution', 200);
end
