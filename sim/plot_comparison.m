function plot_comparison(R, cfg, j, outdir)
%PLOT_COMPARISON Figures of the comparison (in the style of Figs. 5 and 6 of the paper).
%
%   PLOT_COMPARISON(R, cfg, j, outdir): R from compare_chronos_acados, j = index of the run
%   shown in the trajectory and per-sample timing figures. Saves .png and .pdf in outdir.

% fixed colour per controller (default categorical palette, slots 1-6 in order; the colour
% follows the controller, not its position in R); CHRONOS solid lines, acados dashed
pal = {'CHRONOS iterative', '#257de0'; 'acados RTI', '#f47230'; 'CHRONOS warm-start', '#00b894'; ...
       'acados SQP', '#f2a600'; 'CHRONOS Taylor', '#ee7fac'; 'CHRONOS frozen', '#008a17'};
colors = zeros(numel(R), 3); style = cell(1, numel(R));
for i = 1:numel(R)
    k = find(cellfun(@(q) startsWith(R(i).name, q), pal(:,1)), 1);
    if isempty(k), colors(i,:) = [0.4 0.4 0.4]; else, colors(i,:) = hex2rgb(pal{k,2}); end
    if startsWith(R(i).name, 'acados'), style{i} = '--'; else, style{i} = '-'; end
end
Ts = cfg.mpc.Ts;

%% Fig. 5: trajectories
f1 = figure('Color', 'w', 'Position', [100 100 620 700]);
tiledlayout(3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = gobjects(3,1);
for p = 1:3, ax(p) = nexttile; hold on; grid on; box on; end
% only the controllers that balanced in this run (frozen spins the pendulum and hides the rest)
shown = find(arrayfun(@(i) ~isnan(R(i).met(j).capture), 1:numel(R)));
left_out = setdiff(1:numel(R), shown);
if ~isempty(left_out)
    fprintf('fig_trajectories: left out (did not balance in run %d): %s\n', j, strjoin({R(left_out).name}, ', '));
end
for i = shown
    L = R(i).log(j);
    plot(ax(1), L.t, L.x(1,:), style{i}, 'Color', colors(i,:), 'LineWidth', 1.1, 'DisplayName', R(i).name);
    plot(ax(2), L.t, L.x(2,:), style{i}, 'Color', colors(i,:), 'LineWidth', 1.1, 'HandleVisibility', 'off');
    plot(ax(3), L.t, L.u, style{i}, 'Color', colors(i,:), 'LineWidth', 1.0, 'HandleVisibility', 'off');
end
L = R(1).log(j);
plot(ax(1), L.t, L.ref, ':k', 'LineWidth', 1.0, 'DisplayName', 'Reference');
yline(ax(1), [cfg.mpc.theta1_min cfg.mpc.theta1_max], '--r', 'HandleVisibility', 'off');
yline(ax(3), [cfg.mpc.u_min cfg.mpc.u_max], '--r', 'HandleVisibility', 'off');
ylabel(ax(1), '\theta_1 [rad]'); title(ax(1), '(a) Arm angle \theta_1');
ylabel(ax(2), '\theta_2 [rad]'); title(ax(2), '(b) Pendulum angle \theta_2 (0 = upright)');
ylabel(ax(3), 'u [N m]'); title(ax(3), '(c) Virtual torque u'); xlabel(ax(3), 'Time [s]');
yticks(ax(2), -2*pi:pi/2:2*pi); ylim(ax(2), [-1.25*pi 1.75*pi]);
yticklabels(ax(2), {'-2\pi','-3\pi/2','-\pi','-\pi/2','0','\pi/2','\pi','3\pi/2','2\pi'});
legend(ax(1), 'Location', 'northeast', 'NumColumns', 2);
linkaxes(ax, 'x'); xlim(ax(1), [0 L.t(end)]);
save_fig(f1, fullfile(outdir, 'fig_trajectories'));

%% Fig. 6: computation time and iterations per sample
f2 = figure('Color', 'w', 'Position', [700 100 620 700]);
tiledlayout(3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
b = gobjects(3,1);
for p = 1:3, b(p) = nexttile; hold on; grid on; box on; end
for i = 1:numel(R)
    L = R(i).log(j);
    semilogy(b(1), L.t, L.tc_ms, style{i}, 'Color', colors(i,:), 'LineWidth', 0.9, 'DisplayName', R(i).name);
    stairs(b(2), L.t, L.n_qp, style{i}, 'Color', colors(i,:), 'LineWidth', 1.0);
    stairs(b(3), L.t, L.n_it, style{i}, 'Color', colors(i,:), 'LineWidth', 1.0);
end
set(b(1), 'YScale', 'log');
yl = ylim(b(1)); ylim(b(1), [yl(1) max(yl(2), 2e3*Ts)]);   % keep T_s in view
yline(b(1), 1e3*Ts, '--k', 'T_s', 'DisplayName', 'T_s');
ylabel(b(1), 't_c [ms]'); title(b(1), '(a) Computation time');
ylabel(b(2), 'iterations'); title(b(2), '(b) Outer iterations (CHRONOS: QPs of the \rho loop; acados: SQP)');
ylabel(b(3), 'iterations'); title(b(3), '(c) Inner iterations (CHRONOS: Newton; acados: HPIPM)');
xlabel(b(3), 'Time [s]');
legend(b(1), 'Location', 'northeast', 'NumColumns', 2);
linkaxes(b, 'x'); xlim(b(1), [0 L.t(end)]);
save_fig(f2, fullfile(outdir, 'fig_timing'));

%% Distribution of the computation time (all samples of all runs)
f3 = figure('Color', 'w', 'Position', [400 200 560 300]);
hold on; grid on; box on;
for i = 1:numel(R)
    tc = cell2mat(arrayfun(@(L) L.tc_ms(~isnan(L.tc_ms)), R(i).log, 'UniformOutput', false));
    tc = sort(tc);
    plot(tc, (1:numel(tc))/numel(tc), style{i}, 'Color', colors(i,:), 'LineWidth', 1.3, 'DisplayName', R(i).name);
end
xline(1e3*Ts, '--k', 'T_s', 'HandleVisibility', 'off');
set(gca, 'XScale', 'log');
xl = xlim; xlim([xl(1) max(xl(2), 2e3*Ts)]);   % keep T_s in view
xlabel('t_c [ms]'); ylabel('fraction of samples');
title('Computation time distribution (all runs)');
legend('Location', 'southeast');
save_fig(f3, fullfile(outdir, 'fig_timing_dist'));
end

function c = hex2rgb(h)
c = sscanf(h(2:end), '%2x%2x%2x')'/255;
end

function save_fig(f, base)
exportgraphics(f, [base '.png'], 'Resolution', 200);
exportgraphics(f, [base '.pdf'], 'ContentType', 'vector');
end
