%% QUESTION 3(d) - Onzekerheid (95% band) MET en ZONDER wielencoders
clear; clc; close all;

if ~exist('Images', 'dir')
    mkdir('Images');
end

z95 = 1.96; % 95% betrouwbaarheidsinterval

% --- 1. FIX HEADER VAN 'q3c - run 2.csv' ---
fid_in  = fopen('q3c - run 2.csv', 'r');
line1   = fgetl(fid_in);
fgetl(fid_in); % oude foutieve header overslaan
rest    = fread(fid_in, '*char')';
fclose(fid_in);

fid_out = fopen('q3c_run2_fixed.csv', 'w');
fprintf(fid_out, '%s\n', line1);
fprintf(fid_out, 'Time, v, P11, P12, P13, P22, P23, P33, x1, x2, x3, y1, y2\n');
fwrite(fid_out, rest, 'char');
fclose(fid_out);

% --- 2. DEEL 1: MET wielencoders (meting + schatting met 95% CI) ---
R_met = [1e-6, 1e-5];
[t_met, P_met, x_met, y_met] = load_lkf_csv('q3c_run2_fixed.csv');

fig_met = figure('Color', 'w', 'Position', [100 100 950 580]);

% Subplot 1: positie x
ax1 = subplot(2, 1, 1);
plot_ci_band(ax1, t_met, y_met(:,1), sqrt(R_met(1))*ones(size(t_met)), z95, ...
    [0.82 0.82 0.82], [0.45 0.45 0.45], '--', 'Measured $x$', '95\% CI (meas.)');
hold(ax1, 'on');
plot_ci_band(ax1, t_met, x_met(:,1), sqrt(P_met(:,1)), z95, ...
    [0.50 0.50 0.50], [0 0 0], '-', '$\hat{x}$', '95\% CI (est.)');
ax1.FontSize = 11; grid(ax1, 'on'); box(ax1, 'on');
xlim(ax1, [0, 7.5]);
ylabel(ax1, '$x, \hat{x}\ [\mathrm{m}]$', 'Interpreter', 'latex', 'FontSize', 30);
title(ax1, 'With wheel encoder: position $x$ (95\% confidence bounds)', 'Interpreter', 'latex', 'FontSize', 40);
legend(ax1, 'Location', 'best', 'Interpreter', 'latex', 'FontSize', 20);
disableDefaultInteractivity(ax1);
ax1.FontSize = 30;

% Subplot 2: hoek theta
ax2 = subplot(2, 1, 2);
plot_ci_band(ax2, t_met, y_met(:,2), sqrt(R_met(2))*ones(size(t_met)), z95, ...
    [0.82 0.82 0.82], [0.45 0.45 0.45], '--', 'Measured $\theta$', '95\% CI (meas.)');
hold(ax2, 'on');
plot_ci_band(ax2, t_met, x_met(:,2), sqrt(P_met(:,2)), z95, ...
    [0.50 0.50 0.50], [0 0 0], '-', '$\hat{\theta}$', '95\% CI (est.)');
ax2.FontSize = 11; grid(ax2, 'on'); box(ax2, 'on');
xlim(ax2, [0, 7.5]);
ylabel(ax2, '$\theta, \hat{\theta}\ [\mathrm{rad}]$', 'Interpreter', 'latex', 'FontSize', 30);
xlabel(ax2, 'Time $t\ [\mathrm{s}]$', 'Interpreter', 'latex', 'FontSize', 30);
title(ax2, 'With wheel encoder: angle $\theta$ (95\% confidence bounds)', 'Interpreter', 'latex', 'FontSize', 40);
legend(ax2, 'Location', 'southwest', 'Interpreter', 'latex', 'FontSize', 20);
disableDefaultInteractivity(ax2);
ax2.FontSize = 30;


exportgraphics(fig_met, 'Images/lkf_with_enc.png', 'Resolution', 300);
disp('Opgeslagen: Images/lkf_with_enc.png');

% --- 3. DEEL 2: ZONDER wielencoders (aparte plots van alle 3 toestanden + 95% CI) ---
[t_zonder, P_zonder, x_zonder, ~] = load_lkf_csv('q3d - no encoder.csv');

fig_zonder = figure('Color', 'w', 'Position', [150 100 950 720]);

y_labels_no_enc = {'$\hat{x}\ [\mathrm{m}]$', '$\hat{\theta}\ [\mathrm{rad}]$', '$\hat{\xi}_3\ [\mathrm{m/s}]$'};
titles_no_enc   = {'Without wheel encoder: estimated position $\hat{x}$', ...
                   'Without wheel encoder: estimated angle $\hat{\theta}$', ...
                   'Without wheel encoder: estimated pendulum mass velocity $\hat{\xi}_3$'};
leg_no_enc      = {'$\hat{x}$', '$\hat{\theta}$', '$\hat{\xi}_3$'};

for k = 1:3
    ax = subplot(3, 1, k);
    plot_ci_band(ax, t_zonder, x_zonder(:,k), sqrt(P_zonder(:,k)), z95, ...
        [0.55 0.55 0.55], [0 0 0], '-', leg_no_enc{k}, '95\% CI');
    ax.FontSize = 30; grid(ax, 'on'); box(ax, 'on');
    xlim(ax, [0, t_zonder(end)]);
    ylabel(ax, y_labels_no_enc{k}, 'Interpreter', 'latex', 'FontSize', 30);
    title(ax, titles_no_enc{k}, 'Interpreter', 'latex', 'FontSize', 40);
    legend(ax, 'Location', 'northwest', 'Interpreter', 'latex', 'FontSize', 20);
    disableDefaultInteractivity(ax);
end
xlabel(ax, 'Time $t\ [\mathrm{s}]$', 'Interpreter', 'latex', 'FontSize', 30);

exportgraphics(fig_zonder, 'Images/lkf_no_enc.png', 'Resolution', 300);
disp('Opgeslagen: Images/lkf_no_enc.png');

%% Hulpfunctie: CSV inlezen
function [t, P_diag, x_est, y_meas] = load_lkf_csv(filename)
    raw = readmatrix(filename);
    raw = raw(~isnan(raw(:, 1)), :);
    t = (raw(:, 1) - raw(1, 1)) / 1000;
    P_diag = raw(:, [3, 6, 8]);
    x_est  = raw(:, [9, 10, 11]);
    y_meas = raw(:, [12, 13]);
end

%% Hulpfunctie: lijn + zichtbare 95%-band plotten (met aparte legenda-entries)
function plot_ci_band(ax, t, mean_val, std_val, z, patch_col, line_col, line_style, line_label, ci_label)
    t_col = t(:);
    m_col = mean_val(:);
    s_col = std_val(:);
    upper = m_col + z * s_col;
    lower = m_col - z * s_col;

    patch(ax, [t_col; flipud(t_col)], [upper; flipud(lower)], patch_col, ...
          'FaceAlpha', 0.55, 'EdgeColor', 'none', 'DisplayName', ci_label);
    hold(ax, 'on');
    plot(ax, t_col, upper, 'Color', [0.35 0.35 0.35], 'LineStyle', ':', ...
         'LineWidth', 0.7, 'HandleVisibility', 'off');
    plot(ax, t_col, lower, 'Color', [0.35 0.35 0.35], 'LineStyle', ':', ...
         'LineWidth', 0.7, 'HandleVisibility', 'off');
    plot(ax, t_col, m_col, 'Color', line_col, 'LineStyle', line_style, ...
         'LineWidth', 1.4, 'DisplayName', line_label);
end