%% QUESTION 3(c) - 3 aparte figuren (1 per toestand) voor 4 Q/R combinaties
clear; clc; close all;

if ~exist('Images', 'dir')
    mkdir('Images');
end

csv_files = { ...
    'q3c - run 1.csv', ...
    'q3c - run 2.csv', ...
    'q3c - run 3.csv', ...
    'q3c - run 4.csv' ...
};

% R is hetzelfde voor alle 4 -> kort houden zodat de legende netjes IN de grafiek past
labels = { ...
    'Run 1: $\mathbf{Q}=\mathrm{diag}(10^{-8},10^{-8},10^{-7})$', ...
    'Run 2: $\mathbf{Q}=\mathrm{diag}(10^{-6},10^{-6},10^{-5})$', ...
    'Run 3: $\mathbf{Q}=\mathrm{diag}(10^{-5},10^{-5},10^{-4})$', ...
    'Run 4: $\mathbf{Q}=\mathrm{diag}(10^{-2},10^{-2},10^{-1})$' ...
};

line_styles = {'-', '--', ':', '-.'};
line_colors = {[0 0 0], [0.25 0.25 0.25], [0 0 0], [0.45 0.45 0.45]};

state_titles = { ...
    'Estimated cart position $\hat{x}(t)$', ...
    'Estimated pendulum angle $\hat{\theta}(t)$', ...
    'Estimated pendulum mass velocity $\hat{\xi}_3(t)$' ...
};
y_labels = {'$\hat{x}\ [\mathrm{m}]$', '$\hat{\theta}\ [\mathrm{rad}]$', '$\hat{\xi}_3\ [\mathrm{m/s}]$'};
out_files = {'Images/lkf_qr_x.png', 'Images/lkf_qr_theta.png', 'Images/lkf_qr_xi3.png'};

% Zoom-limieten per toestand
x_lims = {[0, 2.8], [0, 2.6], [0, 2.6]};
lgd_locs = {'northeast', 'north', 'northeast'};

% Lees alle runs in en lijn ze exact uit op het snelheidscommando v (kolom 2)
runs = cell(1, numel(csv_files));
for i = 1:numel(csv_files)
    raw = readmatrix(csv_files{i});
    raw = raw(~isnan(raw(:, 1)), :);
    t_raw = (raw(:, 1) - raw(1, 1)) / 1000;
    v_cmd = raw(:, 2);              % kolom 2 = snelheidsprofiel v [m/s]
    x_mat = raw(:, [9, 10, 11]);    % kolommen: 9=x1, 10=x2, 11=x3

    % Exact startmoment van het trapeziumprofiel
    idx_start = find(abs(v_cmd) > 1e-3, 1, 'first');
    if isempty(idx_start)
        idx_start = 1;
    end

    % Trek eventuele kleine offset op x1 voor de start gelijk naar 0 m
    x_mat(:, 1) = x_mat(:, 1) - x_mat(idx_start, 1);

    % Schuif tijd zo dat het trapeziumprofiel exact op t = 0.2 s start
    t = t_raw - t_raw(idx_start) + 0.2;

    keep = (t >= 0) & (t <= 7.0);
    runs{i}.t = t(keep);
    runs{i}.x = x_mat(keep, :);
end

% Maak 3 afzonderlijke figuren (1 per toestand)
for s = 1:3
    fig = figure('Color', 'w', 'Position', [100 + 30*s, 100 + 30*s, 950, 440]);
    ax = axes(fig);
    hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');

    for i = 1:numel(runs)
        plot(ax, runs{i}.t, runs{i}.x(:, s), ...
            'Color', line_colors{i}, 'LineStyle', line_styles{i}, 'LineWidth', 2.5, ...
            'DisplayName', labels{i});
    end

    xlim(ax, x_lims{s});
    ax.FontSize = 30;
    ylabel(ax, y_labels{s}, 'Interpreter', 'latex', 'FontSize', 40);
    xlabel(ax, 'Time $t\ [\mathrm{s}]$', 'Interpreter', 'latex', 'FontSize', 40);
    title(ax, state_titles{s}, 'Interpreter', 'latex', 'FontSize', 40);

    lgd = legend(ax, 'Location', lgd_locs{s}, 'Interpreter', 'latex', 'FontSize', 30, 'NumColumns', 1);
    lgd.Box = 'on';
    disableDefaultInteractivity(ax);

    % Extra zoom-inset op de piek voor x_hat (s == 1)
    if s == 1
        ax_in = axes(fig, 'Position', [0.32, 0.16, 0.30, 0.32]);
        hold(ax_in, 'on'); grid(ax_in, 'on'); box(ax_in, 'on');
        for i = 1:numel(runs)
            plot(ax_in, runs{i}.t, runs{i}.x(:, 1), ...
                'Color', line_colors{i}, 'LineStyle', line_styles{i}, 'LineWidth', 2.5);
        end
        xlim(ax_in, [0.95, 1.50]);
        ylim(ax_in, [0.43, 0.51]);
        ax_in.FontSize = 20;
        title(ax_in, 'Zoom on peak', 'FontSize', 30);
        disableDefaultInteractivity(ax_in);
    end

    exportgraphics(fig, out_files{s}, 'Resolution', 300);
    disp(['Opgeslagen: ' out_files{s}]);
end