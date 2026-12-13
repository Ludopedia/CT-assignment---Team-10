% plot_assignment3_2a.m
clear all; close all; clc;

% --- 1. DEFINE YOUR 4 EXPERIMENTS HERE ---
experiments = {
    'L -0.10 bis.csv',  -0.10;
    'L -0.26 bis.csv',  -0.26;
    'L -0.50 bis.csv',  -0.50;
    'L -0.90 bis.csv',  -0.90
};

% --- Shared axis limits ---
xlim_val = [-0.05 1.35];
ylim_val = [-0.26 -0.14];

% Create output folder if needed
if ~exist('Images', 'dir')
    mkdir('Images');
end

n = size(experiments, 1);

% Arrays to store data so we don't have to read the CSV files twice
data_store = cell(n, 1);

% =========================================================================
% FIGURE 1: ALL ESTIMATIONS COMBINED (LARGE FIGURE)
% =========================================================================
fig_combined = figure('Units', 'centimeters', 'Position', [5 5 16 12]);
hold on;
grid on;

% Different line styles for the combined plot to distinguish the L values
combined_styles = {'-', '--', ':', '-.'};
h_combined = gobjects(n, 1);
leg_combined = cell(n, 1);

for k = 1:n
    filename = experiments{k, 1};
    L_val    = experiments{k, 2};

    % Load data
    data = readmatrix(filename, 'NumHeaderLines', 2);
    time_ms        = data(:, 1);
    front_distance = data(:, 9);
    xhat           = data(:, 10);

    % Detect the moment xhat starts to change from its initial value
    initial_xhat = xhat(1);
    tol = 1e-6;
    idx_start = find(abs(xhat - initial_xhat) > tol, 1, 'first') - 1;
    if isempty(idx_start), idx_start = 1; end

    % Time in seconds with t=0 at the change moment
    t = (time_ms - time_ms(idx_start)) / 1000;
    
    x_meas = -front_distance;
    x_est  = xhat;

    % Store data for the next loop
    data_store{k} = struct('t', t, 'x_meas', x_meas, 'x_est', x_est, 'L_val', L_val);

    % Plot only the estimation on the combined figure
    h_combined(k) = plot(t, x_est, combined_styles{k}, 'Color', 'k', 'LineWidth', 1.5);
    leg_combined{k} = sprintf('L = %.2f', L_val);
end

xlabel('Time [s]', 'FontSize', 12);
ylabel('Estimated Position x [m]', 'FontSize', 12);
title('Comparison of state estimations for different L', 'FontSize', 14);
set(gca, 'FontSize', 11);
xlim(xlim_val);
ylim(ylim_val);
box on;
legend(h_combined, leg_combined, 'Location', 'best', 'FontSize', 10, 'Box', 'off');

exportgraphics(fig_combined, 'Images/assignment3_2a_combined.png', 'Resolution', 600);

% =========================================================================
% FIGURES 2-5: INDIVIDUAL MEASUREMENT + ESTIMATION (SMALL FIGURES)
% =========================================================================
markers = {'o', 's', '^', 'd'}; % Different marker per plot

for k = 1:n
    d = data_store{k};
    
    fig = figure('Units', 'centimeters', 'Position', [5 5 8 6]);
    hold on;
    grid on;

    % Sparse markers on the measured line (~1 marker per 0.2 s)
    t_step      = median(diff(d.t));
    marker_step = max(1, round(0.2 / t_step));
    marker_idx  = 1:marker_step:numel(d.t);

    % Measured: Thin black line with open markers
    h_meas = plot(d.t, d.x_meas, '-', 'Color', 'k', ...
        'Marker', markers{k}, 'MarkerSize', 5, ...
        'MarkerFaceColor', 'w', 'MarkerEdgeColor', 'k', ...
        'LineWidth', 0.8, 'MarkerIndices', marker_idx);

    % Estimated: Thick black dashed line
    h_est  = plot(d.t, d.x_est, '--', 'Color', 'k', 'LineWidth', 1.6);

    xlabel('Time [s]', 'FontSize', 10);
    ylabel('Position x [m]', 'FontSize', 10);
    title(sprintf('State estimation for L = %.2f', d.L_val), 'FontSize', 10);
    set(gca, 'FontSize', 9);
    xlim(xlim_val);
    ylim(ylim_val);
    box on;

    legend([h_meas, h_est], {'Measured (IR sensor)', 'Estimated'}, ...
        'Location', 'best', 'FontSize', 8, 'Box', 'off');

    % Save each plot with the L value in the filename
    outname = sprintf('Images/assignment3_2a_%02d.png', abs(round(d.L_val*100)));
    exportgraphics(fig, outname, 'Resolution', 600);
end