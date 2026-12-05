% plot_assignment3_2a.m
clear all; close all; clc;

% Experiments: {filename, L value, xlim for that test}
% xlim is chosen so the initial -0.25 (wrong estimate), the convergence, and
% a bit of steady-state are all visible. Adjust if your timing differs.
experiments = {
    'L-0.10.csv', -0.10, [1.31 1.36];   % converges around t = 1.33 s
    'L-0.5.csv',  -0.50, [0.89 0.94];   % converges around t = 0.91 s
    'L-0.9.csv',  -0.90, [2.26 2.31];   % converges around t = 2.28 s
    'L-1.5.csv',  -1.50, [1.72 1.77];   %converges around t = 1.74 s
    'L-2.5.csv',  -2.50, [1.0 1.3];   
};

% Shared y-limits: show initial -0.25 and steady-state around -0.1485
ylim_val = [-0.27 -0.13];

% Create output folder if needed
if ~exist('Images', 'dir')
    mkdir('Images');
end

for k = 1:size(experiments, 1)
    filename = experiments{k, 1};
    L_val    = experiments{k, 2};
    xlim_val = experiments{k, 3};

    % Load data (skip metadata line + header line)
    data = readmatrix(filename, 'NumHeaderLines', 2);

    time_ms        = data(:,1);
    front_distance = data(:,9);    % IR distance to wall [m]
    xhat           = data(:,10);   % estimated position [m]

    % Convert time to seconds starting at 0
    t = (time_ms - time_ms(1)) / 1000;

    % Measured position: origin at wall, cart on negative side
    x_meas = -front_distance;
    x_est  = xhat;

    % --- Figure 1: measured vs estimated position ---
    fig = figure('Units', 'centimeters', 'Position', [5 5 10 6]);
    plot(t, x_meas, 'k-',  'LineWidth', 1.2); hold on;
    plot(t, x_est,  'k--', 'LineWidth', 1.2);
    grid on;
    xlabel('Time [s]', 'FontSize', 10);
    ylabel('Position x [m]', 'FontSize', 10);
    legend('Measured (IR sensor)', 'Estimated', ...
           'Location', 'best', 'FontSize', 8, 'Box', 'off');
    title(sprintf('State estimation (L = %.2f)', L_val), 'FontSize', 10);
    set(gca, 'FontSize', 9);
    xlim(xlim_val);
    ylim(ylim_val);

    outname = sprintf('Images/assignment3_2a_L%.2f.png', abs(L_val));
    exportgraphics(fig, outname, 'Resolution', 600);

    % % --- Figure 2: estimation error ---
    % fig_err = figure('Units', 'centimeters', 'Position', [5 5 10 6]);
    % error = x_meas - x_est;
    % plot(t, error, 'k-', 'LineWidth', 1.2);
    % grid on;
    % xlabel('Time [s]', 'FontSize', 10);
    % ylabel('Estimation error [m]', 'FontSize', 10);
    % title(sprintf('Estimation error (L = %.2f)', L_val), 'FontSize', 10);
    % set(gca, 'FontSize', 9);
    % xlim(xlim_val);
    % 
    % outname_err = sprintf('Images/assignment3_2a_error_L%.2f.png', abs(L_val));
    % exportgraphics(fig_err, outname_err, 'Resolution', 600);
end