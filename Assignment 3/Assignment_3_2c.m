% Assignment_3_2c.m
clear all; close all; clc;

% --- User settings ---
% Format: {filename, figure_title, output_name, step_time_ms, target_distance_m}
% Note: Both c1.csv and c2.csv start at ~0.10 m with xhat_0 = -0.15 m (wrong
% initial estimate). Replace one entry below with your good-estimate CSV file
% once available.
experiments = {
    'c1.csv', 'Step response with estimator (c1 - wrong initial estimate)', 'assignment3_2c_c1', 109061, 0.20;
    'c2.csv', 'Step response with estimator (c2 - wrong initial estimate)', 'assignment3_2c_c2', 103800, 0.20;
};

% Create output folder if needed
if ~exist('Images', 'dir'); mkdir('Images'); end

for i = 1:size(experiments, 1)
    filename    = experiments{i, 1};
    fig_title   = experiments{i, 2};
    out_name    = experiments{i, 3};
    t_step_ms   = experiments{i, 4};
    target_dist = experiments{i, 5};
    
    % Load data
    data = readmatrix(filename, 'NumHeaderLines', 2);
    
    % Extract columns
    time_ms        = data(:, 1);
    front_distance = data(:, 9);  % measured distance [m] (positive)
    x_hat          = data(:, 10); % estimated position xhat [m] (negative)
    
    % Normalize time to start at 0 relative to the step
    t = (time_ms - t_step_ms) / 1000;
    
    % Measured position (negative of distance to wall, matching Fig. 3)
    x_meas = -front_distance;
    
    % Reference position (step)
    x_ref = -target_dist * ones(size(t));
    
    % --- Plot Position ---
    fig = figure('Units', 'centimeters', 'Position', [5 5 24 16]);
    hold on;
    plot(t, x_ref,  'k:',  'LineWidth', 1.2, 'DisplayName', 'Reference x_{ref}');
    plot(t, x_meas, 'k-',  'LineWidth', 1.2, 'DisplayName', 'Measured position x');
    plot(t, x_hat,  'k--', 'LineWidth', 1.2, 'DisplayName', 'Estimated position x_{hat}');
    
    % --- Format Figure (matching Assignment 3.2b style) ---
    grid on;
    xlabel('Time relative to step [s]', 'FontSize', 10);
    ylabel('Position x [m]', 'FontSize', 10);
    legend('Location', 'best', 'FontSize', 8, 'Box', 'off');
    title(fig_title, 'FontSize', 10);
    set(gca, 'FontSize', 9);
    xlim([-0.6 10.0]);
    ylim([-0.21 -0.09]);
    
    % Export high-resolution figure
    exportgraphics(fig, fullfile('Images', [out_name '.png']), 'Resolution', 600);
end