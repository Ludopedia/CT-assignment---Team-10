% Assignment_3_2c.m
clear all; close all; clc;

set(0, 'DefaultFigureVisible', 'on');

% --- User settings ---
% Format: {filename, figure_title, output_name, target_distance_m}
experiments = {
    'L - 0.005 right guess.csv', 'Step response with estimator (right initial estimate)', 'assignment3_2c_right', 0.15;
    'L - 0.005 wrong guess.csv', 'Step response with estimator (wrong initial estimate)', 'assignment3_2c_wrong', 0.15;
};

if ~exist('Images', 'dir'); mkdir('Images'); end

for i = 1:size(experiments, 1)
    filename    = experiments{i, 1};
    fig_title   = experiments{i, 2};
    out_name    = experiments{i, 3};
    target_dist = experiments{i, 4};
    
    % Load data
    data = readmatrix(filename, 'NumHeaderLines', 2);
    
    time_ms        = data(:, 1);
    front_distance = data(:, 9);  
    x_hat          = data(:, 10); 
    
    % --- AUTOMATIC STEP DETECTION USING THE ESTIMATOR ---
    % Look for the first moment the estimator starts changing from its initial value
    velocity_approx = diff(x_hat);
    idx_step = find(abs(velocity_approx) > 1e-5, 1, 'first');
    
    if isempty(idx_step)
        warning('No change detected in estimator for %s. Defaulting to t=0.', filename);
        idx_step = 1;
    end
    
    % Define the step time and shift time vector to start at t=0
    t_step_ms = time_ms(idx_step);
    t = (time_ms - t_step_ms) / 1000;
    
    % Measured position (negative of distance to wall)
    x_meas = -front_distance;
    
    % --- Plot Position ---
    fig = figure('Units', 'centimeters', 'Position', [5 5 16 10]);
    hold on; grid on;
    
    % Plotting Measured (solid) and Estimated (dashed)
    plot(t, x_meas, 'k-',  'LineWidth', 1.0, 'DisplayName', 'Measured position x');
    plot(t, x_hat,  'k--', 'LineWidth', 1.2, 'DisplayName', 'Estimated position x_{hat}');
    
    % --- Format Figure ---
    xlabel('Time relative to step [s]', 'FontSize', 10);
    ylabel('Position x [m]', 'FontSize', 10);
    legend('Location', 'best', 'FontSize', 9, 'Box', 'off');
    title(fig_title, 'FontSize', 11);
    set(gca, 'FontSize', 9);
    
    % Set consistent limits for easy comparison (based on -0.25 to -0.15 range)
    % xlim([-0.5 12.0]); % Adjusted to show the long convergence time
    % ylim([-0.28 -0.12]); 
    
    % Export high-resolution figure
    exportgraphics(fig, fullfile('Images', [out_name '.png']), 'Resolution', 600);
end