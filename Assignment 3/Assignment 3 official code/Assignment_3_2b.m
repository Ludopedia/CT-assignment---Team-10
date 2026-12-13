% plot_assignment3_2b.m
clear all; close all; clc;

% Experiments: {filename, K_value, step_time_ms, target_distance_m}
experiments = {
    'K 2.csv',  2,  638722, 0.20; 
    'K 5.csv',  5,  698951, 0.20; 
    'K 10.csv', 10, 850692, 0.20; 
    'K 20.csv', 20, 760471, 0.20; 
};

line_styles = {'-', '--', ':', '-.'};

% Create two separate figure windows with specific sizes (16cm x 10cm)
fig_pos = figure('Units', 'centimeters', 'Position', [5 5 16 10]);
hold on; grid on;

fig_vol = figure('Units', 'centimeters', 'Position', [22 5 16 10]); % Offset to the right
hold on; grid on;

for i = 1:size(experiments, 1)
    filename = experiments{i, 1};
    K_val = experiments{i, 2};
    t_step_ms = experiments{i, 3};
    % target_dist = experiments{i, 4};
    
    % Load data
    data = readmatrix(filename, 'NumHeaderLines', 2);
    
    time_ms = data(:,1);
    voltage_A = data(:,2);
    front_distance = data(:,9);
    
    % Shift time to t=0 at the step
    t = (time_ms - t_step_ms) / 1000;
    x_meas = -front_distance;
    
    % Plot Position (Thinner line: 0.8)
    figure(fig_pos);
    plot(t, x_meas, 'k', 'LineStyle', line_styles{i}, 'LineWidth', 0.8, ...
         'DisplayName', sprintf('K = %g', K_val));
         
    % Plot Voltage (Thinner line: 0.8)
    figure(fig_vol);
    plot(t, voltage_A, 'k', 'LineStyle', line_styles{i}, 'LineWidth', 0.8, ...
         'DisplayName', sprintf('K = %g', K_val));
end

% --- Plot the Reference Step ONCE ---
% Create a clean time vector for the reference
t_ref = linspace(-0.2, 1.5, 1000); 
x_ref = -0.1 * ones(size(t_ref)); 
x_ref(t_ref >= 0) = -0.2; % Step to -0.2 m at t=0

figure(fig_pos);
plot(t_ref, x_ref, 'k--', 'LineWidth', 1.0, 'DisplayName', 'Reference');

% --- Format Window 1 (Position) ---
figure(fig_pos);
xlabel('Time [s]', 'FontSize', 10); 
ylabel('Position x [m]', 'FontSize', 10);
title('Position step response for different K', 'FontSize', 11);
legend('Location', 'best', 'FontSize', 9);
set(gca, 'FontSize', 9);
xlim([-0.2 1.5]); 
% ylim([-0.23 -0.08]); 

% --- Format Window 2 (Voltage) ---
figure(fig_vol);
xlabel('Time [s]', 'FontSize', 10); 
ylabel('Motor A Voltage u_A [V]', 'FontSize', 10);
title('Control signal for different K', 'FontSize', 11);
legend('Location', 'best', 'FontSize', 9);
set(gca, 'FontSize', 9);
xlim([-0.2 1.5]);

% --- Save images for your report ---
if ~exist('Images', 'dir'); mkdir('Images'); end
exportgraphics(fig_pos, 'Images/assignment3_2b_position.png', 'Resolution', 600);
exportgraphics(fig_vol, 'Images/assignment3_2b_voltage.png', 'Resolution', 600);