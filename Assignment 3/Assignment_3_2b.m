% plot_assignment3_2b.m
clear all; close all; clc;

% --- User settings ---
% Add all your experiments here. 
% Note: The reference in your K=2 test seems to be a step to 0.20 m.
% You will need to verify the step time and target for the other K tests.
experiments = {
    'K 2.csv', 2, 638722, 0.20;  % {filename, K_value, step_time_ms, target_distance_m}
    'K 5.csv', 5, 698951, 0.20; 
    'K 10.csv', 10, 850692, 0.20; 
    'K 20.csv', 20, 760471, 0.20; 
};

figure_pos = figure('Units', 'centimeters', 'Position', [5 5 24 16]);
hold on;
% figure_vol = figure('Units', 'centimeters', 'Position', [5 5 12 8]);
% hold on;

line_styles = {'-', '--', ':', '-.'}; % For distinguishing different K values

for i = 1:size(experiments, 1)
    filename = experiments{i, 1};
    K_val = experiments{i, 2};
    t_step_ms = experiments{i, 3};
    target_dist = experiments{i, 4};
    
    % Load data
    data = readmatrix(filename, 'NumHeaderLines', 2);
    
    % Extract columns
    time_ms = data(:,1);
    voltage_A = data(:,2);
    voltage_B = data(:,3);
    front_distance = data(:,9); % measured distance
    
    % Normalize time to start at 0 relative to the step
    t = (time_ms - t_step_ms) / 1000;
    
    % Measured position (negative of distance to wall)
    x_meas = -front_distance;
    
    % Reference (step)
    x_ref = -target_dist * ones(size(t));
    
    % Plot Position
    figure(figure_pos);
    plot(t, x_ref, 'k--', 'LineWidth', 1.2, 'HandleVisibility', 'off');
    plot(t, x_meas, 'k', 'LineStyle', line_styles{i}, 'LineWidth', 1.2, ...
         'DisplayName', sprintf('K = %g', K_val));
    
    % % Plot Voltage
    % figure(figure_vol);
    % plot(t, voltage_A, 'k', 'LineStyle', line_styles{i}, 'LineWidth', 1.0, ...
    %      'DisplayName', sprintf('Voltage A (K=%g)', K_val));
    % % You can also plot voltage_B if you want, but it's often symmetric
end

% --- Format Position Figure ---
figure(figure_pos);
grid on;
xlabel('Time relative to step [s]', 'FontSize', 10);
ylabel('Position x [m]', 'FontSize', 10);
legend('Location', 'best', 'FontSize', 8, 'Box', 'off');
title('Position step response for different K', 'FontSize', 10);
set(gca, 'FontSize', 9);
xlim([-0.2 2.0]); % Adjust based on your data
% ylim([-0.25 -0.1]); % Uncomment and adjust if needed

% % --- Format Voltage Figure ---
% figure(figure_vol);
% grid on;
% xlabel('Time relative to step [s]', 'FontSize', 10);
% ylabel('Control signal [V]', 'FontSize', 10);
% legend('Location', 'best', 'FontSize', 8, 'Box', 'off');
% title('Motor input voltages for different K', 'FontSize', 10);
% set(gca, 'FontSize', 9);
% xlim([-0.2 2.5]);

% Create output folder if needed
if ~exist('Images', 'dir'); mkdir('Images'); end
exportgraphics(figure_pos, 'Images/assignment3_2b_position.png', 'Resolution', 600);
% exportgraphics(figure_vol, 'Images/assignment3_2b_voltage.png', 'Resolution', 600);