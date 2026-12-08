% plot_assignment3_2a.m
clear all; close all; clc;

% Experiments: {filename, L value}
% t=0 = het moment waarop xhat begint te veranderen.
experiments = {
%    'L -0.05 bis.csv',  -0.05;
    'L -0.26 bis.csv',  -0.26;
    'L -0.10 bis.csv',  -0.10;
    'L -0.50 bis.csv',  -0.50;
    'L -0.90 bis.csv',  -0.90;
    
};

% --- Gedeelde assen-limieten (1x definiëren) ---
xlim_val = [-0.1 0.2];
ylim_val = [-0.27 -0.13];

% Create output folder if needed
if ~exist('Images', 'dir')
    mkdir('Images');
end

% Eén figuur, 4x groter dan het origineel (10x6 -> 20x12 cm)
fig = figure('Units', 'centimeters', 'Position', [5 5 20 12]);
hold on;

% Stijl-arrays: markers onderscheiden de experimenten,
% lijnstijl onderscheidt measured (solid) van estimated (dashed varianten)
markers    = {'o', 's', '^', 'd', 'v', 'p'};
est_styles = {'--', '-.', ':', '--', '-.', ':'};

n = size(experiments, 1);
h_meas   = gobjects(n,1);
h_est    = gobjects(n,1);
leg_meas = cell(n,1);
leg_est  = cell(n,1);

for k = 1:n
    filename = experiments{k,1};
    L_val    = experiments{k,2};

    % Load data (skip metadata line + header line)
    data = readmatrix(filename, 'NumHeaderLines', 2);

    time_ms        = data(:,1);
    front_distance = data(:,9);    % IR distance to wall [m]
    xhat           = data(:,10);   % estimated position [m]

    % --- Detect the moment xhat starts to change from its initial value ---
    initial_xhat = xhat(1);
    tol = 1e-4;
    idx_start = find(abs(xhat - initial_xhat) > tol, 1, 'first');
    if isempty(idx_start)
        idx_start = 1;
    end

    % Time in seconds with t=0 at the change moment
    t = (time_ms - time_ms(idx_start)) / 1000;

    % Measured position: origin at wall, cart on negative side
    x_meas = -front_distance;
    x_est  = xhat;

    % Sparse markers op de measured-lijn (~1 marker per 0.2 s)
    t_step      = median(diff(t));
    marker_step = max(1, round(0.2 / t_step));
    marker_idx  = 1:marker_step:numel(t);

    m = markers{mod(k-1, numel(markers))+1};
    s = est_styles{mod(k-1, numel(est_styles))+1};

    %Measured: dunne zwarte lijn met open markers (witte vulling)
    h_meas(k) = plot(t, x_meas, '-', 'Color', 'k', ...
        'Marker', m, 'MarkerSize', 5, ...
        'MarkerFaceColor', 'w', 'MarkerEdgeColor', 'k', ...
        'LineWidth', 0.8, 'MarkerIndices', marker_idx);

    % Estimated: dikke zwarte lijn met eigen dash-patroon, geen markers
    h_est(k)  = plot(t, x_est, s, 'Color', 'k', 'LineWidth', 1.6);

    leg_meas{k} = sprintf('Measured (L = %.2f)', L_val);
    leg_est{k}  = sprintf('Estimated (L = %.2f)', L_val);
end

grid on;
xlabel('Time [s]', 'FontSize', 10);
ylabel('Position x [m]', 'FontSize', 10);
title('State estimation for different L values', 'FontSize', 10);
set(gca, 'FontSize', 9);
xlim(xlim_val);
ylim(ylim_val);
box on;

legend([h_meas; h_est], [leg_meas; leg_est], ...
    'Location', 'best', 'FontSize', 7, 'Box', 'off', 'NumColumns', 2);

exportgraphics(fig, 'Images/assignment3_2a_all.png', 'Resolution', 600);