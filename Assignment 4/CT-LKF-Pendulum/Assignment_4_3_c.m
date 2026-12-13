%% QUESTION 3(c) - Plot de 3 toestanden voor verschillende Q/R runs
clear; clc; close all;

% --- 1. VUL HIER DE BESTANDSNAMEN IN ---
filenames = {
    'q3c - run 1.csv';
    'q3c - run 2.csv';
    'q3c - run 3.csv';
    'q3c - run 4.csv'
};
n_exp = length(filenames);

t_all = cell(1, n_exp);
x_all = cell(1, n_exp);

if ~exist('Images', 'dir')
    mkdir('Images');
end

for i = 1:n_exp
    file = filenames{i};
    
    % Check of het bestand bestaat
    if ~isfile(file)
        warning(['Bestand niet gevonden: ', file, '. Deze run wordt overgeslagen.']);
        continue;
    end
    
    % --- 2. LEES HEADER OM KOLOMMEN TE VINDEN ---
    fid = fopen(file, 'r');
    header_line = fgetl(fid);
    fclose(fid);
    
    % Splits de header op komma's
    headers = strsplit(header_line, ',');
    
    % Zoek de indices van x1, x2, en x3
    col_x     = find(strcmp(headers, 'x1'));
    col_theta = find(strcmp(headers, 'x2'));
    col_xi3   = find(strcmp(headers, 'x3'));
    
    % Fallback: als de header niet klopt, gebruik de hardcoded indices
    % voor de 13-kolommen CSV (zoals q3c - run 1.csv)
    if isempty(col_x),     col_x = 9;  end
    if isempty(col_theta), col_theta = 10; end
    if isempty(col_xi3),   col_xi3 = 11; end
    
    % Data inlezen
    data_raw = readmatrix(file);
    data = data_raw(~isnan(data_raw(:, 1)), :);
    
    % --- 3. ROBUUSTE STAP-DETECTIE ---
    % We zoeken de eerste keer dat de pendulum velocity (xi3) afwijkt van 0
    idx_start = find(abs(data(:, col_xi3)) > 0.01, 1, 'first');
    if isempty(idx_start)
        idx_start = 1;
    else
        % Neem 10 samples marge voor de stap om het begin te laten zien
        idx_start = max(1, idx_start - 10);
    end
    
    data_cropped = data(idx_start:end, :);
    
    % Tijd in SECONDEN en start op 0
    t_all{i} = (data_cropped(:, 1) - data_cropped(1, 1)) / 1000;
    
    % Pak de states
    x_all{i} = data_cropped(:, [col_x, col_theta, col_xi3])';
end

% --- 4. PLOTTING ---
lijnstijl    = {'-', '--', ':', '-.'};
namen_y      = {'x [m]', '\theta [rad]', '\xi_3 [m/s]'};
namen_titles = {'Cart position', 'Pendulum angle', 'Pendulum mass velocity'};

fig = figure('Units', 'centimeters', 'Position', [5 5 16 18]);

for s = 1:3
    subplot(3, 1, s);
    hold on; grid on;
    
    max_time = 0;
    for i = 1:n_exp
        if isempty(t_all{i}), continue; end
        
        plot(t_all{i}, x_all{i}(s, :), 'k', 'LineStyle', lijnstijl{i}, ...
             'LineWidth', 1.2, 'DisplayName', ['Q/R run ' num2str(i)]);
         
        max_time = max(max_time, t_all{i}(end));
    end
    
    ylabel(namen_y{s}, 'FontSize', 10);
    title(namen_titles{s}, 'FontSize', 11);
    set(gca, 'FontSize', 9);
    
    if s == 1
        legend('Location', 'best', 'FontSize', 8, 'Box', 'off');
    end
    
    if max_time > 0
        xlim([0, max_time]);
    end
end

xlabel('Time [s]', 'FontSize', 10);

% Export de figuur
exportgraphics(fig, 'Images/lkf_qr_tuning.png', 'Resolution', 600);
disp('Figuur opgeslagen als Images/lkf_qr_tuning.png');