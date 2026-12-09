%% Assignment 4 - Question 2 (numeric version, no symbolic toolbox)
clear; clc; close all;

%% Parameters
l  = 0.195;      % pendulum length [m]
g  = 9.81;       % gravitational acceleration [m/s^2]
Ts = 0.01;       % sample time [s]

wn = sqrt(g/l);  % natural frequency [rad/s]
C  = cos(wn*Ts);
S  = sin(wn*Ts);

fprintf('wn    = %.4f rad/s\n', wn);
fprintf('wn*Ts = %.6f rad\n', wn*Ts);
fprintf('cos   = %.6f, sin = %.6f\n\n', C, S);

%% 2(a) Nonlinear model + Forward Euler (voor de volledigheid)
% fd(xi,v) = [ x + Ts*v;
%              theta + (Ts/l)*(xi3 - v*cos(theta));
%              xi3 + Ts*(-g*sin(theta) - (v/l)*(xi3 - v*cos(theta))*sin(theta)) ]
% (Deze staat al in de PDF; hier niet nodig voor de numerieke matrices.)

%% 2(b) Forward Euler, linearized at xi*=[x*,0,0]^T, v*=0
Ad_FE = [ 1,  0,       0;
          0,  1,       Ts/l;
          0, -g*Ts,    1 ];

Bd_FE = [ Ts;
         -Ts/l;
          0 ];

Cd = [1 0 0;
      0 1 0];
Dd = [0; 0];

disp('2(b) Forward Euler linearized discrete model:');
disp('Ad_FE = '); disp(Ad_FE);
disp('Bd_FE = '); disp(Bd_FE);

%% 2(c) Continuous linearized model + ZOH
Ac = [ 0,  0,   0;
       0,  0,   1/l;
       0, -g,   0 ];

Bc = [  1;
       -1/l;
        0 ];

% ZOH: Ad = exp(Ac*Ts), Bd = (int_0^Ts exp(Ac*tau) dtau) * Bc
Ad_ZOH = [ 1,  0,  0;
           0,  C,  S/(l*wn);
           0, -l*wn*S, C ];

Bd_ZOH = [ Ts;
          -S/(l*wn);
           1 - C ];   % LET OP: PDF toont -0.0025, correcte teken is +0.0025

disp('2(c) ZOH linearized discrete model:');
disp('Ad_ZOH = '); disp(Ad_ZOH);
disp('Bd_ZOH = '); disp(Bd_ZOH);

%% 2(d) Stability comparison
eig_FE  = eig(Ad_FE);
eig_ZOH = eig(Ad_ZOH);

fprintf('\n2(d) Eigenvalues:\n');
fprintf('Forward Euler:\n'); disp(eig_FE);
fprintf('  |eig| = '); disp(abs(eig_FE).');

fprintf('ZOH:\n'); disp(eig_ZOH);
fprintf('  |eig| = '); disp(abs(eig_ZOH).');

fprintf('\nmax|eig_FE|  = %.6f\n', max(abs(eig_FE)));
fprintf('max|eig_ZOH| = %.6f\n', max(abs(eig_ZOH)));

if max(abs(eig_FE)) > 1 + 1e-10
    fprintf('=> Forward Euler: UNSTABLE (kunstmatige numerieke instabiliteit)\n');
else
    fprintf('=> Forward Euler: stabiel\n');
end

if max(abs(eig_ZOH)) <= 1 + 1e-10
    fprintf('=> ZOH: marginaal stabiel (polen op de eenheidscirkel)\n');
else
    fprintf('=> ZOH: onstabiel\n');
end

%% Pool-zero map
figure('Name','Pole-zero map discrete models');
th = linspace(0, 2*pi, 500);
plot(cos(th), sin(th), 'k--'); hold on;
plot(real(eig_FE),  imag(eig_FE),  'bo', 'MarkerSize', 10, 'LineWidth', 1.5);
plot(real(eig_ZOH), imag(eig_ZOH), 'rx', 'MarkerSize', 10, 'LineWidth', 1.5);
grid on; axis equal;
xlim([0.95, 1.01]); ylim([-0.1, 0.1]);
xlabel('Re(z)'); ylabel('Im(z)');
legend('Eenheidscirkel','Forward Euler','ZOH','Location','best');
title('Pole-zero map van de discrete modellen');

% saveas(gcf,'q2_pole_zero.png');