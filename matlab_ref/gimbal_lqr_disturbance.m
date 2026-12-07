
%% UAV IR Gimbal - Step 3: Disturbance Rejection
clear; clc; close all;

%% 1. Plant parameters (illustrative)
J = 0.02;       % Equivalent inertia [kg*m^2]
b = 0.01;       % Viscous damping [N*m*s/rad]

A = [0 1;
     0 -b/J];

B = [0;
     1/J];

E = [0;
     1/J];

C = [1 0];

%% 2. LQR design
Q = diag([100 1]);
R = 0.1;

K = lqr(A,B,Q,R);
Acl = A-B*K;

fprintf('LQR gain:\n');
disp(K);

fprintf('Closed-loop poles:\n');
disp(eig(Acl));

%% 3. Simulation setup
dt = 0.001;
t = (0:dt:10)';

% Disturbance torque: starts at 1 second
d = zeros(size(t));
active = t >= 1;

disturbanceAmplitude = 0.02;  % N*m
disturbanceFrequency = 2;     % Hz

d(active) = disturbanceAmplitude * ...
    sin(2*pi*disturbanceFrequency*t(active));

% Initial state
x0 = [0; 0];

%% 4. Simulate closed-loop system
% xdot = Acl*x + E*d
sysDist = ss(Acl,E,C,0);

y = lsim(sysDist,d,t,x0);

% Recover state trajectory for control effort
sysStates = ss(Acl,E,eye(2),zeros(2,1));
x = lsim(sysStates,d,t,x0);

u = -(K*x')';

%% 5. Plot LOS angular error
figure('Name','LOS Error Under Disturbance');
plot(t,rad2deg(y),'LineWidth',1.4);
grid on;
xlabel('Time (s)');
ylabel('LOS error (deg)');
title('LQR Disturbance Rejection');

%% 6. Plot disturbance and control torque
figure('Name','Disturbance and Control');
plot(t,d,'LineWidth',1.2);
hold on;
plot(t,u,'LineWidth',1.2);
grid on;
xlabel('Time (s)');
ylabel('Torque (N*m)');
title('Disturbance Torque vs LQR Control Torque');
legend('Disturbance torque','Control torque', ...
    'Location','best');

%% 7. Quantitative performance
idx = t >= 1;

errorDeg = rad2deg(y);
errorRMS = sqrt(mean(errorDeg(idx).^2));
errorPeak = max(abs(errorDeg(idx)));

controlRMS = sqrt(mean(u(idx).^2));
controlPeak = max(abs(u(idx)));

fprintf('\nDisturbance rejection results\n');
fprintf('RMS LOS error: %.6f deg\n',errorRMS);
fprintf('Peak absolute LOS error: %.6f deg\n',errorPeak);
fprintf('RMS control torque: %.6f N*m\n',controlRMS);
fprintf('Peak absolute control torque: %.6f N*m\n',controlPeak);
