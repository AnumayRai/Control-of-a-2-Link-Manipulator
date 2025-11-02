close all; clear;

%% Parameters

m_1 = 5;  
m_2 = 3;

l_1 = 0.25; 
l_2 = 0.15;

g = 9.81;

kp = 500; kd = 50; ki = 300;
Kp = [kp, kp]; Kd = [kd, kd]; Ki = [ki, ki];

% 6-element state: [q1, q2, q1dot, q2dot, e_int1, e_int2]

q_initial = [0.2; 0.15; 0; 0; 0; 0];   
q_desired = [0; 0];              
tspan = [0 10]; 

%% Dynamics function for ode45

dyn = @(t,q) Manipulator_Dynamics(t, q, m_1, m_2, l_1, l_2, g, Kp, Ki, Kd, q_desired);
options = odeset('RelTol', 1e-6, 'AbsTol', 1e-6);
[t, q] = ode45(dyn, tspan, q_initial, options); 

%% Computing torques for plotting

tau_log = zeros(length(t),2);

for i = 1:length(t)  
    [~, tau_now] = Manipulator_Dynamics(t(i), q(i,:)', m_1, m_2, l_1, l_2, g, Kp, Ki, Kd, q_desired);
    tau_log(i,:) = tau_now';
end

%% Computing errors for plotting

e1 = q_desired(1) - q(:,1);
e2 = q_desired(2) - q(:,2);

%% Plots

figure;
subplot(2,1,1);
plot(t, q(:,1), 'r');
xlabel('Time (s)'); ylabel('Theta 1 (rad)');
title("Theta 1 vs t (PID Control, Kp=" + kp + ", Kd="+ kd +", Ki=" + ki + ")");
subplot(2,1,2);
plot(t, q(:,2), 'b');
xlabel('Time (s)'); ylabel('Theta 2 (rad)');
title("Theta 2 vs t (PI Control, Kp=" + kp + ", Kd="+ kd +", Ki=" + ki + ")");
sgtitle('Joint Angles vs Time (PID Control)');

figure;
subplot(2,1,1);
plot(t, e1, 'r');
xlabel('Time (s)'); ylabel('Error 1 (rad)');
title("Error 1 vs t (PID Control, Kp=" + kp + ", Kd="+ kd +", Ki=" + ki + ")");
subplot(2,1,2);
plot(t, e2, 'b');
xlabel('Time (s)'); ylabel('Error 2 (rad)');
title("Error 2 vs t (PID Control, Kp=" + kp + ", Kd="+ kd +", Ki=" + ki + ")");
sgtitle('Error vs Time (PID Control)');

figure;
subplot(2,1,1);
plot(t, tau_log(:,1), 'r');
xlabel('Time (s)'); ylabel('tau (Nm)');
title("Tau 1 vs t (PID Control, Kp=" + kp + ", Kd="+ kd +", Ki=" + ki + ")");
subplot(2,1,2);
plot(t, tau_log(:,2), 'b');
xlabel('Time (s)'); ylabel('tau (Nm)');
title("Tau 2 vs t (PID Control, Kp=" + kp + ", Kd="+ kd +", Ki=" + ki + ")");
sgtitle('Joint Torques vs Time (PID Control)');