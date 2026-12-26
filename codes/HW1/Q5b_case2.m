% Written by Alfiyandy Hariansyah (HKUST, Oct 2024)
% Initialization
m1 = 0.9;   % kg
m2 = 0.1;   % kg
L1 = 0.126; % m
L2 = 0.39;  % m
r = 0.0335; % m
g = 9.81;   % m/s^2
l1 = L1/2;  % m
l2 = L2/2;  % m

% Open-loop state space with disturbance input
a1 =  3*g*(m1 + 2*m2) / ((4*m1 + 3*m2)*l1);
a2 = -9*g*(m1 + 2*m2) / ((4*m1 + 3*m2)*2*l2);
a3 = -9*g*m2 / ((4*m1 + 3*m2)*2*l1);
a4 =  3*g*(m1 + 3*m2) / ((4*m1 + 3*m2)*l2);
b1 = -3*r*(2*m1 + m2) / ((4*m1 + 3*m2)*2*l1);
b2 = 3*m1*r / ((4*m1 + 3*m2)*2*l2);
m1 = -9 / ((4*m1 + 3*m2)*l1);
m2 = (6*m1 + 18*m2) / ((4*m1 + 3*m2)*l2*m2);
A = [0 0 0 1 0 0; 0 0 0 0 1 0; 0 0 0 0 0 1;
     0 0 0 0 0 0; 0 a1 a3 0 0 0; 0 a2 a4 0 0 0];
B = [0; 0; 0; 1; b1; b2];
M = [0; 0; 0; 0; m1; m2];
C = [1 0 0 0 0 0;
     0 1 0 0 0 0;
     0 0 1 0 0 0];
D = [0; 0; 0];
N = [0; 0; 0];

states = {'theta_w', 'theta_1', 'theta_2', 'theta_dot_w', 'theta_dot_1', 'theta_dot_2'};
inputs = {'u','d'};
outputs = {'theta_w','theta_1','theta_2'};
sys_ol = ss(A,[B M],C,[D N],'statename',states,'inputname',inputs,'outputname',outputs);

% LQR Controller
Q = C'*C;
Q(1,1) = 1;   % penalty for theta_w error
Q(2,2) = 10;  % penalty for theta_1 error
Q(3,3) = 100; % penalty for theta_2 error
R = 0.01;     % penalty for control effort
K = lqr(A,B,Q,R);
A_lqr = (A-B*K);
sys_lqr = ss(A_lqr,[B M],C,[D N],'statename',states,'inputname',inputs,'outputname',outputs);

% PID Controller
Kp = [K(1) K(2) K(3)]; % gain obtained from lqr
Ki = [0 0 0];          % zero gain
Kd = [K(4) K(5) K(6)]; % gain obtained from lqr
mdl = 'PID_case2';
simIn = Simulink.SimulationInput(mdl);

% Case-2
TF = 6; % final time
t = 0:0.01:TF;
r = zeros(size(t));
d = zeros(size(t));
d(t<=1) = 0.3;
xinit_lqr = [0; 0; 0; 0; 0; 0];
xinit_pid = [0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0];

% Run LQR
input_lqr = [r; d];
[y_lqr,t_lqr,x_lqr]=lsim(sys_lqr,input_lqr,t,xinit_lqr);

% Run PID
simIn = setModelParameter(simIn, 'FixedStep','0.01', 'StopTime','TF', 'SaveState','on');
simIn = setInitialState(simIn, xinit_pid);
simIn = setExternalInput(simIn, [0 0 0 0 0; 1 0 0 0 0.3; TF 0 0 0 0]);
simOut = sim(simIn);
y_pid = simOut.yout{1}.Values.Data;
t_pid = simOut.tout;
x_pid = simOut.xout;

% Control input for LQR
u_lqr = zeros(size(x_lqr,1),1);
for i = 1:size(x_lqr,1)
    cur_state = reshape(x_lqr(i,:),6,1);
    u_lqr(i) = - K * cur_state;
end

% Control input for PID
u_pid = simOut.u.Data;

figure(1);
subplot(311); plot(t_lqr,y_lqr(:,1)*180/pi,t_pid,y_pid(:,1)*180/pi); xlabel('Time - [s]'); ylabel('Theta_w - [deg]'); legend('LQR', 'PD'); grid on; title('LQR and PD Control');
subplot(312); plot(t_lqr,y_lqr(:,2)*180/pi,t_pid,y_pid(:,2)*180/pi); xlabel('Time - [s]'); ylabel('Theta_1 - [deg]'); legend('LQR', 'PD'); grid on;
subplot(313); plot(t_lqr,y_lqr(:,3)*180/pi,t_pid,y_pid(:,3)*180/pi); xlabel('Time - [s]'); ylabel('Theta_2 - [deg]'); legend('LQR', 'PD'); grid on;

figure(2);
subplot(211); plot(t_lqr,d); xlabel('Time - [s]'); ylabel('Force disturbance - [N]'); grid on; title('LQR and PD Control');
subplot(212); plot(t_lqr,u_lqr,t_pid,u_pid); xlabel('Time - [s]'); ylabel('Control input - [rad/s^2]'); legend('LQR', 'PD'); grid on;
