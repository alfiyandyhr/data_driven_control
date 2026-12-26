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

% Open-loop state space
a1 =  3*g*(m1 + 2*m2) / ((4*m1 + 3*m2)*l1);
a2 = -9*g*(m1 + 2*m2) / ((4*m1 + 3*m2)*2*l2);
a3 = -9*g*m2 / ((4*m1 + 3*m2)*2*l1);
a4 =  3*g*(m1 + 3*m2) / ((4*m1 + 3*m2)*l2);
b1 = -3*r*(2*m1 + m2) / ((4*m1 + 3*m2)*2*l1);
b2 = 3*m1*r / ((4*m1 + 3*m2)*2*l2);
A = [0 0 0 1 0 0; 0 0 0 0 1 0; 0 0 0 0 0 1;
     0 0 0 0 0 0; 0 a1 a3 0 0 0; 0 a2 a4 0 0 0];
B = [0; 0; 0; 1; b1; b2];
C = [1 0 0 0 0 0;
     0 1 0 0 0 0;
     0 0 1 0 0 0];
D = 0;
states = {'theta_w', 'theta_1', 'theta_2', 'theta_dot_w', 'theta_dot_1', 'theta_dot_2'};
input = {'u'};
output = {'y'};
sys_ol = ss(A,B,C,D,'statename',states,'inputname',input,'outputname',output);

% LQR Controller
Q = C'*C;
Q(1,1) = 1;   % penalty for theta_w error
Q(2,2) = 10;  % penalty for theta_1 error
Q(3,3) = 100; % penalty for theta_2 error
R = 0.01;     % penalty for control effort
K = lqr(A,B,Q,R);
A_lqr = (A-B*K);
sys_lqr = ss(A_lqr,B,C,D);

% PID Controller
Kp = [K(1) K(2) K(3)]; % gain obtained from lqr
Ki = [0 0 0];          % zero gain
Kd = [K(4) K(5) K(6)]; % gain obtained from lqr
mdl = 'PID_case1';
simIn = Simulink.SimulationInput(mdl);

% Case-1
TF = 4; % final time
t = 0:0.01:TF;
r = zeros(size(t));
xinit_lqr = [0; -0.1745; 0.1745; 0; 0; 0];
xinit_pid = [0; -0.1745; 0.1745; 0; 0; 0; 0; 0; 0.1745; 0.1745; -0.1745; -0.1745];

% Run LQR
[y_lqr,t_lqr,x_lqr]=lsim(sys_lqr,r,t,xinit_lqr);

% Run PID
simIn = setModelParameter(simIn, 'FixedStep','0.01', 'StopTime','TF', 'SaveState','on');
simIn = setInitialState(simIn, xinit_pid);
simIn = setExternalInput(simIn, [0 0 0 0; TF 0 0 0]);
simOut = sim(simIn);
y_pid = simOut.yout{1}.Values.Data;
t_pid = simOut.tout;
x_pid = simOut.xout;

figure(1);
subplot(311); plot(t_lqr,y_lqr(:,1)*180/pi,t_pid,y_pid(:,1)*180/pi); xlabel('Time - [s]'); ylabel('Theta_w - [deg]'); legend('LQR', 'PD'); grid on; title('LQR and PD Control');
subplot(312); plot(t_lqr,y_lqr(:,2)*180/pi,t_pid,y_pid(:,2)*180/pi); xlabel('Time - [s]'); ylabel('Theta_1 - [deg]'); legend('LQR', 'PD'); grid on;
subplot(313); plot(t_lqr,y_lqr(:,3)*180/pi,t_pid,y_pid(:,3)*180/pi); xlabel('Time - [s]'); ylabel('Theta_2 - [deg]'); legend('LQR', 'PD'); grid on;
