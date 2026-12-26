% Initialization
m1 = 0.9;
m2 = 0.1;
l1 = 0.063;
l2 = 0.195;
r = 0.0335;
g = 9.80665;

a1 = 3*g*(m1+2*m2)/(l1*(4*m1+3*m2));
a2 = -9*g*m2/(2*l1*(4*m1+3*m2));
a3 = -9*g*(m1+2*m2)/(2*l2*(4*m1+3*m2));
a4 = 3*g*(m1+3*m2)/(l2*(4*m1+3*m2));
b1 = -3*r*(2*m1+m2)/(2*l1*(4*m1+3*m2));
b2 = 3*m1*r/(2*l2*(4*m1+3*m2));

A = [0 0 0 1 0 0;
     0 0 0 0 1 0;
     0 0 0 0 0 1;
     0 0 0 0 0 0;
     0 a1 a2 0 0 0;
     0 a3 a4 0 0 0];
B = [0; 0; 0; 1; b1; b2];

% LQR controller
C = [1 0 0 0 0 0;
     0 1 0 0 0 0;
     0 0 1 0 0 0];
Q = C'*C;
Q(1,1) = 0.1;
Q(2,2) = 1000;
Q(3,3) = 1000;
R = 0.00003;
K_lqr = lqr(A,B,Q,R)

% Simulation of linear dynamics with u=-K_lqr*x
tspan = .01:.01:5.6;
N = length(tspan);
x0 = [0 0.2309 0.0422 0 0 0];
options = odeset('RelTol',1e-12,'AbsTol',1e-12*ones(1,size(x0,2)));
[t_sim,x_sim]=ode45(@(t,x) DoubleInvertedPendulumLinearDynamics(t,x,-K_lqr*x,m1,m2,l1,l2,r,g),tspan,x0,options);

data = readtable("experiment_data_trimmed.csv");
t_exp = data.time;
x_exp = cat(2,data.theta_1,data.theta_2);


% Plot
figure(1);
subplot(311); plot(t_sim,x_sim(:,1)*180/pi); xlabel('Time - [s]'); ylabel('Theta_w - [deg]'); legend('Simulation'); grid on;
subplot(312); plot(t_sim,x_sim(:,2)*180/pi,t_exp,x_exp(:,1)*180/pi); xlabel('Time - [s]'); ylabel('Theta_1 - [deg]'); legend('Simulation','Experiment'); grid on;
subplot(313); plot(t_sim,x_sim(:,3)*180/pi,t_exp,x_exp(:,2)*180/pi); xlabel('Time - [s]'); ylabel('Theta_2 - [deg]'); legend('Simulation','Experiment'); grid on;
