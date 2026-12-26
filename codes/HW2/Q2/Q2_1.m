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

% Max and min val of control input
u_max = inf;
u_min = -inf;

% Simulation of linear dynamics with u=-K_hw*x (from HW)
K_hw = [66 -5433 18157 102 412 2842];
tspan = .01:.01:6;
N = length(tspan);
x0 = [0 -0.1745 0.1745 0 0 0];
options = odeset('RelTol',1e-12,'AbsTol',1e-12*ones(1,size(x0,2)));
[t1,x1]=ode45(@(t,x) DoubleInvertedPendulumLinearDynamics(t,x,min(u_max,max(u_min,-K_hw*x)),m1,m2,l1,l2,r,g),tspan,x0,options);

% LQR controller
C = [1 0 0 0 0 0;
     0 1 0 0 0 0;
     0 0 1 0 0 0];
Q = C'*C;
Q(1,1) = 0.1;
Q(2,2) = 1000;
Q(3,3) = 1000;
R = 0.00003;
K_lqr = lqr(A,B,Q,R);

% K_hw vs K_lqr
K_hw
K_lqr

% Simulation of linear dynamics with u=-K_lqr*x
tspan = .01:.01:6;
N = length(tspan);
x0 = [0 -0.1745 0.1745 0 0 0];
options = odeset('RelTol',1e-12,'AbsTol',1e-12*ones(1,size(x0,2)));
[t2,x2]=ode45(@(t,x) DoubleInvertedPendulumLinearDynamics(t,x,min(u_max,max(u_min,-K_lqr*x)),m1,m2,l1,l2,r,g),tspan,x0,options);

% Requested control input
u1 = zeros(size(x1,1),1);
for i = 1:size(x1,1)
    cur_state = reshape(x1(i,:),6,1);
    u1(i) = min(u_max, max(u_min, -K_hw*cur_state));
end
u2 = zeros(size(x2,1),1);
for i = 1:size(x2,1)
    cur_state = reshape(x2(i,:),6,1);
    u2(i) = min(u_max, max(u_min, -K_lqr*cur_state));
end

% Plot
figure(1);
subplot(511); plot(t1,u1,t2,u2); xlabel('Time - [s]'); ylabel('u - [rad/s2]'); legend('HW','MyController'); grid on; title('Model-based linear dynamics');
subplot(512); plot(t1,x1(:,4)*9.5493,t2,x2(:,4)*9.5493); xlabel('Time - [s]'); ylabel('Wheel speed - RPM'); legend('HW','MyController'); grid on;
subplot(513); plot(t1,x1(:,1)*180/pi,t2,x2(:,1)*180/pi); xlabel('Time - [s]'); ylabel('Theta_w - [deg]'); legend('From HW','MyController'); grid on;
subplot(514); plot(t1,x1(:,2)*180/pi,t2,x2(:,2)*180/pi); xlabel('Time - [s]'); ylabel('Theta_1 - [deg]'); legend('From HW','MyController'); grid on;
subplot(515); plot(t1,x1(:,3)*180/pi,t2,x2(:,3)*180/pi); xlabel('Time - [s]'); ylabel('Theta_2 - [deg]'); legend('From HW','MyController'); grid on;
