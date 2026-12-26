% Initialization
m1 = 0.9;
m2 = 0.1;
l1 = 0.063;
l2 = 0.195;
r = 0.0335;
g = 9.80665;

% Simulation settings
dt = 0.01;
t_end = 10;
x0 = [0 -0.01 0.01 0 0 0];

% Simulation of linear dynamics with u=-K*x
K = [66 -5433 18157 102 412 2842];
tspan = 0:dt:t_end;
N = length(tspan);
options = odeset('RelTol',1e-12,'AbsTol',1e-12*ones(1,size(x0,2)));
[tA,xA]=ode45(@(t,x)DoubleInvertedPendulumLinearDynamics(t,x,-K*x,m1,m2,l1,l2,r,g),tspan,x0,options);

% Requested control input
uA = zeros(size(xA,1),1);
for i = 1:size(xA,1)
    cur_state = reshape(xA(i,:),6,1);
    uA(i) = -K*cur_state;
end

% Training data
% data = readtable("HW2_SINDy_training_data_original.xlsx");
% data = readtable("HW2_SINDy_training_data_splined.csv");
data = readtable("HW2_SINDy_training_data_predicted.csv");
x = cat(2,data.theta_w,data.theta_1,data.theta_2,data.dtheta_w,data.dtheta_1,data.dtheta_2,data.ddtheta_w_dot);
dx = cat(2,data.dtheta_w,data.dtheta_1,data.dtheta_2,data.ddtheta_w_dot,data.ddtheta_1_dot,data.ddtheta_2_dot);

% Pool data  (i.e., build library of nonlinear time series)
polyorder=1;
usesine=0;
Theta = poolData(x,size(x,2),polyorder,usesine);
m = size(Theta,2);

% Compute sparse regression: sequential least squares
lambda = 0.025;      % lambda is our sparsification knob.
Xi = sparsifyDynamics(Theta,dx,lambda,size(x,2)-1);
poolDataLIST({'x1','x2','x3', 'x4', 'x5', 'x6','u'},Xi,size(x,2),polyorder,usesine);

% Identified dynamics via SINDy with control
tspan = 0:dt:t_end;
N = length(tspan);
options = odeset('RelTol',1e-12,'AbsTol',1e-12*ones(1,size(x0,2)));
[tB,xB]=ode45(@(t,x)sparseGalerkin(t,x,-K*x,Xi,polyorder,usesine),tspan,x0,options);

% Requested control input
uB = zeros(size(xB,1),1);
for i = 1:size(xB,1)
    cur_state = reshape(xB(i,:),6,1);
    uB(i) = -K*cur_state;
end

% Plot
figure(1);
subplot(411); plot(tA,uA,tB,uB); xlabel('Time - [s]'); ylabel('u - [rad/s2]'); legend('Linear','SINDy'); grid on; title('Model-based linear dynamics vs SINDy');
subplot(412); plot(tA,xA(:,1)*180/pi,tB,xB(:,1)*180/pi); xlabel('Time - [s]'); ylabel('Theta_w - [deg]'); legend('Linear','SINDy'); grid on;
subplot(413); plot(tA,xA(:,2)*180/pi,tB,xB(:,2)*180/pi); xlabel('Time - [s]'); ylabel('Theta_1 - [deg]'); legend('Linear','SINDy'); grid on;
subplot(414); plot(tA,xA(:,3)*180/pi,tB,xB(:,3)*180/pi); xlabel('Time - [s]'); ylabel('Theta_2 - [deg]'); legend('Linear','SINDy'); grid on;
