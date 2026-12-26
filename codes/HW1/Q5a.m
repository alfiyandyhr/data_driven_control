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

% Open-loop transfer functions
s = tf('s');
k1_1 = - 4*l2*m1 - 2*l2*m2;
k1_2 = 3*g*m1 + 6*g*m2;
k1_3 = 16*l1*l2*m1 + 12*l1*l2*m2;
k1_4 = - 12*g*l1*m1 - 36*g*l1*m2 - 12*g*l2*m1 - 24*g*l2*m2;
k1_5 = 9*g^2*m1 + 18*g^2*m2;
k2_1 = 2*l1*m1;
k2_2 = 3*g*m1 + 6*g*m2;
TF_w = 1/s^2;
TF_1 = 3*r*(k1_1*s^2 + k1_2) / (k1_3*s^4 + k1_4*s^2 + k1_5);
TF_2 = 3*r*(k2_1*s^2 + k1_2) / (k1_3*s^4 + k1_4*s^2 + k1_5);

% Zeroes, poles, and gains
[num1, den1] = tfdata(TF_1,'v');
[num2, den2] = tfdata(TF_2,'v');
[z1, p1, k1] = tf2zp(num1, den1);
[z2, p2, k2] = tf2zp(num2, den2);

% Open-loop system in state-space form
a1 =  3*g*(m1 + 2*m2) / ((4*m1 + 3*m2)*l1);
a2 = -9*g*(m1 + 2*m2) / ((4*m1 + 3*m2)*2*l2);
a3 = -9*g*m2 / ((4*m1 + 3*m2)*2*l1);
a4 =  3*g*(m1 + 3*m2) / ((4*m1 + 3*m2)*l2);
b1 = -3*r*(2*m1 + m2) / ((4*m1 + 3*m2)*2*l1);
b2 = 3*m1*r / ((4*m1 + 3*m2)*2*l2);
A = [0 0 0 1 0 0; 0 0 0 0 1 0; 0 0 0 0 0 1;
     0 0 0 0 0 0; 0 a1 a3 0 0 0; 0 a2 a4 0 0 0];
B = [0; 0; 0; 1; b1; b2];
% C = [1 0 0 0 0 0; 0 1 0 0 0 0; 0 0 1 0 0 0];
C = [0 0 1 0 0 0];
D = 0;
sys_ol = ss(A,B,C,D);

% Closed-loop with control law u = -K*K0*x
K0 = [66 -5433 18157 102 412 2842]; % from the HW

% Create systems with different K values and plot the root locus
K = [1.0 0.5 0.2 0.1];
sys = []; % container of systems
for i = 1:size(K,2)
    A_cl = A - B*K(i)*K0;
    sys = [sys ss(A_cl,B,C,D)];
end
rlocus(sys(1),sys(2),sys(3),sys(4));
legend('k = '+string(K(1)), 'k = '+string(K(2)), ...
       'k = '+string(K(3)), 'k = '+string(K(4)), ...
       'Location', 'northeast');

% Choose K = 0.5
K_chosen = 0.5;
A_cl = A - B*K_chosen*K0;
sys_cl = ss(A_cl,B,C,D);
bode(sys_cl);
controlSystemDesigner(sys_cl);

% Closed-loop transfer function for theta_2
[num2_cl, den2_cl] = ss2tf(A_cl, B, C, D);
TF_2_cl = tf(num2_cl, den2_cl);
[z2_cl, p2_cl, k2_cl] = tf2zp(num2_cl, den2_cl);