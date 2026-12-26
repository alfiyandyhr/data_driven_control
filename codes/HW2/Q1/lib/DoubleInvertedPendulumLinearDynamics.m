function dx = DoubleInvertedPendulumLinearDynamics(t, x, u, m1, m2, l1, l2, r, g)
% x = [theta_w, theta_1, theta_2, theta_dot_w, theta_1_dot, theta_2_dot]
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

% Linear dynamics
dx = A*x + B*u;





