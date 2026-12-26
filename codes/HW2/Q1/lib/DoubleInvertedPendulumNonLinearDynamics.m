function dx = DoubleInvertedPendulumNonLinearDynamics(t, x, u, m1, m2, l1, l2, r, g)
% x = [theta_w, theta_1, theta_2, theta_dot_w, theta_1_dot, theta_2_dot]
h1 = (m1*l1 + 2*m2*l1)*r;
h2 = m2*l2*r;
e1 = (1/12)*m1*(2*l1)^2 + m1*l1^2 + 4*m2*l1^2;
e2 = 2*m2*l1*l2;
e3 = (1/12)*m2*(2*l2)^2 + m2*l2^2;
g1 = (m1*l1 + 2*m2*l1)*g;
g2 = m2*l2*g;

E = [e1 e2*cos(x(2)-x(3)); e2*cos(x(2)-x(3)) e3];
F = [0 e2*sin(x(2)-x(3))*x(6); -e2*sin(x(2)-x(3))*x(5) 0];
G = [-g1*sin(x(2)); -g2*sin(x(3))];
H = [-h1*cos(x(2)); -h2*cos(x(3))];

inv_E = inv(E);
inv_E_F = inv_E*F;
inv_E_G = inv_E*G;
inv_E_H = inv_E*H;

A1 = [0 0 0 1 0 0;
      0 0 0 0 1 0;
      0 0 0 0 0 1;
      0 0 0 0 0 0;
      0 0 0 0 -inv_E_F(1) -inv_E_F(3);
      0 0 0 0 -inv_E_F(2) -inv_E_F(4)];
A2 = [0; 0; 0; 0; -inv_E_G(1); -inv_E_G(2)];
B = [0; 0; 0; 1; inv_E_H(1); inv_E_H(2)];

% dx_dt non-linear dynamics
dx = A1*x + A2 + B*u;





