% Written by Alfiyandy Hariansyah (HKUST, Oct 2024)
syms m_1 m_2 l_1 l_2 r g;
syms theta_w theta_1 theta_2 theta_dot_w theta_dot_1 theta_dot_2;

% Inertia
L_1 = 2*l_1;
L_2 = 2*l_2;
I_1 = (1/12)*m_1*L_1^2;
I_2 = (1/12)*m_2*L_2^2;

% Matrices E, F, G, H, J with force disturbance
h1 = (m_1*l_1 + 2*m_2*l_1)*r;
h2 = m_2*l_2*r;
e1 = I_1 + m_1*l_1^2 + 4*m_2*l_1^2;
e2 = 2*m_2*l_1*l_2;
e3 = I_2 + m_2*l_2^2;
g1 = (m_1*l_1 + 2*m_2*l_1)*g;
g2 = m_2*l_2*g;
E = [e1 e2*cos(theta_1-theta_2); e2*cos(theta_1-theta_2) e3];
F = [0 e2*sin(theta_1-theta_2)*theta_dot_2; -e2*sin(theta_1-theta_2)*theta_dot_1 0];
G = [-g1*sin(theta_1); -g2*sin(theta_2)];
H = [-h1*cos(theta_1); -h2*cos(theta_2)];
J = [0; 2*l_2*cos(theta_2)];

% Matrices A, B, C, D, M, N (with force disturbance)
H_0 = subs(H,{theta_1 theta_2}, {0 0});
J_0 = subs(J,theta_2,0);
inv_E = inv(E);
inv_E_0 = subs(inv_E,{theta_1 theta_2},{0 0});
diff_G = jacobian(G,[theta_1 theta_2]);
diff_G_0 = subs(diff_G, {theta_1 theta_2}, {0 0});
a = -inv_E_0*diff_G_0;
b = inv_E_0*H_0;
m = inv_E_0*J_0;
A = [0 0 0 1 0 0; 0 0 0 0 1 0; 0 0 0 0 0 1; 0 0 0 0 0 0; 0 a(1) a(2) 0 0 0; 0 a(3) a(4) 0 0 0];
B = [0; 0; 0; 1; b(1); b(2)];
C = [1 0 0 0 0 0; 0 1 0 0 0 0; 0 0 1 0 0 0];
D = [0; 0; 0];
M = [0; 0; 0; 0; m(1); m(2)];
N = [0; 0; 0];
A_latex = latex(simplify(A));
B_latex = latex(simplify(B));
C_latex = latex(sym(C));
D_latex = latex(sym(D));
M_latex = latex(simplify(sym(M)));
N_latex = latex(sym(N));