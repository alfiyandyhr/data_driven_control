% Written by Alfiyandy Hariansyah (HKUST, Oct 2024)
syms m_1 m_2 l_1 l_2 r g;
syms theta_w theta_1 theta_2 theta_dot_w theta_dot_1 theta_dot_2;

% Inertia
L_1 = 2*l_1;
L_2 = 2*l_2;
I_1 = (1/12)*m_1*L_1^2;
I_2 = (1/12)*m_2*L_2^2;

% Matrices E, F, G, H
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

% Matrices A, B, C, D
H_0 = subs(H,{theta_1 theta_2}, {0 0});
inv_E = inv(E);
inv_E_0 = subs(inv_E,{theta_1 theta_2},{0 0});
diff_G = jacobian(G,[theta_1 theta_2]);
diff_G_0 = subs(diff_G, {theta_1 theta_2}, {0 0});
a = -inv_E_0*diff_G_0;
b = inv_E_0*H_0;
A = [0 0 0 1 0 0; 0 0 0 0 1 0; 0 0 0 0 0 1; 0 0 0 0 0 0; 0 a(1) a(3) 0 0 0; 0 a(2) a(4) 0 0 0];
B = [0; 0; 0; 1; b(1); b(2)];
C = [1 0 0 0 0 0; 0 1 0 0 0 0; 0 0 1 0 0 0];
A_latex = latex(simplify(A));
B_latex = latex(simplify(B));
C_latex = latex(sym(C));

% Transfer function (s)
syms s
TF = C/(s*eye(6)-A)*B;
TF_latex = latex(simplify(TF));

% Controllability matrix
syms c1 c2 c3 c4 c5 c6
CM = simplify([B A*B A^2*B A^3*B A^4*B A^5*B]);
CM_latex = latex([0 1 0 0 0 0; 0 c1 0 c2 0 c3; 0 c4 0 c5 0 c6; ...
                  1 0 0 0 0 0; c1 0 c2 0 c3 0; c4 0 c5 0 c6 0]);
c1 = latex(CM(2,2));
c2 = latex(CM(2,4));
c3 = latex(CM(2,6));
c4 = latex(CM(3,2));
c5 = latex(CM(3,4));
c6 = latex(CM(3,6));
rank_CM = rank(CM);

% Observability matrix
syms o1 o2 o3 o4 o5 o6 o7 o8
OM = simplify([C; C*A; C*A^2; C*A^3; C*A^4; C*A^5]);
OM_latex = latex([1 0 0 0 0 0; 0 1 0 0 0 0; 0 0 1 0 0 0; 0 0 0 1 0 0; 0 0 0 0 1 0; 0 0 0 0 0 1; ...
     0 0 0 0 0 0; 0 o1 o2 0 0 0; 0 o3 o4 0 0 0; 0 0 0 0 0 0; 0 0 0 0 o1 o2; 0 0 0 0 o3 o4; ...
     0 0 0 0 0 0; 0 o5 o6 0 0 0; 0 o7 o8 0 0 0; 0 0 0 0 0 0; 0 0 0 0 o5 o6; 0 0 0 0 o7 o8]);
o1_latex = latex(OM(8,2));
o2_latex = latex(OM(8,3));
o3_latex = latex(OM(9,2));
o4_latex = latex(OM(9,3));
o5_latex = latex(OM(14,2));
o6_latex = latex(OM(14,3));
o7_latex = latex(OM(15,2));
o8_latex = latex(OM(15,3));
rank_OM = rank(OM);