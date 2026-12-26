% Written by Alfiyandy Hariansyah (HKUST, Oct 2024)
syms m_1 m_2 m_w I_1 I_2 l_1 l_2 r g u;
syms tw(t) t1(t) t2(t)              % theta as a function of t
syms tw_dot(t) t1_dot(t) t2_dot(t)  % theta dot as a function of t
syms theta_w theta_1 theta_2;
syms theta_dot_w theta_dot_1 theta_dot_2;
syms theta_ddot_w theta_ddot_1 theta_ddot_2;

% Positions
xw = tw * r;
x1 = xw + l_1*sin(t1);
y1 = l_1*cos(t1);
x2 = xw + 2*l_1*sin(t1) + l_2*sin(t2);
y2 = 2*l_1*cos(t1) + l_2*cos(t2);

% Velocities
xw_dot = diff(xw,t);
x1_dot = diff(x1,t);
y1_dot = diff(y1,t);
x2_dot = diff(x2,t);
y2_dot = diff(y2,t);

% Energies
Tw = 0.5*m_w*xw_dot^2;
Vw = 0;
T_1 = 0.5*I_1*t1_dot^2 + 0.5*m_1*(x1_dot^2 + y1_dot^2);
T_2 = 0.5*I_2*t2_dot^2 + 0.5*m_2*(x2_dot^2 + y2_dot^2);
V1 = m_1*g*y1;
V2 = m_2*g*y2;

% Lagrangian L
T_total = Tw + T_1 + T_2;
V_total = Vw + V1 + V2;
L = T_total - V_total;
L = subs(L,diff(tw,t),tw_dot);
L = subs(L,diff(t1,t),t1_dot);
L = subs(L,diff(t2,t),t2_dot);
L_latex = subs(L,tw,theta_w);
L_latex = subs(L_latex,t1,theta_1);
L_latex = subs(L_latex,t2,theta_2);
L_latex = subs(L_latex,tw_dot,theta_dot_w);
L_latex = subs(L_latex,t1_dot,theta_dot_1);
L_latex = subs(L_latex,t2_dot,theta_dot_2);
L_latex = latex(L_latex);

% Lagrange equations
a = diff(L, tw);
b = diff(L, t1);
c = diff(L, t2);
d = diff(L, tw_dot);
e = diff(L, t1_dot);
f = diff(L, t2_dot);
dd_dt = diff(d,t);
de_dt = diff(e,t);
df_dt = diff(f,t);
eq1 = simplify(dd_dt - a);
eq2 = simplify(de_dt - b);
eq3 = simplify(df_dt - c);

% First Lagrange equation written in LaTeX
eq1 = subs(eq1,diff(tw,t),theta_dot_w);
eq1 = subs(eq1,diff(t1,t),theta_dot_1);
eq1 = subs(eq1,diff(t2,t),theta_dot_2);
eq1 = subs(eq1,diff(tw_dot,t), theta_ddot_w);
eq1 = subs(eq1,diff(t1_dot,t), theta_ddot_1);
eq1 = subs(eq1,diff(t2_dot,t), theta_ddot_2);
eq1 = subs(eq1,tw,theta_w);
eq1 = subs(eq1,t1,theta_1);
eq1 = subs(eq1,t2,theta_2);
eq1 = subs(eq1,tw_dot,theta_dot_w);
eq1 = subs(eq1,t1_dot,theta_dot_1);
eq1 = subs(eq1,t2_dot,theta_dot_2);
eq1 = collect(eq1,theta_ddot_2);
eq1 = collect(eq1,theta_ddot_1);
eq1 = collect(eq1,theta_ddot_w);
eq1 = collect(eq1,theta_dot_2);
eq1 = collect(eq1,theta_dot_1);
eq1 = collect(eq1,theta_dot_w);
eq1_latex = latex(eq1);

% Second Lagrange equation written in LaTeX
eq2 = subs(eq2,diff(tw,t),theta_dot_w);
eq2 = subs(eq2,diff(t1,t),theta_dot_1);
eq2 = subs(eq2,diff(t2,t),theta_dot_2);
eq2 = subs(eq2,diff(tw_dot,t), theta_ddot_w);
eq2 = subs(eq2,diff(t1_dot,t), theta_ddot_1);
eq2 = subs(eq2,diff(t2_dot,t), theta_ddot_2);
eq2 = subs(eq2,tw,theta_w);
eq2 = subs(eq2,t1,theta_1);
eq2 = subs(eq2,t2,theta_2);
eq2 = subs(eq2,tw_dot,theta_dot_w);
eq2 = subs(eq2,t1_dot,theta_dot_1);
eq2 = subs(eq2,t2_dot,theta_dot_2);
eq2 = collect(eq2,theta_ddot_2);
eq2 = collect(eq2,theta_ddot_1);
eq2 = collect(eq2,theta_ddot_w);
eq2 = collect(eq2,theta_dot_2);
eq2 = collect(eq2,theta_dot_1);
eq2 = collect(eq2,theta_dot_w);
eq2_latex = latex(eq2);

% Third Lagrange equation written in LaTeX
eq3 = subs(eq3,diff(tw,t),theta_dot_w);
eq3 = subs(eq3,diff(t1,t),theta_dot_1);
eq3 = subs(eq3,diff(t2,t),theta_dot_2);
eq3 = subs(eq3,diff(tw_dot,t), theta_ddot_w);
eq3 = subs(eq3,diff(t1_dot,t), theta_ddot_1);
eq3 = subs(eq3,diff(t2_dot,t), theta_ddot_2);
eq3 = subs(eq3,tw,theta_w);
eq3 = subs(eq3,t1,theta_1);
eq3 = subs(eq3,t2,theta_2);
eq3 = subs(eq3,tw_dot,theta_dot_w);
eq3 = subs(eq3,t1_dot,theta_dot_1);
eq3 = subs(eq3,t2_dot,theta_dot_2);
eq3 = collect(eq3,theta_ddot_2);
eq3 = collect(eq3,theta_ddot_1);
eq3 = collect(eq3,theta_ddot_w);
eq3 = collect(eq3,theta_dot_2);
eq3 = collect(eq3,theta_dot_1);
eq3 = collect(eq3,theta_dot_w);
eq3_latex = latex(eq3);