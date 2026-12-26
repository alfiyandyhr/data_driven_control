% Written by Alfiyandy Hariansyah (HKUST, Oct 2024)
syms X G1 G2 G3 G4 H1 H2 H3 Y R;
eq = X == G2*((G1*(R - H3*Y)) - H2*(G3*(X + H1*Y)));
X_sol = solve(eq, X);
eq2 = Y == G4*(G3*(X_sol + H1*Y));
Y_sol = solve(eq2, Y);
TF = simplify(Y_sol/R);
