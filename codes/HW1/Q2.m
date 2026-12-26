% Written by Alfiyandy Hariansyah (HKUST, Oct 2024)
syms s k;
A = [0 1 0; 0 0 1; -1 -5 -2-k];
B = [1; 0; 4];
C = [1 -9 12];
D = 0;
I = [1 0 0; 0 1 0; 0 0 1];
char_eq = det(s*I - A);
TF = simplify(C/(s*I-A)*B);

% Create systems with different k values and plot the root locus
k_vals = [-1.0 -1.6 -1.8 -2.0 -3.0];
sys = []; % container of systems
for i = 1:size(k_vals,2)
    A_var = double(subs(A,k,k_vals(i)));
    [num,den] = ss2tf(A_var,B,C,D);
    sys = [sys tf(num, den)];
end
rlocus(sys(1),sys(2),sys(3),sys(4),sys(5));
legend('k = '+string(k_vals(1)), 'k = '+string(k_vals(2)), 'k = '+string(k_vals(3)), ...
    'k = '+string(k_vals(4)), 'k = '+string(k_vals(5)), 'Location', 'northwest');
xlim([-1.8 1.0]);
ylim([-2.5 2.5]);
