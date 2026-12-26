function dx = sparseGalerkin(t,x,u,ahat,polyorder,usesine)
% Copyright 2015, All Rights Reserved
% Code by Steven L. Brunton
% For Paper, "Discovering Governing Equations from Data: 
%        Sparse Identification of Nonlinear Dynamical Systems"
% by S. L. Brunton, J. L. Proctor, and J. N. Kutz

x = cat(1,x,u);
xPool = poolData(x',length(x),polyorder,usesine);
dx = (xPool*ahat)';