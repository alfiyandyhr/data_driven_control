# Written by Alfiyandy Hariansyah (HKUST) - November 2024
from control.matlab import ss, lsim, lqr
from scipy.integrate import solve_ivp
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

def linear_double_inverted_pendulum(m1,m2,l1,l2,r,g):
	a1 = 3*g*(m1+2*m2)/(l1*(4*m1+3*m2));
	a2 = -9*g*m2/(2*l1*(4*m1+3*m2));
	a3 = -9*g*(m1+2*m2)/(2*l2*(4*m1+3*m2));
	a4 = 3*g*(m1+3*m2)/(l2*(4*m1+3*m2));
	b1 = -3*r*(2*m1+m2)/(2*l1*(4*m1+3*m2));
	b2 = 3*m1*r/(2*l2*(4*m1+3*m2));

	A = np.array([[0, 0, 0, 1, 0, 0],
				  [0, 0, 0, 0, 1, 0],
				  [0, 0, 0, 0, 0, 1],
				  [0, 0, 0, 0, 0, 0],
				  [0, a1, a2, 0, 0, 0],
				  [0, a3, a4, 0, 0, 0]])
	B = np.array([[0],[0],[0],[1],[b1],[b2]])
	C = np.array([[1, 0, 0, 0, 0, 0],
				  [0, 1, 0, 0, 0, 0],
				  [0, 0, 1, 0, 0, 0]])
	D = np.zeros((C.shape[0],B.shape[1]))

	return A, B, C, D

def nonlinear_double_inverted_pendulum(x,m1,m2,l1,l2,r,g):
	h1 = (m1*l1 + 2*m2*l1)*r;
	h2 = m2*l2*r;
	e1 = (1/12)*m1*(2*l1)**2 + m1*l1**2 + 4*m2*l1**2;
	e2 = 2*m2*l1*l2;
	e3 = (1/12)*m2*(2*l2)**2 + m2*l2**2;
	g1 = (m1*l1 + 2*m2*l1)*g;
	g2 = m2*l2*g;

	E = np.array([[e1, e2*np.cos(x[1]-x[2])],
				  [e2*np.cos(x[1]-x[2]), e3]])
	F = np.array([[0, e2*np.sin(x[1]-x[2])*x[5]],
				  [-e2*np.sin(x[1]-x[2])*x[4], 0]])
	G = np.array([[-g1*np.sin(x[1])],
				  [-g2*np.sin(x[2])]])
	H = np.array([[-h1*np.cos(x[1])],
				  [-h2*np.cos(x[2])]])

	inv_E = np.linalg.inv(E);
	inv_E_F = np.matmul(inv_E,F);
	inv_E_G = np.matmul(inv_E,G);
	inv_E_H = np.matmul(inv_E,H);

	A1 = np.array([[0, 0, 0, 1, 0, 0],
				   [0, 0, 0, 0, 1, 0],
				   [0, 0, 0, 0, 0, 1],
				   [0, 0, 0, 0, 0, 0],
				   [0, 0, 0, 0, -inv_E_F[0,0], -inv_E_F[0,1]],
				   [0, 0, 0, 0, -inv_E_F[1,0], -inv_E_F[1,1]]])
	A2 = np.array([[0], [0], [0], [0], [-inv_E_G[0,0]], [-inv_E_G[1,0]]])
	B = np.array([[0], [0], [0], [1], [inv_E_H[0,0]], [inv_E_H[1,0]]])
	C = np.array([[1, 0, 0, 0, 0, 0],
				  [0, 1, 0, 0, 0, 0],
				  [0, 0, 1, 0, 0, 0]])
	D = np.zeros((C.shape[0],B.shape[1]))

	return A1, A2, B, C, D

def rhs(t, x, K, m1, m2, l1, l2, r, g, nonlinear):
	if nonlinear:
		A1, A2, B, _, _ = nonlinear_double_inverted_pendulum(x,m1,m2,l1,l2,r,g)
		# RHS calculation (calc x_dot)
		u = -np.matmul(K.reshape(1,6),x.reshape(-1,1))[0][0] # full-state feedback
		x_dot = np.matmul(A1,x.reshape(-1,1)) + A2 + B*u
	else:
		A, B, _, _ = linear_double_inverted_pendulum(m1,m2,l1,l2,r,g)
		# RHS calculation (calc x_dot)
		u = -np.matmul(K.reshape(1,6),x.reshape(-1,1))[0][0] # full-state feedback
		x_dot = np.matmul(A,x.reshape(-1,1)) + B*u
	return x_dot.reshape(-1)

if __name__ == '__main__':

	# Linear double-inverted pendulum dynamics
	m1 = 0.9
	m2 = 0.1
	l1 = 0.063
	l2 = 0.195
	r = 0.0335
	g = 9.80665
	A, B, C, D = linear_double_inverted_pendulum(m1,m2,l1,l2,r,g)
	linear_dip = ss(A, B, C, D)

	# LQR-based control design
	Q = np.eye(6)
	Q[0,0] = 0.1
	Q[1,1] = 1000
	Q[2,2] = 1000
	Q[3,3] = 0
	Q[4,4] = 0
	Q[5,5] = 0
	R = 0.00003
	K_lqr, _, _ = lqr(A, B, Q, R)

	# Full-state feedback control u=-K*x
	K_hw = np.array([[66, -5433, 18157, 102, 412, 2842]])
	K_lqr = np.array([[58, -6269, 19582, 73, 411, 2892]])

	linear_dip_with_controlA = ss(A-B*K_hw, B, C, D)
	linear_dip_with_controlC = ss(A-B*K_lqr, B, C, D)

	# Linear simulation
	t = np.arange(0,6,0.01)
	x0 = np.array([0, -0.1745, 0.1745, 0, 0, 0])
	u = np.zeros_like(t)
	youtA, toutA, xoutA = lsim(linear_dip_with_controlA, u, t, x0)
	youtC, toutC, xoutC = lsim(linear_dip_with_controlC, u, t, x0)

	# Non-linear simulation
	t_span = (t[0], t[-1])
	outB = solve_ivp(rhs, t_span, x0, t_eval=t,
					 args=(K_hw.reshape(1,-1),m1,m2,l1,l2,r,g,True))
	toutB, xoutB = outB.t, outB.y.T
	outD = solve_ivp(rhs, t_span, x0, t_eval=t,
					 args=(K_lqr.reshape(1,-1),m1,m2,l1,l2,r,g,True))
	toutD, xoutD = outD.t, outD.y.T

	# Requested control inputs
	uA = np.zeros_like(toutA)
	uB = np.zeros_like(toutB)
	uC = np.zeros_like(toutC)
	uD = np.zeros_like(toutD)
	for i in range(len(xoutA)):
		uA[i] = -np.matmul(K_hw,xoutA[i].reshape(-1,1))[0][0]
	for i in range(len(xoutB)):
		uB[i] = -np.matmul(K_hw,xoutB[i].reshape(-1,1))[0][0]
	for i in range(len(xoutC)):
		uC[i] = -np.matmul(K_lqr,xoutC[i].reshape(-1,1))[0][0]
	for i in range(len(xoutD)):
		uD[i] = -np.matmul(K_lqr,xoutD[i].reshape(-1,1))[0][0]

	# data = np.concatenate((toutC.reshape(-1,1),xoutC,uC.reshape(-1,1)),axis=1)
	# np.savetxt('/Users/alfiyandyhr/Tutorials/DDPG_RL/linear_dip.dat',data)
	# data2 = np.concatenate((toutD.reshape(-1,1),xoutD,uD.reshape(-1,1)),axis=1)
	# np.savetxt('/Users/alfiyandyhr/Tutorials/DDPG_RL/nonlinear_dip.dat',data2)

	# xoutA_dot = np.zeros_like(xoutA)
	# for i in range(len(xoutA_dot)):
	# 	dx = np.matmul(A,xoutA[i,:].reshape(-1,1)) + B*uA[i]
	# 	xoutA_dot[i] = dx.reshape(-1)

	# training_data = np.concatenate((t.reshape(-1,1), xoutA, xoutA_dot[:,3:]),axis=1)

	# training_data = pd.DataFrame(training_data,
	# 				columns=['time','theta_w','theta_1','theta_2','dtheta_w','dtheta_1','dtheta_2','ddtheta_w_dot','ddtheta_1_dot','ddtheta_2_dot'])
	# training_data.to_csv('my_sindy_training_data.csv')

	# Plot
	fig, axs = plt.subplots(nrows=5,ncols=1)
	axs[0].plot(toutA,uA,toutB,uB,toutC,uC,toutD,uD)
	axs[0].set_ylim([-5000, 2000])
	axs[0].set_ylabel('u - [rad/s2]')
	axs[0].grid()
	axs[1].plot(toutA,xoutA[:,3]*9.5493,toutB,xoutB[:,3]*9.5493,toutC,xoutC[:,3]*9.5493,toutD,xoutD[:,3]*9.5493)
	axs[1].set_ylabel('Wheel speed - [RPM]')
	axs[1].grid()
	axs[2].plot(toutA,xoutA[:,0]*180/np.pi,toutB,xoutB[:,0]*180/np.pi,toutC,xoutC[:,0]*180/np.pi,toutD,xoutD[:,0]*180/np.pi)
	axs[2].set_ylabel('Theta_w - [deg]')
	axs[2].grid()
	axs[3].plot(toutA,xoutA[:,1]*180/np.pi,toutB,xoutB[:,1]*180/np.pi,toutC,xoutC[:,1]*180/np.pi,toutD,xoutD[:,1]*180/np.pi)
	axs[3].set_ylabel('Theta_1 - [deg]')
	axs[3].grid()
	axs[4].plot(toutA,xoutA[:,2]*180/np.pi,toutB,xoutB[:,2]*180/np.pi,toutC,xoutC[:,2]*180/np.pi,toutD,xoutD[:,2]*180/np.pi)
	axs[4].set_ylabel('Theta_2 - [deg]')
	axs[4].set_xlabel('Time - [s]')
	axs[4].grid()
	fig.legend(['HW - Linear','HW - Nonlinear','LQR - Linear', 'LQR - Nonlinear'], loc='upper center', ncol=4, bbox_to_anchor=(0.5,0.94))
	fig.suptitle('Simulations of controllers with different model fidelities', size=20)
	# plt.tight_layout()
	plt.show()
