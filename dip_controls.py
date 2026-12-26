# Written by Alfiyandy Hariansyah (HKUST) - November 2024
from control.matlab import ss, lsim, lqr
from scipy.integrate import solve_ivp
from stable_baselines3 import DDPG
import matplotlib.pyplot as plt
import numpy as np
import torch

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

def rhs(t, x, m1, m2, l1, l2, r, g, agent):
	# Agent is pytorch sequential model
	A, B, _, _ = linear_double_inverted_pendulum(m1,m2,l1,l2,r,g)
	# RHS calculation (calc x_dot)
	observation = torch.from_numpy(x).float()
	u = agent(observation).cpu().data.numpy()[0] * 5000.0
	x_dot = np.matmul(A,x.reshape(-1,1)) + B*u
	return x_dot.reshape(-1)

if __name__ == '__main__':

	# ------------------ System Dynamics ------------------ #

	# Linear double-inverted pendulum dynamics
	m1 = 0.9
	m2 = 0.1
	l1 = 0.063
	l2 = 0.195
	r = 0.0335
	g = 9.80665
	A, B, C, D = linear_double_inverted_pendulum(m1,m2,l1,l2,r,g)
	linear_dip = ss(A, B, C, D)

	# ------------------ Traditional Control ------------------ #

	# LQR-based control design
	Q = np.eye(6)
	Q[0,0] = 0.1
	Q[1,1] = 1000
	Q[2,2] = 1000
	Q[3,3] = 0
	Q[4,4] = 0
	Q[5,5] = 0
	R = 0.00003

	# Full-state feedback control u=-K*x
	K_hw = np.array([[66, -5433, 18157, 102, 412, 2842]]) # values from HW
	K_lqr, _, _ = lqr(A, B, Q, R) # our controller

	linear_dip_with_controlA = ss(A-B*K_hw, B, C, D)
	linear_dip_with_controlB = ss(A-B*K_lqr, B, C, D)

	# Simulation
	t = np.arange(0,6,0.01)
	x0 = np.array([0, -0.1745, 0.1745, 0, 0, 0])
	u = np.zeros_like(t)
	youtA, toutA, xoutA = lsim(linear_dip_with_controlA, u, t, x0)
	youtB, toutB, xoutB = lsim(linear_dip_with_controlB, u, t, x0)

	# ------------------ Data-Driven Control ------------------ #

	# Deep reinforcement learning (DDPG agent)
	agent = DDPG.load("Q4/trained_model/ddpg_dip.model", device="cpu")
	agent2 = DDPG.load("Q4/trained_model2/ddpg_dip.model", device="cpu")

	# Try using pytorch model to see if it works
	agent = agent.actor.mu
	agent2 = agent2.actor.mu

	t_span = (t[0], t[-1])
	outC = solve_ivp(rhs, t_span, x0, t_eval=t,
					 args=(m1,m2,l1,l2,r,g, agent))
	outD = solve_ivp(rhs, t_span, x0, t_eval=t,
					 args=(m1,m2,l1,l2,r,g, agent2))
	toutC, xoutC = outC.t, outC.y.T
	toutD, xoutD = outD.t, outD.y.T

	# Requested control input trajectory
	uA = np.zeros_like(toutA)
	uB = np.zeros_like(toutB)
	uC = np.zeros_like(toutC)
	uD = np.zeros_like(toutD)
	for i in range(len(xoutA)):
		uA[i] = -np.matmul(K_hw,xoutA[i].reshape(-1,1))[0][0]
	for i in range(len(xoutB)):
		uB[i] = -np.matmul(K_lqr,xoutB[i].reshape(-1,1))[0][0]
	for i in range(len(xoutC)):
		x = torch.from_numpy(xoutC[i]).float()
		uC[i] = agent(x).cpu().data.numpy()[0] * 5000.0
	for i in range(len(xoutD)):
		x = torch.from_numpy(xoutD[i]).float()
		uD[i] = agent2(x).cpu().data.numpy()[0] * 5000.0

	# ------------------ Visualization ------------------ #

	# Plot
	fig, axs = plt.subplots(nrows=5,ncols=1,sharex=True)
	axs[0].plot(toutA,uA,toutB,uB,toutC,uC,toutD,uD)
	axs[0].set_ylabel('u - [rad/s2]')
	# axs[0].set_xlabel('Time - [s]')
	axs[0].grid()
	axs[1].plot(toutA,xoutA[:,3]*9.5493,toutB,xoutB[:,3]*9.5493,toutC,xoutC[:,3]*9.5493,toutD,xoutD[:,3]*9.5493)
	axs[1].set_ylabel('Wheel speed - [RPM]')
	# axs[1].set_xlabel('Time - [s]')
	axs[1].grid()
	axs[2].plot(toutA,youtA[:,0]*180/np.pi,toutB,youtB[:,0]*180/np.pi,toutC,xoutC[:,0]*180/np.pi,toutD,xoutD[:,0]*180/np.pi)
	axs[2].set_ylabel('Theta_w - [deg]')
	# axs[2].set_xlabel('Time - [s]')
	axs[2].grid()
	axs[3].plot(toutA,youtA[:,1]*180/np.pi,toutB,youtB[:,1]*180/np.pi,toutC,xoutC[:,1]*180/np.pi,toutD,xoutD[:,1]*180/np.pi)
	axs[3].set_ylabel('Theta_1 - [deg]')
	# axs[3].set_xlabel('Time - [s]')
	axs[3].grid()
	axs[4].plot(toutA,youtA[:,2]*180/np.pi,toutB,youtB[:,2]*180/np.pi,toutC,xoutC[:,2]*180/np.pi,toutD,xoutD[:,2]*180/np.pi)
	axs[4].set_ylabel('Theta_2 - [deg]')
	axs[4].set_xlabel('Time - [s]')
	axs[4].grid()
	fig.legend(['HW','LQR','DDPG','DDPG2'], loc='upper center', ncol=4, bbox_to_anchor=(0.5,0.94))
	fig.suptitle('Doubled inverted pendulum controls', size=20)
	# plt.tight_layout()
	plt.show()
