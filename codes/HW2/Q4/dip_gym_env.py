# Written by Alfiyandy Hariansyah (HKUST) - November 2024
from os import path
from typing import Optional
import numpy as np
import gymnasium as gym
from gymnasium import spaces
from gymnasium.envs.registration import register

DEFAULT_X_HIGH = [0, 0.2, 0.2, 0, 0, 0]

class DoubleInvertedPendulumEnv(gym.Env):
	"""
	# Observation space/states
		Six state variables:
			| Num | Observation | Min   | Max  |
			|-----|-------------|-------|------|
			| 0   | theta_w     | -10   | 10  |
			| 1   | theta_1     | -pi/2 | pi/2 |
			| 2   | theta_2     | -pi/2 | pi/2 |
			| 3   | theta_w_dot | -628  | 628  |
			| 4   | theta_1_dot | -10   | 10   |
			| 5   | theta_2_dot | -10   | 10   |

	# Action space/control input
		One control variable: (u = theta_w_ddot)
			| Num | Action       | Min    | Max  |
			|-----|--------------|--------|------|
			| 0   | theta_w_ddot | -5000  | 5000 |

	# Rewards
		to be designed

	# Arguments
		m1 	: pendulum mass 1 			- def: 0.9 kg
		m2 	: pendulum mass 2 			- def: 0.1 kg
		l1 	: pendulum half length 1	- def: 0.063 m
		l2 	: pendulum half length 2	- def: 0.195 m
		r 	: wheel's radius			- def: 0.0335 m
		g 	: gravitational accel.		- def: 9.80665 m/s**2
		dt 	: discrete time 			- def: 0.01 s
	"""
	def __init__(self,
				 render_mode: Optional[str] = None,
				 m1=0.9,
				 m2=0.1,
				 l1=0.063,
				 l2=0.195,
				 r=0.0335,
				 g=9.80665,
				 dt=0.01,
				 t_start=0,
				 t_end=10,
				 is_linear=True):

		# Initialization
		self.m1 = m1
		self.m2 = m2
		self.l1 = l1
		self.l2 = l2
		self.r  = r
		self.g  = g
		self.dt = dt

		# Whether to use linear models
		self.is_linear = is_linear
		if is_linear:
			A, B = self._linear_dynamics()
			self.A = A
			self.B = B
		else:
			# will be calculated when calling step()
			pass

		# Clock
		self.t_start = t_start
		self.t_end = t_end
		self.t  = t_start

		# Boundaries
		self.max_theta_w =  np.inf
		self.max_theta_1 =  np.pi/2
		self.max_theta_2 =  np.pi/2
		self.max_theta_w_dot =  np.inf
		self.max_theta_1_dot =  np.inf
		self.max_theta_2_dot =  np.inf
		self.max_u =  5000
		self.min_u = -5000

		self.render_mode = render_mode

		high = np.array([self.max_theta_w, self.max_theta_1, self.max_theta_2,
						 self.max_theta_w_dot, self.max_theta_1_dot, self.max_theta_2_dot],
						 dtype=np.float64)

		self.action_space = spaces.Box(
				low=-1.0, high=1.0, shape=(1,), dtype=np.float32
			)
		self.observation_space = spaces.Box(
				low=-high, high=high, dtype=np.float64
			)

	def step(self, action):
		x = self.state # [x0, x1, x2, x3, x4, x5]

		# Rescaling
		u = action * self.max_u

		self.last_u = u # for rendering

		if self.is_linear:
			new_x = x.reshape(-1,1) + (np.matmul(self.A,x.reshape(-1,1)) + self.B*u) * self.dt

		else:
			A1, A2, B = self._non_linear_dynamics(x)
			new_x = x.reshape(-1,1) + (np.matmul(A1,x.reshape(-1,1)) + A2 + B*u) * self.dt

		# Flattening the state
		self.state = new_x.reshape(-1)

		if self.render_mode == 'human':
			pass

		# Truncated if t reaches t_end
		self.t += self.dt
		if self.t >= self.t_end-self.dt:
			truncated = True
		else:
			truncated = False

		# Terminated if |theta_1| or |theta_2| > pi/4 rad = 45 deg
		if np.abs(new_x[1])>np.pi/4 or np.abs(new_x[2])>np.pi/4:
			terminated = True
		else:
			terminated = False

		reward = self._get_reward(self.state, u, terminated)

		return self._get_obs(), reward, terminated, truncated, {'t':np.round(self.t,2)}

	def reset(self, x0: Optional[list] = None, seed: Optional[int] = None):
		super().reset(seed=seed)

		# Setting the clock back to zero - IMPORTANT (easy to skip)
		self.t = self.t_start

		if x0 is None:
			high = np.array(DEFAULT_X_HIGH)
			low = -high # enforcing symmetric limits
			self.state = self.np_random.uniform(low=low, high=high)
		else:
			# Use user-defined initial states
			self.state = np.array(x0)
		self.last_u = None
		if self.render_mode == 'human':
			pass

		return self._get_obs(), {'t':np.round(self.t,2)}

	def _get_obs(self):
		return self.state

	def _get_reward(self, state, effort, terminated):
		# Calculate reward
		x = state
		alive_bonus = 1.0 * int(not terminated)
		distance_penalty = - 0.01*x[0]**2
		error_penalty = - (x[1]**2 + x[2]**2)
		angle_rate_penalty = - (1e-3*x[4]**2 + 5e-3*x[5]**2)
		effort_penalty = -0.01*effort**2
		reward = alive_bonus + distance_penalty + error_penalty + angle_rate_penalty + effort_penalty
		return reward

	def _non_linear_dynamics(self, x):
		m1 = self.m1
		m2 = self.m2
		l1 = self.l1
		l2 = self.l2
		r  = self.r
		g  = self.g
		dt = self.dt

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

		return A1, A2, B

	def _linear_dynamics(self):
		m1 = self.m1
		m2 = self.m2
		l1 = self.l1
		l2 = self.l2
		r  = self.r
		g  = self.g
		dt = self.dt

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

		return A, B

	def render(self):
		# to be implemented
		pass

	def close(self):
		if self.screen is not None:
			import pygame

			pygame.display.quit()
			pygame.quit()
			self.isopen = False

if __name__ == '__main__':
	register(
			id='gymnasium_env/DoubleInvertedPendulum-v0',
			entry_point=DoubleInvertedPendulumEnv
		)	

	gym.pprint_registry()


