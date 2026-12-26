import gymnasium as gym
import numpy as np
import matplotlib.pyplot as plt
from stable_baselines3 import DDPG, PPO
from stable_baselines3.common.noise import NormalActionNoise, OrnsteinUhlenbeckActionNoise
from dip_gym_env import DoubleInvertedPendulumEnv

dt = 0.01 # for non-linear model, try to lower the dt
t_end = 6
is_linear = True
use_ddpg_agent = True
do_training = False
do_test = True
plot_trajectory = True
plot_reward = False
parent_folder = 'trained_model2'

env = DoubleInvertedPendulumEnv(dt=dt, t_end=t_end, is_linear=is_linear)

if do_training:
	# The noise objects for DDPG
	n_actions = env.action_space.shape[-1]
	action_noise = NormalActionNoise(mean=np.zeros(n_actions), sigma=0.1 * np.ones(n_actions))

	# DDPG training
	agent = DDPG("MlpPolicy", env, action_noise=action_noise, verbose=1)
	agent.learn(total_timesteps=int(1e6), log_interval=10)
	agent.save("ddpg_dip.model")
	# vec_env = model.get_env()

if do_test:
    
	if use_ddpg_agent:
		agent = DDPG.load(f"{parent_folder}/ddpg_dip.model")

	# Initialization
	# x0 = np.array([0, -0.1745, 0.1745, 0, 0, 0])
	x0 = np.array([0, -0.1, 0.1, 0, 0, 0])
	observation, info = env.reset(x0=x0)

	K = np.array([[58, -6269, 19582, 73, 411, 2892]])

	episode_over = False
	i = 0
	t = np.zeros(int(t_end/dt)) # including t_start and t_end
	x = np.zeros((int(t_end/dt),6))
	u = np.zeros(int(t_end/dt))
	scores = []
	while not episode_over:
		# Calculating action
		if use_ddpg_agent:
			action = agent.predict(observation)[0]
		else:
			action = -np.matmul(K,observation) / env.max_u

		# Journaling
		t[i] = info['t']
		x[i] = observation
		u[i] = action[0] * env.max_u
		i += 1
		# print(i, observation[1], observation[2])
		observation, reward, terminated, truncated, info = env.step(action)
		scores.append(reward)
		episode_over = terminated or truncated
	scores = np.array(scores)
	# Journaling
	t[-1] = info['t']
	x[-1] = observation
	u[-1] = action[0]
	i += 1

if plot_reward:
	print(np.sum(scores))
	plt.plot(t[0:len(scores)],scores,label='reward')
	plt.plot(t[0:len(scores)],x[0:len(scores),0],label='theta_w')
	plt.plot(t[0:len(scores)],x[0:len(scores),1],label='theta_1')
	plt.plot(t[0:len(scores)],x[0:len(scores),2],label='theta_2')
	# plt.plot(t[0:len(scores)],x[0:len(scores),4],label='theta_1_dot')
	# plt.plot(t[0:len(scores)],x[0:len(scores),5],label='theta_2_dot')
	plt.xlabel('Time - [s]')
	plt.legend()
	plt.show()

# Plot
if plot_trajectory:
	fig, axs = plt.subplots(nrows=4,ncols=1)
	axs[0].plot(t,u)
	axs[0].set_ylabel('u - [rad/s2]')
	axs[0].set_xlabel('Time - [s]')
	axs[0].grid()
	axs[1].plot(t[0:-1],x[0:-1,0]*180/np.pi)
	axs[1].set_ylabel('Theta_w - [deg]')
	axs[1].set_xlabel('Time - [s]')
	axs[1].grid()
	axs[2].plot(t[0:-1],x[0:-1,1]*180/np.pi)
	axs[2].set_ylabel('Theta_1 - [deg]')
	axs[2].set_xlabel('Time - [s]')
	axs[2].grid()
	axs[3].plot(t[0:-1],x[0:-1,2]*180/np.pi)
	axs[3].set_ylabel('Theta_2 - [deg]')
	axs[3].set_xlabel('Time - [s]')
	axs[3].grid()
	# plt.tight_layout()
	plt.show()