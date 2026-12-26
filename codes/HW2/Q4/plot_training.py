import numpy as np
import matplotlib.pyplot as plt

do_plot = True

def find_values(value_np, iter_every, lines, len_max):
	for i in range(len_max):
		value_str = lines[iter_every+i*15].strip()
		stopped = False
		j = -1
		while not stopped:
			try:
				eval(value_str[j])
				stopped = True
			except SyntaxError:
				j -= 1
		value_np[i] = eval(value_str[23:j+1])
	return value_np

# Model 1 values
with open('trained_model/log.txt', 'r') as file:
	lines1 = file.readlines()
episode_np1 = np.zeros(213)
mean_reward_np1 = np.zeros(213)
actor_loss_np1 = np.zeros(213)
critic_loss_np1 = np.zeros(213)

episode_np1 = find_values(episode_np1, 5, lines1, 213)
mean_reward_np1 = find_values(mean_reward_np1, 3, lines1, 213)
actor_loss_np1 = find_values(actor_loss_np1, 10, lines1, 213)
critic_loss_np1 = find_values(critic_loss_np1, 11, lines1, 213)

# Model 2 values
with open('trained_model2/log.txt', 'r') as file:
	lines2 = file.readlines()
episode_np2 = np.zeros(205)
mean_reward_np2 = np.zeros(205)
actor_loss_np2 = np.zeros(205)
critic_loss_np2 = np.zeros(205)

episode_np2 = find_values(episode_np2, 5, lines2, 205)
mean_reward_np2 = find_values(mean_reward_np2, 3, lines2, 205)
actor_loss_np2 = find_values(actor_loss_np2, 10, lines2, 205)
critic_loss_np2 = find_values(critic_loss_np2, 11, lines2, 205)

if do_plot:
	fig, axs = plt.subplots(nrows=3,ncols=1,sharex=True)
	axs[0].plot(episode_np1,mean_reward_np1,episode_np2,mean_reward_np2)
	axs[0].legend(['Model 1','Model 2'],loc='lower right')
	axs[0].set_ylabel('Mean reward')
	axs[0].grid()
	axs[1].plot(episode_np1,actor_loss_np1,episode_np2,actor_loss_np2)
	axs[1].legend(['Model 1','Model 2'])
	axs[1].set_ylabel('Actor loss')
	axs[1].grid()
	axs[2].plot(episode_np1,critic_loss_np1,episode_np2,critic_loss_np2)
	axs[2].legend(['Model 1','Model 2'])
	axs[2].set_ylabel('Critic loss')
	axs[2].set_xlabel('Episode')
	axs[2].grid()
	plt.tight_layout()
	plt.show()
