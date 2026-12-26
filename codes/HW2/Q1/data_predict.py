import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from scipy.interpolate import splrep, splev
from dip_dynamics import rhs

do_save = False
do_plot = True

# Training data
data = pd.read_excel('HW2_SINDy_training_data_original.xlsx')
t_train = data.time.to_numpy()
dt_train = t_train[1] - t_train[0]
x1 = data.theta_w.to_numpy()			# wheel angle
x2 = data.theta_1.to_numpy()			# pendulum 1 angle
x3 = data.theta_2.to_numpy()			# pendulum 2 angle
x4 = data.dtheta_w.to_numpy()			# wheel angular velocity
x5 = data.dtheta_1.to_numpy()			# pendulum 1 angular velocity
x6 = data.dtheta_2.to_numpy()			# pendulum 2 angular velocity
x1_dot = data.dtheta_w.to_numpy()		# wheel angular velocity
x2_dot = data.dtheta_1.to_numpy()		# pendulum 1 angular velocity
x3_dot = data.dtheta_2.to_numpy()		# pendulum 2 angular velocity
x4_dot = data.ddtheta_w_dot.to_numpy()	# wheel angular acceleration (control input)
x5_dot = data.ddtheta_1_dot.to_numpy()	# pendulum 1 angular acceleration
x6_dot = data.ddtheta_2_dot.to_numpy()	# pendulum 2 angular acceleration

# Non-linear double-inverted pendulum dynamics
m1 = 0.9
m2 = 0.1
l1 = 0.063
l2 = 0.195
r = 0.0335
g = 9.80665
K = np.array([[66, -5433, 18157, 102, 412, 2842]])
for i in range(len(t_train)):
	x = np.array([x1[i], x2[i], x3[i], x4[i], x5[i], x6[i]])
	x_dot = rhs(0, x, K, m1, m2, l1, l2, r, g, nonlinear=True)
	x4_dot[i] = x_dot[3]
	x5_dot[i] = x_dot[4]
	x6_dot[i] = x_dot[5]

if do_save:
	data = np.concatenate((t_train.reshape(-1,1),
						   x1.reshape(-1,1),
						   x2.reshape(-1,1),
						   x3.reshape(-1,1),
						   x4.reshape(-1,1),
						   x5.reshape(-1,1),
						   x6.reshape(-1,1),
						   x4_dot.reshape(-1,1),
						   x5_dot.reshape(-1,1),
						   x6_dot.reshape(-1,1)),
						   axis=1)

	data_df = pd.DataFrame(data,
						   columns=['time','theta_w','theta_1','theta_2','dtheta_w','dtheta_1','dtheta_2','ddtheta_w_dot','ddtheta_1_dot','ddtheta_2_dot'])
	data_df.to_csv('HW2_SINDy_training_data_predicted.csv')
	data_df.to_csv('/Users/alfiyandyhr/OneDrive - HKUST Connect/MECH6910T-HW2/HW2_SINDy_training_data_predicted.csv')

if do_plot:
	fig, axs = plt.subplots(nrows=3,ncols=3)
	axs[0,0].plot(t_train, x1)
	axs[0,0].set_xlabel('Time - [s]')
	axs[0,0].set_ylabel('Theta_w - rad')
	axs[1,0].plot(t_train, x2)
	axs[1,0].set_xlabel('Time - [s]')
	axs[1,0].set_ylabel('Theta_1 - rad')
	axs[2,0].plot(t_train, x3)
	axs[2,0].set_xlabel('Time - [s]')
	axs[2,0].set_ylabel('Theta_2 - rad')
	axs[0,1].plot(t_train, x4)
	axs[0,1].set_xlabel('Time - [s]')
	axs[0,1].set_ylabel('Theta_w_dot - rad/s')
	axs[1,1].plot(t_train, x5)
	axs[1,1].set_xlabel('Time - [s]')
	axs[1,1].set_ylabel('Theta_1_dot - rad/s')
	axs[2,1].plot(t_train, x6)
	axs[2,1].set_xlabel('Time - [s]')
	axs[2,1].set_ylabel('Theta_2_dot - rad/s')
	axs[0,2].plot(t_train, x4_dot)
	axs[0,2].set_xlabel('Time - [s]')
	axs[0,2].set_ylabel('Theta_w_ddot - rad/s2')
	axs[1,2].plot(t_train, x5_dot)
	axs[1,2].set_xlabel('Time - [s]')
	axs[1,2].set_ylabel('Theta_1_ddot - rad/s2')
	axs[2,2].plot(t_train, x6_dot)
	axs[2,2].set_xlabel('Time - [s]')
	axs[2,2].set_ylabel('Theta_2_ddot - rad/s2')
	plt.show()

