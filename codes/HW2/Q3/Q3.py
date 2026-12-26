import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

print_start_stop = True
plot_all = False
plot_interest = False
save_data_of_interest = False

data = pd.read_csv('experiment_data_alfi.csv').to_numpy().T
data_ch1 = data[1:,0]
data_ch2 = data[1:,1]
data_ch3 = data[1:,2]
data_ch4 = data[1:,3]
time = np.arange(0,1/15*len(data_ch1),1/15)

# Region of interest
t_start = time[426]
t_stop = time[510]
if print_start_stop:
	print(f't_start = {t_start} s')
	print(f'theta_1 = {data_ch1[426]*180/np.pi} deg; {data_ch1[426]} rad')
	print(f'theta_2 = {data_ch3[426]*180/np.pi} deg; {data_ch3[426]} rad')
	print('\n')
	print(f't_stop = {t_stop} s')
	print(f'theta_1 = {data_ch1[510]*180/np.pi} deg; {data_ch1[510]} rad')
	print(f'theta_2 = {data_ch3[510]*180/np.pi} deg; {data_ch3[510]} rad')

# Data of interest
if save_data_of_interest:
	theta_1_exp = data_ch1[426:511]
	theta_2_exp = data_ch3[426:511]
	t_exp = np.arange(0,1/15*len(theta_1_exp),1/15)

	data_exp = np.concatenate((t_exp.reshape(-1,1), theta_1_exp.reshape(-1,1), theta_2_exp.reshape(-1,1)), axis=1)

	data_exp = pd.DataFrame(data_exp, columns=['time','theta_1','theta_2'])
	data_exp.to_csv('experiment_data_trimmed.csv')
	data_exp.to_csv('/Users/alfiyandyhr/OneDrive - HKUST Connect/MECH6910T-HW2/experiment_data_trimmed.csv')

if plot_all:
	plt.plot(time,data_ch1/np.pi*180.0,label='Theta_1 [deg] - experiment')
	plt.plot(time,data_ch3/np.pi*180.0,label='Theta_2 [deg] - experiment')
	plt.xlabel('Time - [s]')
	plt.ylabel('Angle - [deg]')
	plt.grid()
	plt.legend()
	plt.show()

if plot_interest:
	plt.plot(time,data_ch1/np.pi*180.0,label='Theta_1 [deg] - experiment')
	plt.plot(time,data_ch3/np.pi*180.0,label='Theta_2 [deg] - experiment')
	plt.xlabel('Time - [s]')
	plt.ylabel('Angle - [deg]')
	plt.xlim([28.4, 34.0])
	plt.ylim([-30.0, 30.0])
	plt.grid()
	plt.legend()
	plt.show()