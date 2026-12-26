from stable_baselines3 import DDPG
import numpy as np
import torch
import torch.nn.functional as F

save_weight_bias = False
save_weight_bias_as_header_c = False
save_model_serial_jit = False
do_test = False

agent = DDPG.load(f"trained_model/ddpg_dip.model")
agent2 = DDPG.load(f"trained_model2/ddpg_dip.model")

# Pretrained PyTorch model
model = agent.actor.mu
model2 = agent2.actor.mu

print(agent.critic.qf0)

if save_weight_bias:
	layer1_weight1 = model[0].weight.data.numpy()
	layer1_bias1 = model[0].bias.detach().numpy()
	layer2_weight1 = model[2].weight.data.numpy()
	layer2_bias1 = model[2].bias.detach().numpy()
	layer3_weight1 = model[4].weight.data.numpy()
	layer3_bias1 = model[4].bias.detach().numpy()

	layer1_weight2 = model2[0].weight.data.numpy()
	layer1_bias2 = model2[0].bias.detach().numpy()
	layer2_weight2 = model2[2].weight.data.numpy()
	layer2_bias2 = model2[2].bias.detach().numpy()
	layer3_weight2 = model2[4].weight.data.numpy()
	layer3_bias2 = model2[4].bias.detach().numpy()

	np.savetxt('weight_bias_data/trained_model1/layer1_weight.dat',layer1_weight1)
	np.savetxt('weight_bias_data/trained_model1/layer1_bias.dat',layer1_bias1)
	np.savetxt('weight_bias_data/trained_model1/layer2_weight.dat',layer2_weight1)
	np.savetxt('weight_bias_data/trained_model1/layer2_bias.dat',layer2_bias1)
	np.savetxt('weight_bias_data/trained_model1/layer3_weight.dat',layer3_weight1)
	np.savetxt('weight_bias_data/trained_model1/layer3_bias.dat',layer3_bias1)

	np.savetxt('weight_bias_data/trained_model2/layer1_weight.dat',layer1_weight2)
	np.savetxt('weight_bias_data/trained_model2/layer1_bias.dat',layer1_bias2)
	np.savetxt('weight_bias_data/trained_model2/layer2_weight.dat',layer2_weight2)
	np.savetxt('weight_bias_data/trained_model2/layer2_bias.dat',layer2_bias2)
	np.savetxt('weight_bias_data/trained_model2/layer3_weight.dat',layer3_weight2)
	np.savetxt('weight_bias_data/trained_model2/layer3_bias.dat',layer3_bias2)

if do_test:
	# np.random.seed(32)
	# x0 = np.random.random(6)
	# x0 = np.array([0.37909853, 0.56709817, 0.59559251, 0.4498589, 0.4570198, 0.311651])
	x0 = np.array([0.85888927, 0.56709817, 0.59559251, 0.9556566, 0.4570198, 0.311651])
	print(x0)
	layer1_weight1 = np.genfromtxt('weight_bias_data/trained_model1/layer1_weight.dat')
	layer1_bias1 = np.genfromtxt('weight_bias_data/trained_model1/layer1_bias.dat')
	layer2_weight1 = np.genfromtxt('weight_bias_data/trained_model1/layer2_weight.dat')
	layer2_bias1 = np.genfromtxt('weight_bias_data/trained_model1/layer2_bias.dat')
	layer3_weight1 = np.genfromtxt('weight_bias_data/trained_model1/layer3_weight.dat')
	layer3_bias1 = np.genfromtxt('weight_bias_data/trained_model1/layer3_bias.dat')

	layer1_weight2 = np.genfromtxt('weight_bias_data/trained_model2/layer1_weight.dat')
	layer1_bias2 = np.genfromtxt('weight_bias_data/trained_model2/layer1_bias.dat')
	layer2_weight2 = np.genfromtxt('weight_bias_data/trained_model2/layer2_weight.dat')
	layer2_bias2 = np.genfromtxt('weight_bias_data/trained_model2/layer2_bias.dat')
	layer3_weight2 = np.genfromtxt('weight_bias_data/trained_model2/layer3_weight.dat')
	layer3_bias2 = np.genfromtxt('weight_bias_data/trained_model2/layer3_bias.dat')

	# Calculate manually
	out1 = np.matmul(x0.reshape(1,-1),layer1_weight1.T) + layer1_bias1.reshape(1,-1)
	out1 = np.maximum(0.0,out1)
	out1 = np.matmul(out1,layer2_weight1.T) + layer2_bias1.reshape(1,-1)
	out1 = np.maximum(0.0,out1)
	out1 = np.matmul(out1,layer3_weight1.reshape(-1,1))[0][0] + layer3_bias1
	out1 = np.tanh(out1)

	out2 = np.matmul(x0.reshape(1,-1),layer1_weight2.T) + layer1_bias2.reshape(1,-1)
	out2 = np.maximum(0.0,out2)
	out2 = np.matmul(out2,layer2_weight2.T) + layer2_bias2.reshape(1,-1)
	out2 = np.maximum(0.0,out2)
	out2 = np.matmul(out2,layer3_weight2.reshape(-1,1))[0][0] + layer3_bias2
	out2 = np.tanh(out2)

	# PyTorch model
	model1_out = model(torch.from_numpy(x0).float()).detach().numpy()
	model2_out = model2(torch.from_numpy(x0).float()).detach().numpy()

	print(f'Model 1: manual= {out1*5000.0}; pytorch= {model1_out[0]*5000.0}')
	print(f'Model 2: manual= {out2*5000.0}; pytorch= {model2_out[0]*5000.0}')

if save_weight_bias_as_header_c:
	layer1_weight1 = model[0].weight.data.numpy()
	layer1_bias1 = model[0].bias.detach().numpy()
	layer2_weight1 = model[2].weight.data.numpy()
	layer2_bias1 = model[2].bias.detach().numpy()
	layer3_weight1 = model[4].weight.data.numpy()
	layer3_bias1 = model[4].bias.detach().numpy()

	layer1_weight2 = model2[0].weight.data.numpy()
	layer1_bias2 = model2[0].bias.detach().numpy()
	layer2_weight2 = model2[2].weight.data.numpy()
	layer2_bias2 = model2[2].bias.detach().numpy()
	layer3_weight2 = model2[4].weight.data.numpy()
	layer3_bias2 = model2[4].bias.detach().numpy()

	def create_header_str(data,i_range,j_range):
		if j_range > 1:
			data_str = '{'
			for i in range(i_range):
				data_str += '{'
				for j in range(j_range):
					data_str += f'{np.round(data[i,j],decimals=1)}'
					if j < j_range-1:
						data_str += ', '
					else:
						if i < i_range-1:
							data_str += '}, '
						else:
							data_str += '}};'
		else:
			data_str = '{'
			for i in range(i_range):
				data_str += f'{data[i]}'
				if i < i_range-1:
					data_str += ', '
				else:
					data_str += '};'
		return data_str

	layer1_weight1 = np.round(layer1_weight1,decimals=1)
	layer2_weight1 = np.round(layer2_weight1,decimals=1)
	layer3_weight1 = np.round(layer3_weight1,decimals=1)
	layer1_bias1 = np.round(layer1_bias1,decimals=1)
	layer2_bias1 = np.round(layer2_bias1,decimals=1)
	layer3_bias1 = np.round(layer3_bias1,decimals=1)
	
	layer1_weight2 = np.round(layer1_weight2,decimals=1)
	layer2_weight2 = np.round(layer2_weight2,decimals=1)
	layer3_weight2 = np.round(layer3_weight2,decimals=1)
	layer1_bias2 = np.round(layer1_bias2,decimals=1)
	layer2_bias2 = np.round(layer2_bias2,decimals=1)
	layer3_bias2 = np.round(layer3_bias2,decimals=1)

	layer1_weight1_str = create_header_str(layer1_weight1,400,6)
	layer2_weight1_str = create_header_str(layer2_weight1,300,400)
	layer3_weight1_str = create_header_str(layer3_weight1.reshape(-1),300,1)
	layer1_bias1_str = create_header_str(layer1_bias1.reshape(-1),400,1)
	layer2_bias1_str = create_header_str(layer2_bias1.reshape(-1),300,1)
	layer3_bias1_str = str(layer3_bias1.reshape(-1)[0]) + ';'

	layer1_weight2_str = create_header_str(layer1_weight2,400,6)
	layer2_weight2_str = create_header_str(layer2_weight2,300,400)
	layer3_weight2_str = create_header_str(layer3_weight2.reshape(-1),300,1)
	layer1_bias2_str = create_header_str(layer1_bias2.reshape(-1),400,1)
	layer2_bias2_str = create_header_str(layer2_bias2.reshape(-1),300,1)
	layer3_bias2_str = str(layer3_bias2.reshape(-1)[0]) + ';'

	with open('ddpg_controls/weight_bias_data_small.h', 'w') as f:
		f.write(f'static float layer1_weight[400][6] = {layer1_weight1_str}\n')
		f.write(f'static float layer2_weight[300][400] = {layer2_weight1_str}\n')
		f.write(f'static float layer3_weight[300] = {layer3_weight1_str}\n')
		f.write(f'static float layer1_bias[400] = {layer1_bias1_str}\n')
		f.write(f'static float layer2_bias[400] = {layer2_bias1_str}\n')
		f.write(f'static float layer3_bias = {layer3_bias1_str}\n')
	with open('ddpg_controls/weight_bias_data_small2.h', 'w') as f:
		f.write(f'static float layer1_weight[400][6] = {layer1_weight2_str}\n')
		f.write(f'static float layer2_weight[300][400] = {layer2_weight2_str}\n')
		f.write(f'static float layer3_weight[300] = {layer3_weight2_str}\n')
		f.write(f'static float layer1_bias[400] = {layer1_bias2_str}\n')
		f.write(f'static float layer2_bias[400] = {layer2_bias2_str}\n')
		f.write(f'static float layer3_bias = {layer3_bias2_str}\n')

if save_model_serial_jit:
	# TorchScript model
	model_scripted = torch.jit.script(model)
	model2_scripted = torch.jit.script(model2)

	dummy_input = torch.rand(6)

	# Sanity check
	with torch.no_grad():
		unscripted_output = model(dummy_input)
		scripted_output = model_scripted(dummy_input)
		unscripted_output2 = model2(dummy_input)
		scripted_output2 = model2_scripted(dummy_input)

	print(f'Python model: {unscripted_output}')
	print(f'TorchScript model: {scripted_output}')
	print(f'Python model2: {unscripted_output2}')
	print(f'TorchScript model2: {scripted_output2}')

	# Save scripted model
	model_scripted.save('scripted_models/ddpg.model')
	model2_scripted.save('scripted_models/ddpg2.model')