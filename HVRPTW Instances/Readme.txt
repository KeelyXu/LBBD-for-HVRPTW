These data files complement the main paper “Fachini, R.F., Armentano, V.A. 2020. Logic-based Benders decomposition for the heterogeneous fixed fleet vehicle routing problem with time windows. Computers & Industrial Engineering, doi: https://doi.org/10.1016/j.cie.2020.106641” with the HFFVRPTW benchmark instances.				
				
There are 216 data files, one for each HFFVRPTW instance. Each data file contains the following information:				
				
n: number of customers				
m: number of types of vehicles				
TW_density: density of time windows				
TW_width: width of time windows				
fr: fixed cost of vehicle type r				
Qr: capacity of vehicle type r				
mr: number of vehicles of type r available at the depot				
qi: demand of node i				
ei: earliest time to start the service within the hard time window of node i				
li: latest to start the service within the hard time window of node i				
Wi: service time at node i				
cij: cost of a direct travel from node i to node j, the same values of cij are assigned to all vehicle types r = 1,2,...,m				
tij: time of a direct travel from node i to node j, the same values of tij are assigned to all vehicle types r = 1,2,...,m				
				
For each instance, the input file takes the following format:				
				
n, m 				
TW_density, TW_width				
				
f1, f2, ..., fm				
Q1, Q2, ..., Qm				
m1, m2, ..., mm				
				
q0	e0	l0	W0	
q1	e1	l1	W1	
q2	e2	l2	W2	
...	...	...	...	
qn	en	ln	Wn	
				
c00	c01	c02	...	c0n
c10	c11	c12	...	c1n
c20	c21	c22	...	c2n
...	...	...	...	...
cn0	cn1	cn2	...	cnn
				
t00	t01	t02	...	t0n
t10	t11	t12	...	t1n
t20	t21	t22	...	t2n
...	...	...	...	...
tn0	tn1	tn2	...	tnn