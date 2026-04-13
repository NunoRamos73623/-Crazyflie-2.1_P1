%% UAVs Module 2: Motion control

clear all;
initPlots;

%% Exercise 2.5 (or Example 2.4) - LQR for altitude linear drone

beta = 0.5;
m = 5;
ve = 0; % p_e = const
ue = 0; % u = T - mg => ue = 0
A = [0 1;0 -2*beta/m*abs(ve)];
B = [0;1/m];
Q = 10*eye(2);
R = 0.1;

[K,P,poles] = lqr(A,B,Q,R),
lbds = eig(A-B*K),

% Define error-space closed-loop system (just for analysis):
Acl = A-B*K;
Bcl = [1;0]; % position reference
Ccl = [1,0]; % position output
Dcl = 0;
sys_cl = ss(Acl,Bcl,Ccl,Dcl);

figure(340);
step(sys_cl);
grid on;
title('Closed-loop step response (linear error-space)');

% simulate nonlinear system
Dt = 0.01;
t = 0:Dt:20; 
N = length(t);
x = zeros(2,N+1); % zero initial state
u = zeros(1,N); 
pz_ref = zeros(1,N);

% simulation "time" loop
for k = 1:N
    % define reference and errors
    pz_ref(k) = 10~*(k*Dt>=5); % step reference
    e_x = x(:,k)-[pz_ref(k);ve]; % state error

    % define LQR actuation
	e_u = -K*e_x;
    u(k) = e_u + ue;

	% define UAV dynamics
    dot_p = x(2,k);
    dot_v = -beta/m*x(2,k)*abs(x(2,k)) + 1/m*u(k);
    dot_x = [dot_p;dot_v];

    % integrate dynamics
	x(:,k+1) = x(:,k) + Dt*dot_x;
end
x(:,k+1) = [];

% plot results
figure(341);
plot(t,pz_ref,t,x);
grid on;
xlabel('$$t$$ [s]');
legend('$$p_{z_{ref}}(t)$$','$$p_z(t)$$','$$v_z(t)$$');
print2pdf([folder example_name '_CLstep'],printFigs);
title('Closed-loop step response (nonlinear system)');

figure(342);
plot(t,u);
grid on;
xlabel('$$t$$ [s]');
ylabel('$$u(t) = T(t) - mg$$');
print2pdf([folder example_name '_act'],printFigs);
title('Closed-loop actuation (nonlinear system)');