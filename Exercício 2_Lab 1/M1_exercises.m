%% UAVs Module 1: Modeling of UAVs

clear all;
initPlots;

%% Exercise 1.2

% parameters
beta = 0.1; 
m = 5;
g = 9.81;

% controller parameters:
kp = 20;
kv = 17;
kpi = 0;

% noise parameters:
mu_np = 0;
std_np = 0.2;
mu_nv = 0;
std_nv = 0.5;

% disturbance parameters:
mu_dT =2;
std_dT = 1;

% simulation
do_noise = 0;
do_dist = 0;
do_open_loop = 0;
Dt = 0.01; 
t = 0:Dt:40;
N = length(t);
x_ref = zeros(2,N); % x = [p_ref;v_ref]
x_ref(1,:) = (mod(t,20)>=10)+0.5;
x = zeros(2,N); % x = [p;v]
u = zeros(1,N); % u = T
y = zeros(2,N); % y = p
iep = zeros(1,N);
for k = 1:N

    % get ref:
    p_ref = x_ref(1,k);
    v_ref = x_ref(2,k);

    % define state noise:
    n_p = mu_np + std_np*randn(1);
    n_v = mu_nv + std_nv*randn(1);

    % define disturbance:
    d_T = mu_dT + std_dT*randn(1);

    % get state and add noise:
    p = x(1,k)+n_p*do_noise;
    v = x(2,k)+n_v*do_noise;

    if do_open_loop
        % input definition for open loop: step
	    u(:,k) = k*Dt>=5;
        T = u(:,k) + m*g;
    else
        % input definition for PID
        ep = p-p_ref;
        ev = v-v_ref;
        u(:,k) = -kp*ep - kpi*iep(:,k) - kv*ev; % closed loop: PID
        T = u(:,k) + m*g - d_T*do_dist;
    end

    % simulate system dynamics:
    dp = v;
    dv = -g - beta/m*v*abs(v) + 1/m*T;
    dx = [dp;dv];

    if k<N
	    x(:,k+1) = x(:,k) + Dt*dx;     % system 
        iep(:,k+1) = iep(:,k) + Dt*ep; % integrator
    end
end

figure(9021);
plot(t,u);
xlabel('$$t [s]$$');
ylabel('$$u(t)$$');
grid on;

figure(9022);
plot(t,x_ref(1,:),'--',t,x(1,:),'-');
xlabel('$$t [s]$$');
ylabel('$$p_{ref}(t),p(t)$$');
grid on;
legend('$$p_{ref}(t)$$','$$p(t)$','Location','northwest');

figure(9023);
plot(t,x_ref(2,:),'-',t,x(2,:),'--');
xlabel('$$t [s]$$');
ylabel('$$v_{ref}(t),v(t)$$');
grid on;
legend('$$v_{ref}(t)$','$$v(t)$$','Location','northwest');

