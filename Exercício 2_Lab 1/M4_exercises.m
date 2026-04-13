%% UAVs Module 2: Estimation

clear all;
initPlots;

%% Exercise 2.0 (paper and pencil)

Ts = 0.001;
t = 0:Ts:30;
A = 20;
om = 2*pi/15;
p = A*[cos(om*t);sin(om*t);0*t + 1];
v = A*om*[-sin(om*t);cos(om*t);0*t];
a = A*om^2*[-cos(om*t);-sin(om*t);0*t];
ba = 0.1*ones(3,1);
p_m = p;
v_mp = diff(p_m')'/Ts;
v_mp = [v_mp v_mp(:,end)];

figure(20010);
plot3(p(1,:),p(2,:),p(3,:));
grid on;
xlabel('x [m]');
ylabel('y [m]');
zlabel('z [m]');

%(a)
a_m = a;
v_ma = [cumtrapz(a_m(1,:),t);cumtrapz(a_m(2,:),t);cumtrapz(a_m(3,:),t)]; % numeric integral
v_est = (v_ma + v_mp)/2;

figure(20011);
plot(t,v(1,:),t,v_mp(1,:),t,v_ma(1,:),t,v_est(1,:));
grid on;
xlabel('t [s]');
legend('$$v$$','$$v_{mp}$$','$$v_{ma}$$','$$\hat{v}$$');

%(b)
a_m = a + ba;
v_ma = [cumtrapz(a_m(1,:),t);cumtrapz(a_m(2,:),t);cumtrapz(a_m(3,:),t)]; % numeric integral
ba_est = diff((v_ma - v_mp)')'/Ts;
ba_est = [ba_est ba_est(:,end)];
v_ma2 = [cumtrapz(a_m(1,:)-ba_est(1,:),t);cumtrapz(a_m(2,:)-ba_est(2,:),t);cumtrapz(a_m(3,:)-ba_est(2,:),t)]; % numeric integral
v_est = (v_ma + v_mp)/2;
a_est = diff(v_est')'/Ts;
a_est = [a_est a_est(:,end)];
grid on;
xlabel('t [s]');

figure(20012);
plot(t,v(1,:),t,v_mp(1,:),t,v_ma(1,:),t,v_est(1,:));
grid on;
xlabel('t [s]');
legend('$$v$$','$$v_{mp}$$','$$v_{ma}$$','$$\hat{v}$$');


figure(20013);
plot(t,a(1,:),t,a_m(1,:),t,ba_est(1,:),t,a_est(1,:));
grid on;
xlabel('t [s]');
legend('$$a$$','$$a_{m}$$','$$\hat{b}_a$$','$$\hat{a}$$');


%% Exercise 2.1 (paper and pencil)

Ts = 0.001;
t = 0:Ts:30;
A = 20;
om = 2*pi/15;
p = A*[cos(om*t);sin(om*t);0*t + 1];
v = A*om*[-sin(om*t);cos(om*t);0*t];
a = A*om^2*[-cos(om*t);-sin(om*t);0*t];
ba = 0.1*ones(3,1);
bb = 0.1*ones(3,1);
p_m = p;

figure(20110);
plot3(p(1,:),p(2,:),p(3,:));
grid on;
xlabel('x [m]');
ylabel('y [m]');
zlabel('z [m]');

%(a)
a_m = a;
v_ma = [cumtrapz(a_m(1,:),t);cumtrapz(a_m(2,:),t);cumtrapz(a_m(3,:),t)]; % numeric integral
v_mp = diff(p_m')'/Ts;
v_mp = [v_mp v_mp(:,end)];
v_est = (v_ma + v_mp)/2;

figure(20111);
plot(t,v(1,:),t,v_mp(1,:),t,v_ma(1,:),t,v_est(1,:));
grid on;
xlabel('t [s]');
legend('$$v$$','$$v_{mp}$$','$$v_{ma}$$','$$\hat{v}$$');

%(b)
a_m = a + ba;
v_ma = [cumtrapz(a_m(1,:),t);cumtrapz(a_m(2,:),t);cumtrapz(a_m(3,:),t)]; % numeric integral
ba_est = diff((v_ma - v_mp)')'/Ts;
ba_est = [ba_est ba_est(:,end)];
v_ma2 = [cumtrapz(a_m(1,:)-ba_est(1,:),t);cumtrapz(a_m(2,:)-ba_est(2,:),t);cumtrapz(a_m(3,:)-ba_est(2,:),t)]; % numeric integral
v_est = (v_ma + v_mp)/2;
a_est = diff(v_est')'/Ts;
a_est = [a_est a_est(:,end)];
grid on;
xlabel('t [s]');

figure(20112);
plot(t,v(1,:),t,v_mp(1,:),t,v_ma(1,:),t,v_est(1,:));
grid on;
xlabel('t [s]');
legend('$$v$$','$$v_{mp}$$','$$v_{ma}$$','$$\hat{v}$$');


figure(20113);
plot(t,a(1,:),t,a_m(1,:),t,ba_est(1,:),t,a_est(1,:));
grid on;
xlabel('t [s]');
legend('$$a$$','$$a_{m}$$','$$\hat{b}_a$$','$$\hat{a}$$');


%% Exercise 2.2

% (a)
mu = 2;
sigma = 0.5; % standard deviation
dX = 0.01;
X = -1:dX:5;
N = length(X);
fX = 1/sqrt(2*pi*sigma^2)*exp(-(X-mu).^2/(2*sigma^2));
FX = cumsum(fX*dX);

Nams = 100000;
Xams = sigma*randn(1,Nams) + mu; % change mean and variance
mu_est = mean(Xams),
sigma_est = sqrt(mean((Xams-mu_est).^2)),
dXbins = 0.1;
Xbins = -1:dXbins:5;
NXbins = length(Xbins);
[counts,centers]= hist(Xams,Xbins);

figure(1);
bar(centers,cumsum(counts/Nams)); % CDF
hold on
bar(centers,counts/dXbins/Nams); % PDF
plot(X,FX);
plot(X,fX);
hold off;
grid on;
xlabel('X');
legend('$$F_X$$ hist','$$f_X$$ hist','$$F_X$$','$$f_X$$');

% (b)
mu_z = [1;2];
Sigma_z = diag([0.2,1.5]).^2;
% (c)
ang = pi/4;
rot = [cos(ang),-sin(ang)
       sin(ang), cos(ang)];
Sigma_y = rot*Sigma_z;
dz = 0.1;
nz = 2;
[Z1,Z2] = meshgrid(-2:dz:4,-4:dz:8);
Z = [reshape(Z1,1,[]);reshape(Z2,1,[])];
[Nz1,Nz2] = size(Z1);
fZaux = 1/((2*pi)^(nz/2)*det(Sigma_z)^(1/2))*exp(-1/2*diag((Z-mu_z)'*((Sigma_z)\(Z-mu_z))));
fYaux = 1/((2*pi)^(nz/2)*det(Sigma_y)^(1/2))*exp(-1/2*diag((Z-mu_z)'*((Sigma_y)\(Z-mu_z))));
fZ = reshape(fZaux,Nz1,Nz2);
fY = reshape(fYaux,Nz1,Nz2);
% FX = cumsum(fX*dX);

figure(200221);
subplot(1,2,1);
mesh(Z1,Z2,fZ);
grid on;
xlabel('$$z_1$$');
ylabel('$$z_2$$');
zlabel('$$p(z_1,z_2)$$');
subplot(1,2,2);
mesh(Z1,Z2,fY);
grid on;
xlabel('$$y_1$$');
ylabel('$$y_2$$');
zlabel('$$p(y_1,y_2)$$');

Nams = 1000;
Zams = sqrtm(Sigma_z)*randn(2,Nams) + mu_z; % change mean and variance
Yams = sqrtm(Sigma_y)*randn(2,Nams) + mu_z; % change mean and variance
mu_zest = mean(Zams,2),
mu_yest = mean(Yams,2),
for i = 1:Nams
    Sigma_z_ams(:,:,i) = (Zams(:,i)-mu_zest)*(Zams(:,i)-mu_zest)';
    Sigma_y_ams(:,:,i) = (Yams(:,i)-mu_yest)*(Yams(:,i)-mu_yest)';
end
Sigma_zest = mean(Sigma_z_ams,3);
std_zest = sqrtm(Sigma_zest),
Sigma_yest = mean(Sigma_y_ams,3);
std_yest = sqrtm(Sigma_yest),

figure(200222);
plot(Zams(1,:),Zams(2,:),'.');
hold on;
plot(Yams(1,:),Yams(2,:),'.');
conf = 0.68; % 1-sigma => conf = 0.68; 2-sigma = 0.9545; 3-sigma = 0.9973
error_ellipse(Sigma_zest,mu_zest,'style', '-.','conf',conf);
error_ellipse(Sigma_yest,mu_yest,'style', '-.','conf',conf);
hold off;
grid on;
xlabel('$$z_1$$');
ylabel('$$z_2$$');
axis equal;
legend('samples','1-$$\sigma$$ bound');

%% Exercise 2.4 test kalman filter

% a)

A = [ 0 1 0 0 
      0 0 0 0
      0 0 0 0
      0 0 0 0 ];

B = zeros(4,0);

Q = eye(4);
C1 = [ 10/20 0 0 1
      0     1 1 0 ];
D = zeros(2,0);
nx = 4;

% % b) c)
% rk_ctrb = rank(ctrb(A,Q)),
% rk_obsb = rank(obsv(A,C1)),

% e)

C2 = [ 10/20 0 0 1
       0     1 1 0 
       1     0 0 0 ];

% rk_ctrb = rank(ctrb(A,Q)),
% rk_obsb = rank(obsv(A,C2)),

% f)

Ts = 1/250;
F = expm(A*Ts); % discrete state matrix
G = [1;0;0;0];
H = C2;
ny = size(H,1);
nx = size(H,2);

% kalman gains
Q = Ts^2*10*eye(nx);
R = Ts^2*2*eye(ny);

% initial values
P0 = 2*eye(nx);
x0 = zeros(nx,1);

% simulate system and estimation
Tsim = 30;
t = 0:Ts:Tsim;
Nsim = length(t);
u_th = Ts*0.2*sin(2*pi/4*t);
x = zeros(nx,Nsim);
y = zeros(ny,Nsim);
xe = zeros(nx,Nsim);
Pe = zeros(nx,nx,Nsim);
x(:,1) = x0;
xe(:,1) = x0;
Pe(:,:,1) = P0;
for k = 1:Nsim

    % predict next estimate:
    Gu = G*u_th(:,k);
    [xem,Pem] = kalman_predict(xe(:,k),Pe(:,:,k),F,Gu,Q);
    
    % get measurements (simulated)
    v_noise = sqrtm(R)*randn(ny,1);
    y(:,k) = H*x(:,k) + v_noise;

    % update estimate with measurement info
    [xe(:,k),Pe(:,:,k),K] = kalman_update(xem,Pem,y(:,k),H,R);

    % simulate system dynamics and process noise
    % w_noise = sqrtm(Q)*randn(nx,1); % process noise not added
    xp = F*x(:,k) + Gu; % + w_noise; % process noise not added
    if k < Nsim % update next state until last instant
        x(:,k+1) = xp;
    end
end

% Show results
figure(1);
plot(t,xe(1,:)*180/pi,t,x(1,:)*180/pi);
grid on;
xlabel('t [s]');
ylabel('$$\theta$$ [deg]');
legend('real','est');
title('pitch angle estimates')

figure(2);
sigma_theta = sqrt(permute(Pe(1,1,:),[3,1,2]));
plot(t,sigma_theta*180/pi);
grid on;
xlabel('t [s]');
ylabel('$$\sigma_{\theta}$$ [deg]');
title('pitch angle STD')


