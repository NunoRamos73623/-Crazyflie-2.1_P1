clear; clc; close all;
set(0, 'DefaultFigureWindowStyle', 'normal');

%% PARÂMETROS DO CRAZYFLIE 2.1
params.t = 20;          % Tempo de simulação (segundos)
params.m  = 0.045;      % Massa em kg (45 gramas)
params.g  = 9.81;       % Aceleração da gravidade (m/s^2)
params.L  = 0.03535;     % Comprimento Ortogonal (l*(raiz(2)/2))
params.CT = 3.72e-8;   % Coeficiente de Thrust
params.CQ = 7.73e-11;   % Coeficiente de Torque
params.ctau = params.CQ/params.CT; %Coeficiente Aerodinâmico


% Matriz de Inércia (Ixx, Iyy, Izz)
params.I  = diag([2.3951e-5, 2.3951e-5, 3.2347e-5]); 

% Matriz de Arrasto Aerodinâmico (Dx, Dy, Dz)
params.D  = diag([1e-4, 1e-4, 2e-4]); 

%% CONDIÇÕES INICIAIS
% x0 = [px,py,pz, vx,vy,vz, phi,theta,psi, wx,wy,wz]'
x0 = zeros(12, 1); % Começa tudo a zero

%% COMANDOS DOS MOTORES (Vetor u)
% Thrust total tem de igualar o peso
T_hover = (params.m * params.g) / 4; 

% +5% de força 
T_test = T_hover * 1.05; 

% Vetor de Controlo
u_test = [T_test; T_test; T_test; T_test];

%% SIMULAÇÃO COM ODE45
tspan = [0, params.t]; % Simular t segundos de voo

% ode45
[t, x] = ode45(@(t,x) modelo_crazyflie(t, x, u_test, params), tspan, x0);

%% GRÁFICOS
figure('Name', 'Simulação Crazyflie', 'Position', [100, 100, 800, 400]);

% Altura (Eixo Z)
subplot(1,2,1);
plot(t, x(:, 3), 'LineWidth', 2);
title('Altura do Drone (Z)');
xlabel('Tempo (s)'); ylabel('Metros'); grid on;

% Velocidade Vertical
subplot(1,2,2);
plot(t, x(:, 6), 'LineWidth', 2, 'Color', 'r');
title('Velocidade Vertical (V_z)');
xlabel('Tempo (s)'); ylabel('m/s'); grid on;

% Matriz modelo linearizado
O_3x3 = [0,0,0;
         0,0,0;
         0,0,0]
O_3x4 = [0,0,0,0;
         0,0,0,0;
         0,0,0,0]
I_3x3 = [1,0,0;
         0,1,0;
         0,0,1]
a_3x3 = [-0.0022,0,0;
         0,-0.0022,0;
         0,0,-0.0044]
b_3x3 = [0,9.81,0;
         -9.81,0,0;
         0,0,0]
A_OP1 = [O_3x3,I_3x3,O_3x3,O_3x3;
         O_3x3,a_3x3,b_3x3,O_3x3;
         O_3x3,O_3x3,O_3x3,I_3x3;
         O_3x3,O_3x3,O_3x3,O_3x3]
R_3x3 = [1,0,2.265e-4;
         0,1,0;
         -2.265e-4,0,1]
e_3x3 = [0,-2.265e-4,0;
         0,0,1;
         0,-1,0]
f_3x3 = [0,9.81,0;
         -9.81,0,0;
         0,-0.0022,0]
T_3x3 = [1,0,2.265e-4;
         0,1,0;
         0,0,1]
A_OP2 = [O_3x3,R_3x3,e_3x3,O_3x3;
         O_3x3,a_3x3,f_3x3,O_3x3;
         O_3x3,O_3x3,O_3x3,T_3x3;
         O_3x3,O_3x3,O_3x3,O_3x3]
C_3x4 = [0,0,0,0;
         0,0,0,0;
         1/params.m,0,0,0]

D_3x4 = [0,2.3951e-5,0,0;
         0,0,2.3951e-5,0;
         0,0,0,3.2347e-5]

B_OP = [O_3x4;
        C_3x4;
        O_3x4;
        D_3x4]

% Para o modo Hover
eigen_hover = eig(A_OP1);

% Para o modo Horizontal Flight
eigen_horizontal = eig(A_OP2);

% Criar o gráfico 
figure;
plot(real(eigen_hover), imag(eigen_hover), 'bx', 'LineWidth', 2, 'MarkerSize', 10);
hold on;
plot(real(eigen_horizontal), imag(eigen_horizontal), 'ro', 'LineWidth', 2, 'MarkerSize', 10);

% Formatação para o relatório 
grid on;
ax = gca; ax.XAxisLocation = 'origin'; ax.YAxisLocation = 'origin';
xlabel('Eixo Real (\sigma)'); ylabel('Eixo Imaginário (j\omega)');
title('Distribuição de Polos: Hover vs Horizontal');
legend('Hover (OP.1)', 'Horizontal (OP.2)');
plot(real(eigen_hover), imag(eigen_hover), 'bx', 'DisplayName', 'Hover');
hold on;
plot(real(eigen_horizontal), imag(eigen_horizontal), 'ro', 'DisplayName', 'Horizontal');
grid on; xlabel('Real'); ylabel('Imaginary');

% Mostrar os valores exatos na Command Window
disp('=== Valores Próprios (Eigenvalues) - Modo Hover (OP.1) ===');
disp(eigen_hover);

disp('=== Valores Próprios (Eigenvalues) - Modo Horizontal Flight (OP.2) ===');
disp(eigen_horizontal);

% Voltar à formatação normal
format short;

%  Controlabilidade e Observabilidade
n = 12;
model_names = {'OP1 (Hover)', 'OP2 (Horizontal)'};
matrices_A = {A_OP1, A_OP2};
matrices_B = {B_OP, B_OP};
C = eye(12); 

for i = 1:length(matrices_A)
    if rank(ctrb(matrices_A{i}, matrices_B{i})) == n
        fprintf('%s: The system is fully controllable.\n', model_names{i});
    else
        fprintf('%s: The system is NOT fully controllable.\n', model_names{i});
    end
    
    if rank(obsv(matrices_A{i}, C)) == n
        fprintf('%s: The system is fully observable.\n', model_names{i});
    else
        fprintf('%s: The system is NOT fully observable.\n', model_names{i});
    end
    
    fprintf('---------------------------\n'); 
end

% Transfer Functions - 1.10

% Definições globais
n = 12;
g = 9.81;
C_single = [1 0]; 
D_single = 0;

% Listas para o loop
ops_A = {A_OP1, A_OP2};
ops_B = {B_OP, B_OP};
op_names = {'OP1 (Hover)', 'OP2 (Horizontal)'};

for i = 1:2
    fprintf('\n==========================================\n');
    fprintf('   TRANSFER FUNCTIONS - %s\n', op_names{i});
    fprintf('==========================================\n');
    
    A = ops_A{i};
    B = ops_B{i};

    % 1. Altitude: T -> pz (Estados 3 e 6)
    Az = A([3 6],[3 6]); Bz = B([3 6], 1);
    GT_pz = tf(ss(Az, Bz, C_single, D_single));
    fprintf('G_T,pz (Altitude):\n'); display(GT_pz);

    % 2. Roll Inner: nx -> phi (Estados 7 e 10)
    Aphi = A([7 10],[7 10]); Bphi = B([7 10], 2);
    Gnx_phi = tf(ss(Aphi, Bphi, C_single, D_single));
    fprintf('G_nx,phi (Roll Inner Loop):\n'); display(Gnx_phi);

    % 3. Pitch Inner: ny -> theta (Estados 8 e 11)
    Atheta = A([8 11],[8 11]); Btheta = B([8 11], 3);
    Gny_theta = tf(ss(Atheta, Btheta, C_single, D_single));
    fprintf('G_ny,theta (Pitch Inner Loop):\n'); display(Gny_theta);

    % 4. Yaw Inner: nz -> psi (Estados 9 e 12)
    Apsi = A([9 12],[9 12]); Bpsi = B([9 12], 4);
    Gnz_psi = tf(ss(Apsi, Bpsi, C_single, D_single));
    fprintf('G_nz,psi (Yaw Inner Loop):\n'); display(Gnz_psi);
    
    % 5. Outer Loops 
    fprintf('G_phi,py (Roll Outer Loop): %f / s^2\n', g);
    fprintf('G_theta,px (Pitch Outer Loop): %f / s^2\n', -g);
end

% 1.11

% 1. Root Locus (GT_pz)
figure; 
rlocus(GT_pz); 
limite_x = 5e-3; 
limite_y = 3e-3; 
axis([-limite_x, limite_x, -limite_y, limite_y]);
grid on;  
title('Root Locus G_{T,p_z}');
xlabel('Real Axis');
ylabel('Imaginary Axis');

% 2. Root Locus (Gphi_py)
figure;
g = 9.81;
Gphi_py = tf([g], [1 0 0]); 
k = 0:0.1:100; 
rlocus(Gphi_py, k); 
grid on;
axis([-10 10 -10 10]); 
title('Root Locus $G_{\phi,p_y}$', 'Interpreter', 'latex');