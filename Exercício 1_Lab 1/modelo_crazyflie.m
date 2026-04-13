function dxdt = modelo_crazyflie(t, x, u, params)
    % MODELO_CRAZYFLIE - Equações diferenciais não lineares
    % t: tempo atual da simulação
    % x: vetor de estado [p_x, p_y, p_z, v_x, v_y, v_z, phi, theta, psi, w_x, w_y, w_z]'
    % u: vetor de controlo (quadrado da velocidade dos motores) [T1, T2, T3, T4]'
    % params: estrutura com os parâmetros físicos do drone

    %% ESTADO ATUAL
    
    p = x(1:3); % Position - BodyFrame
    v = x(4:6); % Linear Velocity - BodyFrame 
    phi = x(7); theta = x(8); psi = x(9); % Euler Angles
    omega = x(10:12); % Angular Velocity
    
    % Control Vector - Thrust
    T1 = u(1); T2 = u(2); T3 = u(3); T4 = u(4);

    %% Matriz de Rotação e Tranformação
    
    c_phi = cos(phi); s_phi = sin(phi);
    c_the = cos(theta); s_the = sin(theta);
    c_psi = cos(psi); s_psi = sin(psi);
    t_the = tan(theta);


    % Matriz de Rotação R (Do Referencial do Corpo - Sequência XYZ)
    R = [c_the*c_psi, s_phi*s_the*c_psi - c_phi*s_psi, c_phi*s_the*c_psi + s_phi*s_psi;
         c_the*s_psi, s_phi*s_the*s_psi + c_phi*c_psi, c_phi*s_the*s_psi - s_phi*c_psi;
         -s_the,      s_phi*c_the,                     c_phi*c_the];

    % Matriz T (Tranformação velocidades angulares do corpo em taxas de Euler)
    T_mat = [1, s_phi * t_the, c_phi * t_the;
             0, c_phi        ,-s_phi;
             0, s_phi / c_the, c_phi / c_the];

    %% MATRIZ DE ALOCAÇÃO 
    % Força total de propulsão (T)
    T = T1+T2+T3+T4;
    f_p = [0; 0; T];
    
    %Momentos [nx; ny; nz] 
    nx = params.L * (-T1 - T2 + T3 + T4);
    ny = params.L * (-T1 + T2 + T3 - T4);
    nz = params.ctau * (-T1 + T2 - T3 + T4);
    n_p = [nx; ny; nz];

    %% FORÇAS EXTERNAS
    % Gravidade (Rotacionada)
    f_g = R' * [0; 0; -params.m * params.g];
    
    % Arrasto aerodinâmico linear
    f_a = -params.D * v;

    %% EQUAÇÕES DA DINÂMICA E CINEMÁTICA
    % Cinemática de Translação (Velocidade)
    p_dot = R * v;
    
    % Dinâmica de Translação (Aceleração linear)
    v_dot = -cross(omega, v) + (1/params.m) * (f_p + f_g + f_a);
    
    % Cinemática de Rotação (Taxa de variação dos ângulos de Euler)
    lambda_dot = T_mat * omega; 
    
    % Dinâmica de Rotação (Aceleração angular)
    omega_dot = params.I \ (n_p - cross(omega, params.I * omega));

    %% RESULTADO
    dxdt = [p_dot; v_dot; lambda_dot; omega_dot];
end