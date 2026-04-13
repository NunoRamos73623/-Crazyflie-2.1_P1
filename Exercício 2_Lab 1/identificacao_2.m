% =========================================================================
% PROJETO 1 - Exercício 2
% =========================================================================

%% 0. DADOS ORIGINAIS
% Corre o script fornecido pelo professor para ler o CSV e criar as variáveis
crazyflie_show_usdlog;

% Limpa a consola 
clc;
disp('Dados originais carregados com sucesso. A dividir os dados...');

%% EXERCÍCIO 2.1: Isolar os Dados em 3 Conjuntos (X, Y e Z)

%  Movimento em Z (Altitude) 
% Intervalo lido nos gráficos: 33.5s a 71.5s
idx_Z = (t >= 33.5) & (t <= 71.5);
y_id_Z = pos(3, idx_Z)';          % Output: Posição Z
u_id_Z = sum(u(:, idx_Z))';       % Input: Thrust (soma do PWM dos 4 motores)


%  Movimento em X (Frente/Trás) 
% Intervalo lido nos gráficos: 74.9s a 104.5s
idx_X = (t >= 74.9) & (t <= 104.5);
y_id_X = pos(1, idx_X)';          % Output: Posição X
u_id_X = lbd(2, idx_X)';          % Input: Pitch (theta / lambda_2)


% Movimento em Y (Esquerda/Direita)
% Intervalo lido nos gráficos: 104.9s a 132.5s
idx_Y = (t >= 104.9) & (t <= 132.5);
y_id_Y = pos(2, idx_Y)';          % Output: Posição Y
u_id_Y = lbd(1, idx_Y)';          % Input: Roll (phi / lambda_1)

disp('Exercício 2.1 concluído: Dados divididos com sucesso no Workspace!');

%% EXERCÍCIO 2.3: Identificação de Sistemas com o Matlab

% 1. PREPARAR OS DADOS (Formato iddata)
% O Matlab precisa que juntemos o Output, o Input e o Tempo de Amostragem (dt) num "pacote"
dados_Z = iddata(y_id_Z, u_id_Z, dt);
dados_X = iddata(y_id_X, u_id_X, dt);
dados_Y = iddata(y_id_Y, u_id_Y, dt);

% detrend remove as médias automaticamente.
%  Crucial pois as funções de transferência lidam com variações e não valores absolutos.
dados_Z = detrend(dados_Z);
dados_X = detrend(dados_X);
dados_Y = detrend(dados_Y);


% 2. DEFINIR A ESTRUTURA DA EQUAÇÃO
% Com base no Exercício 2.2, esperamos 2 pólos (s^2) e 0 zeros no numerador
np = 2; % Número de pólos
nz = 0; % Número de zeros


% 3. Estimação
disp('======================================================');
disp('   RESULTADOS DA IDENTIFICAÇÃO - EXERCÍCIO 2.3        ');
disp('======================================================');

disp('A calcular a Função de Transferência Real para o Eixo Z...');
FT_real_Z = tfest(dados_Z, np, nz)

disp('A calcular a Função de Transferência Real para o Eixo X...');
FT_real_X = tfest(dados_X, np, nz)

disp('A calcular a Função de Transferência Real para o Eixo Y...');
FT_real_Y = tfest(dados_Y, np, nz)

%% EXERCÍCIO 2.4: Gráficos de Validação e Comparação 

figure('Name', 'Validação dos Modelos - Exercício 2.4', 'Position', [100, 100, 1200, 400]);
subplot(1,3,1); compare(dados_Z, FT_real_Z); title('Eixo Z: Real vs Estimado');
subplot(1,3,2); compare(dados_X, FT_real_X); title('Eixo X: Real vs Estimado');
subplot(1,3,3); compare(dados_Y, FT_real_Y); title('Eixo Y: Real vs Estimado');