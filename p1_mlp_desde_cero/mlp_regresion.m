%% MLP FROM-SCRATCH para REGRESIÓN
clc; close all; clearvars; rng(42);

% ---------------------------
% 1) Datos de la práctica
% ---------------------------
[inputs,targets] = simplefit_dataset;
[D, N] = size(inputs);
C = size(targets,1);

figure;
plot(inputs, targets, 'b-'); % Ploteo de inputs vs targets
title('Función objetivo de la regresión');
xlabel('Vector de entrada');
ylabel('Vector Target');

% ---------------------------
% 2) Partición 70/15/15
% ---------------------------
idx = randperm(N);
nTrain = floor(0.7*N);      % 70% para entrenamiento
nVal = floor(0.15*N);       % 15% para validación
nTest = N - nVal - nTrain;  % 15% para test

iTrain = idx(1:nTrain);
iVal = idx(nTrain+1 : nTrain+nVal);
iTest = idx(nTrain+nVal+1 : end);

Xtr = inputs(:, iTrain); Ttr = targets(:, iTrain);
Xva = inputs(:, iVal);   Tva = targets(:, iVal);
Xte = inputs(:, iTest);  Tte = targets(:, iTest);

% ---------------------------
% 3) Hiperparámetros y modelo
% ---------------------------
H = 10;          % neuronas ocultas
epochs = 1000;   % épocas máximas
lr = 1e-2;       % learning rate
lambda = 0.01;   % regularización (0 = sin regularización)
actName = 'tansig'; % activación oculta (fitnet usa tansig por defecto)
scale = 1e-2;    % escala de inicialización
printEvery = 10; % cada cuántas épocas se imprime el logging (M)

% Inicialización (apartado 2)
P = init_params(D, H, C, scale);

% Históricos
mseTr = zeros(1, epochs);
mseVa = zeros(1, epochs);
mseTe = zeros(1, epochs);

% ---------------------------
% 4) Entrenamiento (batch completo)
% ---------------------------
for e = 1:epochs
    % FORWARD (apartado 3)
    [Ytr, cacheTr] = forward_regression(Xtr, P, actName);
    
    % LOSS (apartado 5)
    mseTr(e) = mse_loss(Ytr, Ttr);
    loss = mseTr(e); % MSE (para el fprintf)
    
    % BACKWARD (apartado 4)
    G = backward_regression(Xtr, Ttr, Ytr, cacheTr, P, actName, lambda);
    
    P.W1 = P.W1 - lr * G.dW1;  % actualizar pesos capa oculta
    P.b1 = P.b1 - lr * G.db1;  % actualizar bias capa oculta
    P.W2 = P.W2 - lr * G.dW2;  % actualizar pesos capa salida
    P.b2 = P.b2 - lr * G.db2;  % actualizar bias capa salida
    
    % Validación y test (solo para curvas)
    [Yva, ~] = forward_regression(Xva, P, actName);
    [Yte, ~] = forward_regression(Xte, P, actName);
    
    mseVa(e) = mse_loss(Yva, Tva); %(apartado 5)
    mseTe(e) = mse_loss(Yte, Tte); %(apartado 5)
    
    % ---- Logging cada M épocas (usa MSE como "Val acc") ----
    if mod(e, printEvery) == 0 || e == 1 || e == epochs
        acc_val = mseVa(e); % MSE validación
        fprintf('Epoch %2d | Loss = %.4f | Val acc= %.4f\n', e, loss, acc_val);
    end
end

% ---------------------------
% 5) Evaluación final
% ---------------------------
[Yall, ~] = forward_regression(inputs, P, actName);
errors = Yall - targets;
meanerror = mean(errors(:));
performance = mse_loss(Yall, targets); % MSE medio (apartado 5)
fprintf('meanerror = %.6f\n', meanerror);
fprintf('performance (MSE) = %.6f\n', performance);

% ---------------------------
% 6) Gráfica de performance (MSE por época)
% ---------------------------
figure;
plot(mseTr, '-', 'LineWidth',1.5); hold on;
plot(mseVa, '--', 'LineWidth',1.5);
plot(mseTe, ':', 'LineWidth',1.5);
grid on; xlabel('Época'); ylabel('MSE');
legend('Train','Val','Test','Location','best');
title('Performance (MSE) por época - MLP from scratch');

% ---------------------------
% 7) Gráfica de inputs/targets vs inputs/Yall
% ---------------------------
figure;
plot(inputs, Yall, 'r*', 'DisplayName', 'Estimación (Yall)'); hold on; % Ploteo inputs vs Yall
plot(inputs, targets, 'b-', 'DisplayName', 'Target (Real)');           % Ploteo inputs vs targets
legend('Location', 'best');
title('Ajuste de la regresión');
xlabel('Vector de entrada');
ylabel('Vector Target vs Estimación');


%% 8) EXPERIMENTOS DE HIPERPARAMETROS

% Configuracion base y variaciones solicitadas
% Columnas: H, lr, lambda, activacion
experimentos = {
    10, 1e-2, 0.01, 'tansig';  % Modelo base
     4, 1e-2, 0.01, 'tansig';  % H = 4
    20, 1e-2, 0.01, 'tansig';  % H = 20
    10, 1,    0.01, 'tansig';  % lr = 1
    10, 1e-3, 0.01, 'tansig';  % lr = 1e-3
    10, 1e-2, 0.2,  'tansig';  % lambda = 0.2
    10, 1e-2, 0.6,  'tansig';  % lambda = 0.6
    10, 1e-2, 0.01, 'logsig';  % Activacion sigmoide
    10, 1e-2, 0.01, 'relu'     % Activacion ReLU
};

resultados = zeros(size(experimentos,1), 3);

for k = 1:size(experimentos,1)

    Hexp = experimentos{k,1};
    lrexp = experimentos{k,2};
    lambdaexp = experimentos{k,3};
    actexp = experimentos{k,4};

    % Reiniciar parametros para cada experimento
    rng(42);
    Pexp = init_params(D, Hexp, C, scale);

    for e = 1:epochs

        [YtrExp, cacheExp] = forward_regression(Xtr, Pexp, actexp);

        Gexp = backward_regression( ...
            Xtr, Ttr, YtrExp, cacheExp, Pexp, actexp, lambdaexp);

        Pexp.W1 = Pexp.W1 - lrexp * Gexp.dW1;
        Pexp.b1 = Pexp.b1 - lrexp * Gexp.db1;
        Pexp.W2 = Pexp.W2 - lrexp * Gexp.dW2;
        Pexp.b2 = Pexp.b2 - lrexp * Gexp.db2;
    end

    YtrExp = forward_regression(Xtr, Pexp, actexp);
    YvaExp = forward_regression(Xva, Pexp, actexp);
    YteExp = forward_regression(Xte, Pexp, actexp);

    resultados(k,:) = [
        mse_loss(YtrExp, Ttr), ...
        mse_loss(YvaExp, Tva), ...
        mse_loss(YteExp, Tte)
    ];

    fprintf(['Experimento %d | H=%d | lr=%g | lambda=%g | ' ...
        'act=%s | MSE train=%.6f | val=%.6f | test=%.6f\n'], ...
        k, Hexp, lrexp, lambdaexp, actexp, ...
        resultados(k,1), resultados(k,2), resultados(k,3));
end

% Tabla resumen
tablaResultados = table( ...
    resultados(:,1), resultados(:,2), resultados(:,3), ...
    'VariableNames', {'MSE_Train','MSE_Val','MSE_Test'});

disp('Resultados de los experimentos:');
disp(tablaResultados);




%% ================= FUNCIONES ================= %%

function P = init_params(D, H, C, scale)
    % W1: HxD, b1: Hx1 ; W2: CxH, b2: Cx1
    if nargin < 4, scale = 1e-2; end
    P.W1 = randn(H, D) * scale; % Pesos capa oculta
    P.b1 = zeros(H, 1);         % Bias capa oculta
    P.W2 = randn(C, H) * scale; % Pesos capa salida
    P.b2 = zeros(C, 1);         % Bias capa salida
end

function [Y, cache] = forward_regression(X, P, actName)
    % X: D x N -> Z1=W1*X+b1 ; A1=act(Z1) ; Y=W2*A1 + b2 (lineal)
    Z1 = P.W1 * X + P.b1;       % calcular combinación lineal capa oculta
    
    switch lower(actName)
        case 'tansig',  A1 = tansig(Z1); % A1=f(Z1)
        case 'logsig',  A1 = logsig(Z1);
        case 'relu',    A1 = max(0, Z1);
        case 'purelin', A1 = Z1;
        otherwise,      A1 = feval(actName, Z1);
    end
    
    Y = P.W2 * A1 + P.b2;       % calcular salida final
    cache = struct('Z1', Z1, 'A1', A1);
end

function G = backward_regression(X, T, Y, cache, P, actName, lambda)
    % Gradientes medios para MSE: L = mean( (Y-T).^2 )
    % dL/dY = 2*(Y-T)/m
    m = size(X,2);
    A1 = cache.A1; Z1 = cache.Z1;
    
    dY = (2/m) * (Y - T);                    % dY
    G.dW2 = dY * A1' + lambda * P.W2;        % dW2
    G.db2 = sum(dY, 2)+lambda*P.b2;                      % db2 (nota: sumando en dimensión 2)
    dA1 = P.W2' * dY;                        % dA1
    
    switch lower(actName)
        case 'tansig',  dZ1 = dA1 .* (1 - A1.^2); % dZ1
        case 'logsig',  dZ1 = dA1 .* (A1 .* (1 - A1));
        case 'relu',    dZ1 = dA1; dZ1(Z1 <= 0) = 0;
        case 'purelin', dZ1 = dA1;
        otherwise,      dZ1 = dA1; % fallback
    end
    
    G.dW1 = dZ1 * X' + lambda * P.W1;        % dW1
    G.db1 = sum(dZ1, 2) + lambda * P.b1;                     % db1
end

function m = mse_loss(Y, T)
    % MSE medio por muestra y salida (independiente de dimensiones)
    m = mean((Y(:) - T(:)).^2);              % calcular MSE
end
