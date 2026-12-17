%% PRÁCTICA 2 - CONTROL BORROSO (I)
%  Apartado c) Pruebas del controlador con referencias refx, refy aleatorias
%  sobre el modelo PositionControl.slx.

clear; clc; close all;
rng(2);                         % semilla para que las pruebas sean reproducibles

% Tiempo de muestreo
Ts = 100e-3;
% Pose inicial del robot y umbral de llegada
x_ini = 0; y_ini = 0; theta_ini = 0;
dist_stop = 0.1;

nPruebas = 8;
colores  = lines(nPruebas);
res = zeros(nPruebas, 5);       % [refx refy t_llegada err_final llega]

figure('Name', 'Pruebas de posición', 'Position', [100 100 750 700]);
hold on; grid on; axis equal;
xlim([-5.5 5.5]); ylim([-5.5 5.5]);
rectangle('Position', [-5 -5 10 10], 'LineStyle', '--');   % entorno 10x10 m

for k = 1:nPruebas
    % Referencia x-y de posicion
    refx = 10*rand - 5;
    refy = 10*rand - 5;

    % Ejecutar Simulacion
    sim('PositionControl.slx');

    % Mostrar
    x = salida_x.signals.values;
    y = salida_y.signals.values;
    t = salida_x.time;
    plot(x, y, '-', 'Color', colores(k,:), 'LineWidth', 1.5);
    plot(refx, refy, 'x', 'Color', colores(k,:), 'MarkerSize', 12, 'LineWidth', 2);

    errFinal = hypot(refx - x(end), refy - y(end));
    res(k,:) = [refx refy t(end) errFinal errFinal < 0.15];
    fprintf('Prueba %d: ref = (%5.2f, %5.2f) | t = %5.1f s | error final = %.3f m\n', ...
            k, refx, refy, t(end), errFinal);
end
plot(x_ini, y_ini, 'ko', 'MarkerFaceColor', 'k');
title('Control borroso de posición: trayectorias hacia referencias aleatorias');
xlabel('x (m)'); ylabel('y (m)');

if ~exist('figuras', 'dir'), mkdir figuras; end
exportgraphics(gcf, 'figuras/c_pruebas_aleatorias.png', 'Resolution', 150);

%% Evolución temporal de la última prueba
figure('Name', 'Señales última prueba', 'Position', [100 100 900 600]);
subplot(2,2,1); plot(E_d.time, E_d.signals.values, 'LineWidth', 1.2); grid on; title('E\_d (m)'); xlabel('t (s)');
subplot(2,2,2); plot(E_theta.time, E_theta.signals.values, 'LineWidth', 1.2); grid on; title('E\_theta (rad)'); xlabel('t (s)');
subplot(2,2,3); plot(V.time, V.signals.values, 'LineWidth', 1.2); grid on; title('V (m/s)'); xlabel('t (s)');
subplot(2,2,4); plot(W.time, W.signals.values, 'LineWidth', 1.2); grid on; title('W (rad/s)'); xlabel('t (s)');
sgtitle(sprintf('Última prueba: ref = (%.2f, %.2f)', refx, refy));
exportgraphics(gcf, 'figuras/c_senales_ultima_prueba.png', 'Resolution', 150);

fprintf('\nLlegan al objetivo %d de %d pruebas. Tiempo medio: %.1f s\n', ...
        sum(res(:,5)), nPruebas, mean(res(:,3)));

%% Casos difíciles: objetivo justo detrás del robot y en las esquinas
casos = [-4 0; -4 -4; 4 -4; -4 4; 0.5 0; -0.5 0.2];
figure('Name', 'Casos límite', 'Position', [100 100 750 700]);
hold on; grid on; axis equal; xlim([-5.5 5.5]); ylim([-5.5 5.5]);
rectangle('Position', [-5 -5 10 10], 'LineStyle', '--');
for k = 1:size(casos,1)
    refx = casos(k,1); refy = casos(k,2);
    sim('PositionControl.slx');
    x = salida_x.signals.values; y = salida_y.signals.values;
    plot(x, y, 'LineWidth', 1.5); plot(refx, refy, 'kx', 'MarkerSize', 12, 'LineWidth', 2);
    fprintf('Caso límite (%5.2f, %5.2f): t = %5.1f s | error final = %.3f m\n', ...
            refx, refy, salida_x.time(end), hypot(refx - x(end), refy - y(end)));
end
title('Casos límite (objetivo detrás del robot, esquinas y objetivos cercanos)');
xlabel('x (m)'); ylabel('y (m)');
exportgraphics(gcf, 'figuras/c_casos_limite.png', 'Resolution', 150);
