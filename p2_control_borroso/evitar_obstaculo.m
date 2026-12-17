%% PRÁCTICA 2 - CONTROL BORROSO (II)
%  Apartado d) Evaluación del controlador con evitación de obstáculos sobre
%  el modelo EvitarObstaculo.slx (Figura 2 del enunciado).
%
%  El obstáculo se modela como un círculo de radio r_obs = 0.3 m centrado en
%  (obsx, obsy). Se considera que hay colisión si el centro del robot entra
%  en ese círculo.
%
%   1. Caso del enunciado: ref = (5, 5), obs = (2.5, 2.5), comparado con el
%      controlador de la parte 1 (PositionControl.slx), que no ve el obstáculo.
%   2. Casos propuestos con el obstáculo en la línea robot-objetivo.
%  En todos los casos el robot parte orientado hacia el objetivo, de modo que
%  el obstáculo queda justo en su camino. Con theta = 0 el controlador de la
%  parte 1 gira primero sobre sí mismo y su curva inicial ya suele rodear el
%  obstáculo, con lo que el caso no obligaría a esquivar.
%   3. Pruebas aleatorias: referencia aleatoria y obstáculo en el punto medio
%      del segmento robot-objetivo (el robot está obligado a esquivarlo).

clear; clc; close all;
if ~exist('figuras', 'dir'), mkdir figuras; end

% Tiempo de muestreo
Ts = 100e-3;
% Pose inicial del robot y umbral de llegada
x_ini = 0; y_ini = 0; theta_ini = 0;
dist_stop = 0.1;
r_obs = 0.3;                        % radio del obstáculo (m)

%% 1) Caso del enunciado
% Referencia x-y de posicion
refx = 5;
refy = 5;
obsx = 2.5;
obsy = 2.5;
% Robot orientado hacia el objetivo: el obstáculo queda justo en su camino.
% (Con theta_ini = 0 la curva inicial del robot ya rodea el obstáculo y el
% controlador de la parte 1 pasaría a 0.53 m sin necesidad de esquivarlo.)
theta_ini = atan2(refy, refx);

% Ejecutar Simulacion
sim('EvitarObstaculo.slx');

% Mostrar
x = salida_x.signals.values;
y = salida_y.signals.values;
figure('Name', 'Caso del enunciado', 'Position', [100 100 750 700]);
plot(x, y, 'r-', 'LineWidth', 1.5);
grid on;
hold on;
r1 = resultado(salida_x, salida_y, refx, refy, obsx, obsy, r_obs, 'Con evitación');

% Mismo caso con el controlador de la parte 1 (sin entradas del obstáculo)
sim('PositionControl.slx');
xs = salida_x.signals.values;  ys = salida_y.signals.values;
plot(xs, ys, 'b--', 'LineWidth', 1.2);
r0 = resultado(salida_x, salida_y, refx, refy, obsx, obsy, r_obs, 'Parte 1 (sin evitación)');
r1.d_min_sin = r0.d_min_obs;  r0.d_min_sin = r0.d_min_obs;
dibujar_obstaculo(obsx, obsy, r_obs);
plot(refx, refy, 'kx', 'MarkerSize', 12, 'LineWidth', 2);
plot(x_ini, y_ini, 'ko', 'MarkerFaceColor', 'k');
axis equal; xlim([-0.5 5.5]); ylim([-0.5 5.5]);
legend('ControlBorrosoObs (EvitarObstaculo.slx)', 'ControlBorroso, parte 1 (PositionControl.slx)', ...
       'Location', 'northwest');
title('ref = (5, 5), obstáculo en (2.5, 2.5)');
xlabel('x (m)'); ylabel('y (m)');
exportgraphics(gcf, 'figuras/obs_d_enunciado.png', 'Resolution', 150);

% Señales del caso del enunciado (se repite la simulación con evitación)
sim('EvitarObstaculo.slx');
figure('Name', 'Señales caso enunciado', 'Position', [100 100 900 600]);
subplot(2,2,1); plot(E_d.time, E_d.signals.values, 'LineWidth', 1.2); hold on;
                plot(E_d_obs.time, E_d_obs.signals.values, 'LineWidth', 1.2);
                yline(r_obs, 'k--'); grid on; title('Distancias (m)'); xlabel('t (s)');
                legend('E\_d', 'E\_d\_obs', 'r\_obs');
subplot(2,2,2); plot(E_theta.time, E_theta.signals.values, 'LineWidth', 1.2); hold on;
                plot(E_theta_obs.time, E_theta_obs.signals.values, 'LineWidth', 1.2);
                grid on; title('Ángulos (rad)'); xlabel('t (s)'); legend('E\_theta', 'E\_theta\_obs');
subplot(2,2,3); plot(V.time, V.signals.values, 'LineWidth', 1.2); grid on; title('V (m/s)'); xlabel('t (s)');
subplot(2,2,4); plot(W.time, W.signals.values, 'LineWidth', 1.2); grid on; title('W (rad/s)'); xlabel('t (s)');
sgtitle('Caso del enunciado: ref = (5, 5), obs = (2.5, 2.5)');
exportgraphics(gcf, 'figuras/obs_d_senales.png', 'Resolution', 150);

%% 2) Casos propuestos: obstáculo en la línea robot-objetivo
%        refx  refy  obsx  obsy
casos = [ 4     0     2     0  ;     % de frente, objetivo justo detrás del obstáculo
         -4     0    -2     0  ;
          0     4     0     2  ;
          3    -4   1.5    -2  ;     % diagonal
          4    0.3    2     0  ;     % obstáculo ligeramente a la derecha de la línea
         -4    -4    -2    -2 ];     % esquina
figure('Name', 'Casos propuestos', 'Position', [100 100 750 700]);
hold on; grid on; axis equal; xlim([-5.5 5.5]); ylim([-5.5 5.5]);
rectangle('Position', [-5 -5 10 10], 'LineStyle', '--');
colores = lines(size(casos,1));
Rc = [];
for k = 1:size(casos,1)
    refx = casos(k,1); refy = casos(k,2); obsx = casos(k,3); obsy = casos(k,4);
    theta_ini = atan2(refy - y_ini, refx - x_ini);   % orientado hacia el objetivo
    sim('EvitarObstaculo.slx');
    plot(salida_x.signals.values, salida_y.signals.values, 'Color', colores(k,:), 'LineWidth', 1.5);
    dibujar_obstaculo(obsx, obsy, r_obs, colores(k,:));
    plot(refx, refy, 'x', 'Color', colores(k,:), 'MarkerSize', 12, 'LineWidth', 2);
    r = resultado(salida_x, salida_y, refx, refy, obsx, obsy, r_obs, sprintf('Caso %d', k));
    % Misma referencia con el controlador de la parte 1 (no ve el obstáculo):
    % comprueba que el caso obliga realmente a esquivar.
    sim('PositionControl.slx');
    r.d_min_sin = min(hypot(salida_x.signals.values - obsx, salida_y.signals.values - obsy));
    fprintf('%26s parte 1 (sin evitación): d_min = %.2f m\n', '', r.d_min_sin);
    Rc = [Rc; r]; %#ok<AGROW>
end
plot(x_ini, y_ini, 'ko', 'MarkerFaceColor', 'k');
title('Casos propuestos: obstáculo en la línea robot-objetivo');
xlabel('x (m)'); ylabel('y (m)');
exportgraphics(gcf, 'figuras/obs_d_casos.png', 'Resolution', 150);

%% 3) Pruebas aleatorias con el obstáculo en el punto medio
rng(2);                              % misma semilla que en la parte 1
nPruebas = 8;
figure('Name', 'Pruebas aleatorias', 'Position', [100 100 750 700]);
hold on; grid on; axis equal; xlim([-5.5 5.5]); ylim([-5.5 5.5]);
rectangle('Position', [-5 -5 10 10], 'LineStyle', '--');
colores = [lines(7); 0.4 0.4 0.4];   % 8 colores distintos
Ra = [];
k = 0;
while k < nPruebas
    % Referencia x-y de posicion
    refx = 10*rand - 5;
    refy = 10*rand - 5;
    if hypot(refx - x_ini, refy - y_ini) < 2.5, continue; end   % hace falta sitio para esquivar
    k = k + 1;
    obsx = (x_ini + refx)/2;
    obsy = (y_ini + refy)/2;
    theta_ini = atan2(refy - y_ini, refx - x_ini);   % orientado hacia el objetivo
    sim('EvitarObstaculo.slx');
    plot(salida_x.signals.values, salida_y.signals.values, 'Color', colores(k,:), 'LineWidth', 1.5);
    dibujar_obstaculo(obsx, obsy, r_obs, colores(k,:));
    plot(refx, refy, 'x', 'Color', colores(k,:), 'MarkerSize', 12, 'LineWidth', 2);
    r = resultado(salida_x, salida_y, refx, refy, obsx, obsy, r_obs, sprintf('Aleatoria %d', k));
    % Misma referencia con el controlador de la parte 1 (no ve el obstáculo):
    % comprueba que el caso obliga realmente a esquivar.
    sim('PositionControl.slx');
    r.d_min_sin = min(hypot(salida_x.signals.values - obsx, salida_y.signals.values - obsy));
    fprintf('%26s parte 1 (sin evitación): d_min = %.2f m\n', '', r.d_min_sin);
    Ra = [Ra; r]; %#ok<AGROW>
end
plot(x_ini, y_ini, 'ko', 'MarkerFaceColor', 'k');
title('Referencias aleatorias con el obstáculo en el punto medio');
xlabel('x (m)'); ylabel('y (m)');
exportgraphics(gcf, 'figuras/obs_d_aleatorias.png', 'Resolution', 150);

%% Resumen
T = struct2table([r1; r0; Rc; Ra]);
disp(T);
fprintf('Con evitación: llegan %d de %d, colisiones: %d\n', ...
        sum([Rc.llega Ra.llega r1.llega]), numel(Rc) + numel(Ra) + 1, ...
        sum([Rc.colision Ra.colision r1.colision]));
fprintf('Sin evitación (parte 1): atraviesan el obstáculo %d de %d\n', ...
        sum([[Rc.d_min_sin] [Ra.d_min_sin] r0.d_min_obs] < r_obs), numel(Rc) + numel(Ra) + 1);

%% ======================================================================
function r = resultado(sx, sy, refx, refy, obsx, obsy, r_obs, nombre)
    x = sx.signals.values; y = sy.signals.values; t = sx.time;
    r.caso      = string(nombre);
    r.ref       = [refx refy];
    r.obs       = [obsx obsy];
    r.t_final   = t(end);
    r.err_final = hypot(refx - x(end), refy - y(end));
    r.llega     = r.err_final < 0.15;
    r.d_min_obs = min(hypot(x - obsx, y - obsy));      % distancia mínima al centro
    r.colision  = r.d_min_obs < r_obs;
    fprintf('%-26s ref = (%5.2f, %5.2f) obs = (%5.2f, %5.2f) | t = %5.1f s | error = %.3f m | d_min = %.2f m %s\n', ...
            nombre, refx, refy, obsx, obsy, r.t_final, r.err_final, r.d_min_obs, ...
            ternario(r.colision, '<- COLISIÓN', ''));
end

function dibujar_obstaculo(ox, oy, r, color)
    if nargin < 4, color = [0 0 0]; end
    rectangle('Position', [ox-r oy-r 2*r 2*r], 'Curvature', [1 1], ...
              'FaceColor', [color 0.35], 'EdgeColor', color, 'LineWidth', 1.2);
end

function s = ternario(c, a, b)
    if c, s = a; else, s = b; end
end
