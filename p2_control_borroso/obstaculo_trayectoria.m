%% PRÁCTICA 2 - CONTROL BORROSO (II)
%  Apartado e) Seguimiento de la trayectoria de Trajectory_generator.slx con
%  un obstáculo situado sobre ella (modelo EvitarObstaculoTrayectoria.slx).
%
%  Para cada posición del obstáculo se compara:
%   - ControlBorrosoObs_trayectoria.fis en EvitarObstaculoTrayectoria.slx
%   - ControlBorroso_trayectoria.fis (parte 1) en TrajectoryControl.slx, que
%     sigue la referencia sin saber que hay un obstáculo.

clear; clc; close all;
if ~exist('figuras', 'dir'), mkdir figuras; end

Ts = 100e-3;
% Pose inicial de la trayectoria de referencia y del robot (como en la parte 1)
x_0 = -2; y_0 = -1; th_0 = 0;
x_ini = 0; y_ini = 0; theta_ini = 0;
dist_stop  = 0.1;
t_fin_tray = 87;
r_obs = 0.3;                         % radio del obstáculo (m)

% Posiciones del obstáculo, todas sobre la trayectoria de referencia:
%   (-2, 0)    : extremo izquierdo de la primera circunferencia (t ~ 45 s)
%   (1.95, 0)  : extremo derecho de la segunda circunferencia (t ~ 20 y 70 s)
%   (1, -1)    : tramo recto inicial y parte baja de la circunferencia (t ~ 12 y 62 s)
obstaculos = [-2 0; 1.95 0; 1 -1];

R = [];
for k = 1:size(obstaculos,1)
    obsx = obstaculos(k,1);
    obsy = obstaculos(k,2);

    % ---- Con evitación ----
    sim('EvitarObstaculoTrayectoria.slx');
    t  = salida_x.time;
    x  = salida_x.signals.values;    y  = salida_y.signals.values;
    xr = salida_xref.signals.values; yr = salida_yref.signals.values;
    ed = E_d.signals.values;
    sen = struct('t', t, 'ed', ed, 'edo', E_d_obs.signals.values, ...
                 'V', V.signals.values, 'W', W.signals.values);

    % ---- Sin evitación (controlador de la parte 1) ----
    sim('TrajectoryControl.slx');
    x0 = salida_x.signals.values;  y0 = salida_y.signals.values;

    % Métricas (mismo criterio que en la parte 1: desde el enganche hasta t_fin_tray)
    iEng = find(ed < 0.5, 1);
    reg  = iEng:find(t <= t_fin_tray, 1, 'last');
    r.obs          = [obsx obsy];
    r.d_min_obs    = min(hypot(x - obsx, y - obsy));
    r.colision     = r.d_min_obs < r_obs;
    r.d_min_sin    = min(hypot(x0 - obsx, y0 - obsy));
    r.colision_sin = r.d_min_sin < r_obs;
    r.err_medio    = mean(ed(reg));
    r.err_max      = max(ed(reg));
    r.t_final      = t(end);
    r.err_final    = ed(end);
    R = [R; r]; %#ok<AGROW>
    fprintf('Obstáculo (%5.2f, %5.2f): d_min = %.2f m (sin evitación %.2f m) | error medio = %.3f m | máx = %.3f m | fin t = %.1f s, E_d = %.3f m\n', ...
            obsx, obsy, r.d_min_obs, r.d_min_sin, r.err_medio, r.err_max, r.t_final, r.err_final);

    % ---- Trayectorias ----
    figure('Name', sprintf('Obstáculo %d', k), 'Position', [100 100 900 650]);
    plot(xr, yr, 'b--', 'LineWidth', 1.5); hold on;
    plot(x0, y0, ':', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.2);
    plot(x, y, 'r-', 'LineWidth', 1.5);
    rectangle('Position', [obsx-r_obs obsy-r_obs 2*r_obs 2*r_obs], 'Curvature', [1 1], ...
              'FaceColor', [0 0 0 0.6], 'EdgeColor', 'k');
    plot(x(1), y(1), 'ro', 'MarkerFaceColor', 'r');
    plot(xr(1), yr(1), 'bo', 'MarkerFaceColor', 'b');
    grid on; axis equal;
    legend('Referencia (Trajectory\_generation)', 'Robot sin evitación (parte 1)', ...
           'Robot con evitación', 'Inicio robot', 'Inicio referencia', 'Location', 'bestoutside');
    title(sprintf('Seguimiento con obstáculo en (%.2f, %.2f)', obsx, obsy));
    xlabel('x (m)'); ylabel('y (m)');
    exportgraphics(gcf, sprintf('figuras/obs_e_trayectoria_%d.png', k), 'Resolution', 150);

    S(k) = sen; %#ok<SAGROW>
end

% ---- Distancias al objetivo y al obstáculo ----
figure('Name', 'Distancias', 'Position', [100 100 900 650]);
for k = 1:numel(S)
    subplot(numel(S), 1, k);
    plot(S(k).t, S(k).ed, 'LineWidth', 1.2); hold on;
    plot(S(k).t, S(k).edo, 'LineWidth', 1.2);
    yline(r_obs, 'k--');
    xline(t_fin_tray, 'k:');
    grid on; ylim([0 3]); ylabel('m');
    title(sprintf('Obstáculo en (%.2f, %.2f)', obstaculos(k,1), obstaculos(k,2)));
    if k == 1, legend('E\_d (a la referencia)', 'E\_d\_obs (al obstáculo)', 'r\_obs', 'Location', 'northeast'); end
end
xlabel('t (s)');
exportgraphics(gcf, 'figuras/obs_e_distancias.png', 'Resolution', 150);

disp(struct2table(R));
