%% PRÁCTICA 2 - CONTROL BORROSO (I)
%  Apartado d) Seguimiento de la trayectoria de Trajectory_generator.slx
%  con el modelo TrajectoryControl.slx.
%
%  Se compara el controlador original (ControlBorroso.fis, diseñado para
%  alcanzar un punto fijo) con el controlador ajustado para seguimiento
%  (ControlBorroso_trayectoria.fis).

clear; clc; close all;

Ts = 100e-3;
% Pose inicial de la trayectoria de referencia (Trajectory_generation)
x_0 = -2; y_0 = -1; th_0 = 0;
% Pose inicial del robot (alejada de la trayectoria para que no se cumpla
% la condición de parada al inicio)
x_ini = 0; y_ini = 0; theta_ini = 0;
dist_stop  = 0.1;
t_fin_tray = 87;        % instante en que el generador deja de moverse (V=0)

controladores = {'ControlBorroso.fis', 'ControlBorroso_trayectoria.fis'};
etiquetas     = {'Controlador apartado a) (posición)', 'Controlador ajustado (seguimiento)'};

mdl = 'TrajectoryControl';
load_system(mdl);
blk = [mdl '/Controlador Borroso/Fuzzy Logic Controller'];
if ~exist('figuras', 'dir'), mkdir figuras; end

R = struct();
for c = 1:numel(controladores)
    set_param(blk, 'FIS', ['''' controladores{c} '''']);
    sim(mdl);

    t  = salida_x.time;
    x  = salida_x.signals.values;  y  = salida_y.signals.values;
    xr = salida_xref.signals.values; yr = salida_yref.signals.values;
    ed = E_d.signals.values;

    % Error de seguimiento en régimen (desde que el robot alcanza la
    % trayectoria por primera vez hasta que ésta termina)
    iEnganche = find(ed < 0.5, 1);
    iFin = find(t <= t_fin_tray, 1, 'last');
    reg = iEnganche:iFin;
    R(c).nombre   = etiquetas{c};
    R(c).t_enganche = t(iEnganche);
    R(c).err_medio  = mean(ed(reg));
    R(c).err_max    = max(ed(reg));
    R(c).err_rms    = sqrt(mean(ed(reg).^2));
    R(c).err_final  = ed(end);
    R(c).t_final    = t(end);

    fprintf('\n--- %s ---\n', etiquetas{c});
    fprintf('Alcanza la trayectoria en t = %.1f s\n', R(c).t_enganche);
    fprintf('Error de seguimiento: medio = %.3f m | RMS = %.3f m | máx = %.3f m\n', ...
            R(c).err_medio, R(c).err_rms, R(c).err_max);
    fprintf('Fin de simulación en t = %.1f s con E_d = %.3f m\n', R(c).t_final, R(c).err_final);

    % ---- Trayectorias ----
    figure('Name', etiquetas{c}, 'Position', [100 100 900 600]);
    plot(xr, yr, 'b--', 'LineWidth', 1.5); hold on;
    plot(x, y, 'r-', 'LineWidth', 1.5);
    plot(x(1), y(1), 'ro', 'MarkerFaceColor', 'r');
    plot(xr(1), yr(1), 'bo', 'MarkerFaceColor', 'b');
    grid on; axis equal;
    legend('Referencia (Trajectory\_generation)', 'Robot', 'Inicio robot', 'Inicio referencia', 'Location', 'best');
    title(['Seguimiento de trayectoria - ' etiquetas{c}]);
    xlabel('x (m)'); ylabel('y (m)');
    exportgraphics(gcf, sprintf('figuras/d_trayectoria_%d.png', c), 'Resolution', 150);

    % ---- Señales ----
    figure('Name', ['Señales - ' etiquetas{c}], 'Position', [100 100 900 600]);
    subplot(2,2,1); plot(t, ed, 'LineWidth', 1.2); grid on; title('E\_d (m)'); xlabel('t (s)');
    subplot(2,2,2); plot(E_theta.time, E_theta.signals.values, 'LineWidth', 1.2); grid on; title('E\_theta (rad)'); xlabel('t (s)');
    subplot(2,2,3); plot(V.time, V.signals.values, 'LineWidth', 1.2); grid on; title('V (m/s)'); xlabel('t (s)');
    subplot(2,2,4); plot(W.time, W.signals.values, 'LineWidth', 1.2); grid on; title('W (rad/s)'); xlabel('t (s)');
    sgtitle(etiquetas{c});
    exportgraphics(gcf, sprintf('figuras/d_senales_%d.png', c), 'Resolution', 150);

    Rsig(c).t = t; Rsig(c).ed = ed; %#ok<SAGROW>
end

% ---- Comparación del error de distancia ----
figure('Name', 'Comparación E_d', 'Position', [100 100 900 400]);
plot(Rsig(1).t, Rsig(1).ed, 'LineWidth', 1.3); hold on;
plot(Rsig(2).t, Rsig(2).ed, 'LineWidth', 1.3);
xline(t_fin_tray, 'k--', 'Fin trayectoria');
grid on; xlabel('t (s)'); ylabel('E\_d (m)'); ylim([0 2.5]);
legend(etiquetas, 'Location', 'best');
title('Error de distancia durante el seguimiento');
exportgraphics(gcf, 'figuras/d_comparacion_error.png', 'Resolution', 150);

% Dejar el modelo con el controlador ajustado
set_param(blk, 'FIS', '''ControlBorroso_trayectoria.fis''');
save_system(mdl); close_system(mdl, 0);

disp(struct2table(R));
