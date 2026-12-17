%% PRÁCTICA 2 - CONTROL BORROSO (I)
%  Apartado a.i) Primera etapa del diseño: V constante y control borroso
%  sólo de la velocidad angular W.
%
%  El enunciado pide fijar inicialmente V a un valor constante, ajustar el
%  control de W y, después, implementar el de V. Para ello se crea una
%  versión del controlador (ControlBorroso_Vcte.fis) con las mismas
%  entradas y la misma salida W que ControlBorroso.fis, pero con una salida
%  V de un único conjunto CONSTANTE (centroide 0.5 m/s), y se simula en
%  PositionControl.slx con las mismas referencias aleatorias del apartado c).
%
%  Requiere haber ejecutado antes crear_controlador.m y crear_modelos.m.

clear; clc; close all;

%% Controlador con V constante
base = readfis('ControlBorroso.fis');
fis = mamfis('Name', 'ControlBorroso_Vcte');
fis.Inputs  = base.Inputs;
fis.Outputs = base.Outputs;
fis.Outputs(1).MembershipFunctions = fismf('trimf', [0.4 0.5 0.6], 'Name', 'CONSTANTE');
reglas = [];
for r = base.Rules                       % mismas reglas de W, V siempre CONSTANTE
    reglas = [reglas; r.Antecedent 1 r.Consequent(2) 1 1]; %#ok<AGROW>
end
fis = addRule(fis, unique(reglas, 'rows'));
writeFIS(fis, 'ControlBorroso_Vcte');

%% Simulación con las referencias aleatorias del apartado c)
Ts = 100e-3;
x_ini = 0; y_ini = 0; theta_ini = 0;
dist_stop = 0.1;
rng(2);
nPruebas = 8;

mdl = 'PositionControl';
load_system(mdl);
blk = [mdl '/Controlador Borroso/Fuzzy Logic Controller'];
set_param(blk, 'FIS', '''ControlBorroso_Vcte.fis''');
set_param(mdl, 'StopTime', '40');

if ~exist('figuras', 'dir'), mkdir figuras; end
figure('Name', 'V constante', 'Position', [100 100 750 700]);
hold on; grid on; axis equal; xlim([-5.5 5.5]); ylim([-5.5 5.5]);
rectangle('Position', [-5 -5 10 10], 'LineStyle', '--');
colores = lines(nPruebas);
llegan = 0;
for k = 1:nPruebas
    refx = 10*rand - 5;
    refy = 10*rand - 5;
    sim(mdl);
    x = salida_x.signals.values; y = salida_y.signals.values; t = salida_x.time;
    plot(x, y, 'Color', colores(k,:), 'LineWidth', 1.3);
    plot(refx, refy, 'x', 'Color', colores(k,:), 'MarkerSize', 12, 'LineWidth', 2);
    err = hypot(refx - x, refy - y);
    llega = err(end) < 0.15;  llegan = llegan + llega;
    fprintf('Prueba %d: ref = (%5.2f, %5.2f) | t = %5.1f s | error final = %.3f m | error mínimo = %.3f m\n', ...
            k, refx, refy, t(end), err(end), min(err));
end
plot(x_ini, y_ini, 'ko', 'MarkerFaceColor', 'k');
title('Primera etapa: V = 0.5 m/s constante, control borroso de W');
xlabel('x (m)'); ylabel('y (m)');
exportgraphics(gcf, 'figuras/a_V_constante.png', 'Resolution', 150);
fprintf('\nLlegan %d de %d (umbral 0.1 m, máximo 40 s)\n', llegan, nPruebas);

% Dejar el modelo como estaba
close_system(mdl, 0);
