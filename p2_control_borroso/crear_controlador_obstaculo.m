%% PRÁCTICA 2 - CONTROL BORROSO (II)
%  Apartados a), b) y c): controlador borroso de posición con evitación de
%  obstáculos (4 entradas, 2 salidas).
%
%   - Entradas : E_d in [0,15] (m),     E_theta in [-pi,pi] (rad)   -> objetivo
%                E_d_obs in [0,15] (m), E_theta_obs in [-pi,pi] (rad) -> obstáculo
%   - Salidas  : V in [0,2] (m/s),      W in [-1,1] (rad/s)
%
%  Tal y como recomienda el enunciado, se parte del controlador de la
%  primera parte: E_d, E_theta, V y W se copian del .fis correspondiente y
%  se añaden las dos entradas nuevas y las reglas del obstáculo.
%
%   ControlBorrosoObs.fis             <- ControlBorroso.fis            (apartado d)
%   ControlBorrosoObs_trayectoria.fis <- ControlBorroso_trayectoria.fis (apartado e)
%
%  Requiere haber ejecutado antes crear_controlador.m y
%  crear_controlador_trayectoria.m.
%  Los ficheros generados se pueden abrir con fuzzyLogicDesigner('ControlBorrosoObs.fis').

clear; clc; close all;

% Zona de influencia del obstáculo [a b]: CERCA = trapmf [0 0 a b],
% LEJOS = trapmf [a b 15 15]. Depende de la velocidad del controlador base:
%  - posición (hasta 2 m/s): el robot necesita empezar a esquivar antes.
%  - seguimiento (~0.3 m/s): una zona grande alejaría demasiado al robot de
%    la referencia, que pasa muy cerca del obstáculo.
fis = crear_obs(readfis('ControlBorroso.fis'), 'ControlBorrosoObs', [1 2]);
writeFIS(fis, 'ControlBorrosoObs');
fprintf('Controlador guardado en ControlBorrosoObs.fis (%d reglas)\n', numel(fis.Rules));

fisT = crear_obs(readfis('ControlBorroso_trayectoria.fis'), 'ControlBorrosoObs_trayectoria', [0.6 1.2]);
writeFIS(fisT, 'ControlBorrosoObs_trayectoria');
fprintf('Controlador guardado en ControlBorrosoObs_trayectoria.fis (%d reglas)\n', numel(fisT.Rules));

%% ---------------- FIGURAS ----------------
if ~exist('figuras', 'dir'), mkdir figuras; end
graficar(fis, 'figuras/v3');

%% ======================================================================
function fis = crear_obs(base, nombre, zona)
    % Controlador de la parte 1: se conservan sus entradas, salidas y
    % conjuntos borrosos, pero no sus reglas (se rehacen con 4 entradas).
    fis = mamfis('Name', nombre);              % min / max / min / max / centroid
    fis.Inputs  = base.Inputs;                 % E_d, E_theta
    fis.Outputs = base.Outputs;                % V, W

    %% ------------- ENTRADAS NUEVAS (apartado b) -------------
    % E_d_obs: distancia del robot al centro del obstáculo. Sólo interesa
    % distinguir si el obstáculo está lo bastante cerca como para influir.
    % El obstáculo es un círculo de radio r_obs = 0.3 m.
    fis = addInput(fis, [0 15], 'Name', 'E_d_obs');
    fis = addMF(fis, 'E_d_obs', 'trapmf', [0 0 zona],    'Name', 'CERCA');
    fis = addMF(fis, 'E_d_obs', 'trapmf', [zona 15 15],  'Name', 'LEJOS');

    % E_theta_obs: ángulo con el que el robot "ve" el obstáculo. Mismo
    % convenio que E_theta: positivo = obstáculo a la izquierda.
    %   NEG_GRANDE / POS_GRANDE : obstáculo a un lado (o detrás), no estorba
    %   NEG_PEQ / POS_PEQ       : obstáculo delante, ligeramente a un lado
    %   CERO                    : obstáculo justo delante
    % Igual que en E_theta, los trapecios extremos llegan a ±4 para cubrir
    % ±pi exacto (el .fis guarda pi redondeado).
    fis = addInput(fis, [-pi pi], 'Name', 'E_theta_obs');
    fis = addMF(fis, 'E_theta_obs', 'trapmf', [-4 -4 -1.2 -0.7],  'Name', 'NEG_GRANDE');
    fis = addMF(fis, 'E_theta_obs', 'trimf',  [-1.1 -0.5 0],      'Name', 'NEG_PEQ');
    fis = addMF(fis, 'E_theta_obs', 'trimf',  [-0.25 0 0.25],     'Name', 'CERO');
    fis = addMF(fis, 'E_theta_obs', 'trimf',  [0 0.5 1.1],        'Name', 'POS_PEQ');
    fis = addMF(fis, 'E_theta_obs', 'trapmf', [0.7 1.2 4 4],      'Name', 'POS_GRANDE');

    %% ------------- REGLAS (apartado c) -------------
    % Formato: [E_d E_theta E_d_obs E_theta_obs  V  W  peso  conector(1=AND)]
    % 0 = "none" (la entrada no interviene en la regla)
    % Índices E_d        : 1=CERO 2=PEQUENA 3=MEDIA 4=GRANDE
    % Índices E_theta(_obs): 1=NG 2=NP 3=CERO 4=PP 5=PG
    % Índices E_d_obs    : 1=CERCA 2=LEJOS
    % Índices V          : 1=CERO 2=LENTA 3=MEDIA 4=RAPIDA
    % Índices W          : 1=NG 2=NP 3=CERO 4=PP 5=PG
    %
    % Las reglas de la parte 1 se extraen del controlador base (tablas V y W).
    tablaV = zeros(4,5); tablaW = zeros(4,5);
    for r = base.Rules
        tablaV(r.Antecedent(1), r.Antecedent(2)) = r.Consequent(1);
        tablaW(r.Antecedent(1), r.Antecedent(2)) = r.Consequent(2);
    end

    reglas = [];
    % Grupo 1 (20 reglas): obstáculo LEJOS -> control de posición de la parte 1.
    for i = 1:4
        for j = 1:5
            reglas = [reglas; i j 2 0 tablaV(i,j) tablaW(i,j) 1 1]; %#ok<AGROW>
        end
    end

    % Grupo 2 (10 reglas): obstáculo CERCA pero A UN LADO.
    % Si el objetivo está hacia el lado libre, se gira hacia él como en la
    % parte 1. Si está hacia el lado del obstáculo, W = CERO: el robot sigue
    % recto, bordeándolo, hasta que el obstáculo queda LEJOS o detrás.
    %                 E_theta:  NG NP CE PP PG
    W_obs_der = [3 3 3 4 5];   % obstáculo a la derecha: no girar a la derecha
    W_obs_izq = [1 2 3 3 3];   % obstáculo a la izquierda: no girar a la izquierda
    for j = 1:5
        reglas = [reglas; 0 j 1 1 2 W_obs_der(j) 1 1]; %#ok<AGROW>
        reglas = [reglas; 0 j 1 5 2 W_obs_izq(j) 1 1]; %#ok<AGROW>
    end

    % Grupo 3 (7 reglas): obstáculo CERCA y DELANTE -> frenar y girar hacia
    % el lado contrario al obstáculo.
    reglas = [reglas;
              0 0 1 2  2 5 1 1;     % delante-derecha   -> girar a la izquierda
              0 0 1 4  2 1 1 1];    % delante-izquierda -> girar a la derecha
    % Justo delante: se rodea por la izquierda, salvo que el objetivo esté
    % claramente a la derecha (E_theta NEG_GRANDE). No se desempata con
    % E_theta NEG_PEQ: con el obstáculo ligeramente a la derecha
    % (E_theta_obs entre NEG_PEQ y CERO) la regla anterior pide girar a la
    % izquierda y ésta a la derecha, los centroides se anulan (W ~ 0) y el
    % robot acaba chocando de frente.
    W_frente = [1 5 5 5 5];
    for j = 1:5
        reglas = [reglas; 0 j 1 3 1 W_frente(j) 1 1]; %#ok<AGROW>
    end

    fis = addRule(fis, reglas);
end

function graficar(fis, prefijo)
    f = figure('Position', [100 100 1000 650], 'Visible', 'off');
    subplot(2,1,1); plotmf(fis, 'input', 3); title('E\_d\_obs'); xlim([0 4]);
    subplot(2,1,2); plotmf(fis, 'input', 4); title('E\_theta\_obs');
    exportgraphics(f, [prefijo '_funciones_pertenencia_obs.png'], 'Resolution', 150);

    % Superficies de W(E_d_obs, E_theta_obs) con el objetivo fijo, para ver
    % cómo el obstáculo modifica la salida del control de posición. Se evalúa
    % el FIS en una malla fina de la zona de interés (E_d_obs en [0, 3] m).
    [Do, To] = meshgrid(linspace(0, 3, 61), linspace(-pi, pi, 73));
    casosRef = {[5 0],    'W con objetivo delante (E\_d = 5, E\_theta = 0)';
                [5 -0.5], 'W con objetivo a la derecha (E\_d = 5, E\_theta = -0.5)'};
    f2 = figure('Position', [100 100 1100 450], 'Visible', 'off');
    for c = 1:2
        ref = casosRef{c,1};
        entradas = [repmat(ref, numel(Do), 1) Do(:) To(:)];
        salida = evalfis(fis, entradas);
        subplot(1,2,c);
        surf(Do, To, reshape(salida(:,2), size(Do)), 'EdgeAlpha', 0.15);
        xlabel('E\_d\_obs (m)'); ylabel('E\_theta\_obs (rad)'); zlabel('W (rad/s)');
        title(casosRef{c,2}); zlim([-1 1]); ylim([-pi pi]); view(-35, 35); colormap(parula);
    end
    exportgraphics(f2, [prefijo '_superficies_obs.png'], 'Resolution', 150);
end
