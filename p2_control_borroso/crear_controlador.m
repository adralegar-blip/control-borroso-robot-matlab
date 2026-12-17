%% PRÁCTICA 2 - CONTROL BORROSO (I)
%  Apartado a) Diseño del controlador borroso de posición (ControlBorroso.fis)
%
%  Equivale a lo que se hace con la interfaz "fuzzy" / fuzzyLogicDesigner:
%   - Sistema Mamdani, opciones por defecto (AND=min, OR=max, implicación=min,
%     agregación=max, desborrosificación=centroide).
%   - Entradas : E_d in [0,15] (m),  E_theta in [-pi,pi] (rad)
%   - Salidas  : V in [0,2] (m/s),   W in [-1,1] (rad/s)
%  El fichero generado se puede abrir con fuzzyLogicDesigner('ControlBorroso.fis')

clear; clc; close all;

fis = mamfis('Name', 'ControlBorroso');   % defaults: min / max / min / max / centroid

%% ---------------- ENTRADAS ----------------
% E_d : distancia al objetivo
fis = addInput(fis, [0 15], 'Name', 'E_d');
fis = addMF(fis, 'E_d', 'trapmf', [0 0 0.1 0.5],   'Name', 'CERO');
fis = addMF(fis, 'E_d', 'trimf',  [0.1 0.75 1.5],  'Name', 'PEQUENA');
fis = addMF(fis, 'E_d', 'trimf',  [0.75 2 4],      'Name', 'MEDIA');
fis = addMF(fis, 'E_d', 'trapmf', [2 4 15 15],     'Name', 'GRANDE');

% E_theta : error de orientación respecto al objetivo
% NOTA: los trapecios extremos se prolongan hasta ±4 (fuera del rango).
% El .fis guarda pi redondeado, y si E_theta vale exactamente ±pi (objetivo
% justo detrás del robot) quedaría fuera del trapecio, no se activaría
% ninguna regla y el bloque daría V=1, W=0: el robot se alejaría en línea recta.
fis = addInput(fis, [-pi pi], 'Name', 'E_theta');
fis = addMF(fis, 'E_theta', 'trapmf', [-4 -4 -1.5 -0.6], 'Name', 'NEG_GRANDE');
fis = addMF(fis, 'E_theta', 'trimf',  [-1.2 -0.4 0],       'Name', 'NEG_PEQ');
fis = addMF(fis, 'E_theta', 'trimf',  [-0.25 0 0.25],      'Name', 'CERO');
fis = addMF(fis, 'E_theta', 'trimf',  [0 0.4 1.2],         'Name', 'POS_PEQ');
fis = addMF(fis, 'E_theta', 'trapmf', [0.6 1.5 4 4],     'Name', 'POS_GRANDE');

%% ---------------- SALIDAS ----------------
% V : velocidad lineal
fis = addOutput(fis, [0 2], 'Name', 'V');
fis = addMF(fis, 'V', 'trimf', [0 0 0.1],     'Name', 'CERO');
fis = addMF(fis, 'V', 'trimf', [0 0.4 0.8],   'Name', 'LENTA');
fis = addMF(fis, 'V', 'trimf', [0.5 1 1.5],   'Name', 'MEDIA');
fis = addMF(fis, 'V', 'trimf', [1.2 2 2],     'Name', 'RAPIDA');

% W : velocidad angular
fis = addOutput(fis, [-1 1], 'Name', 'W');
fis = addMF(fis, 'W', 'trimf', [-1 -1 -0.5],     'Name', 'NEG_GRANDE');
fis = addMF(fis, 'W', 'trimf', [-0.8 -0.4 0],    'Name', 'NEG_PEQ');
fis = addMF(fis, 'W', 'trimf', [-0.15 0 0.15],   'Name', 'CERO');
fis = addMF(fis, 'W', 'trimf', [0 0.4 0.8],      'Name', 'POS_PEQ');
fis = addMF(fis, 'W', 'trimf', [0.5 1 1],        'Name', 'POS_GRANDE');

%% ---------------- REGLAS ----------------
% Formato: [E_d  E_theta  V  W  peso  conector(1=AND)]
% Índices E_d    : 1=CERO 2=PEQUENA 3=MEDIA 4=GRANDE
% Índices E_theta: 1=NG 2=NP 3=CERO 4=PP 5=PG
% Índices V      : 1=CERO 2=LENTA 3=MEDIA 4=RAPIDA
% Índices W      : 1=NG 2=NP 3=CERO 4=PP 5=PG
%
% Tabla V (filas E_d, columnas E_theta):      Tabla W:
%            NG    NP    CE    PP    PG                NG  NP  CE  PP  PG
%  CERO     CERO  CERO  CERO  CERO  CERO      (todas)  NG  NP  CE  PP  PG
%  PEQUENA  CERO  LENTA LENTA LENTA CERO
%  MEDIA    CERO  LENTA MEDIA LENTA CERO
%  GRANDE   LENTA MEDIA RAPID MEDIA LENTA
%
% Idea: W corrige la orientación con el signo de E_theta; V es mayor cuanto
% más lejos está el objetivo y cuanto mejor orientado está el robot (si el
% objetivo queda "de lado" o detrás, el robot casi gira sobre sí mismo).

tablaV = [1 1 1 1 1;
          1 2 2 2 1;
          1 2 3 2 1;
          2 3 4 3 2];
tablaW = [1 2 3 4 5;
          1 2 3 4 5;
          1 2 3 4 5;
          1 2 3 4 5];

reglas = [];
for i = 1:4
    for j = 1:5
        reglas = [reglas; i j tablaV(i,j) tablaW(i,j) 1 1]; %#ok<AGROW>
    end
end
fis = addRule(fis, reglas);

%% ---------------- EXPORTAR ----------------
writeFIS(fis, 'ControlBorroso');           % -> ControlBorroso.fis
fprintf('Controlador guardado en ControlBorroso.fis (%d reglas)\n', numel(fis.Rules));

%% ---------------- FIGURAS ----------------
if ~exist('figuras', 'dir'), mkdir figuras; end
graficar_fis(fis, 'figuras/v1');

function graficar_fis(fis, prefijo)
    f = figure('Position', [100 100 1000 650], 'Visible', 'off');
    subplot(2,2,1); plotmf(fis, 'input', 1);  title('E\_d');
    subplot(2,2,2); plotmf(fis, 'input', 2);  title('E\_theta');
    subplot(2,2,3); plotmf(fis, 'output', 1); title('V');
    subplot(2,2,4); plotmf(fis, 'output', 2); title('W');
    exportgraphics(f, [prefijo '_funciones_pertenencia.png'], 'Resolution', 150);

    opt = gensurfOptions('NumGridPoints', 41);
    f2 = figure('Position', [100 100 1100 450], 'Visible', 'off');
    opt.OutputIndex = 1; subplot(1,2,1); gensurf(fis, opt); title('Superficie V(E\_d, E\_theta)');
    opt.OutputIndex = 2; subplot(1,2,2); gensurf(fis, opt); title('Superficie W(E\_d, E\_theta)');
    exportgraphics(f2, [prefijo '_superficies.png'], 'Resolution', 150);
end
