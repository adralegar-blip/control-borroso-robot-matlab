%% PRÁCTICA 2 - CONTROL BORROSO (I)
%  Apartado d) Controlador borroso ajustado para SEGUIMIENTO DE TRAYECTORIA
%  (ControlBorroso_trayectoria.fis)
%
%  Cambios respecto a ControlBorroso.fis (apartado a):
%   1. E_d: conjuntos más estrechos cerca de 0. La referencia se mueve a
%      0.25 m/s, por lo que el robot trabaja casi siempre con errores
%      pequeños (< 1 m) y necesita más resolución en esa zona.
%   2. V: para errores pequeños y bien orientado, el robot debe ir a una
%      velocidad parecida a la de la referencia (~0.25 m/s) y algo mayor si
%      se queda atrás. En el controlador original, con E_d PEQUEÑA la salida
%      era LENTA (0.4 m/s) y con E_d CERO casi 0, por lo que el robot iba "a
%      tirones" y con bastante retraso.
%   3. V con E_d CERO y bien orientado pasa a LENTA (en vez de CERO): el
%      objetivo no se detiene, así que el robot no debe frenar del todo al
%      alcanzarlo, sino acompañarlo.
%   4. W: conjuntos PEQ algo más suaves (centro en ±0.3 rad/s), próximos a la
%      velocidad angular de la referencia (±0.25 rad/s) para recorrer las
%      circunferencias sin oscilar.

clear; clc; close all;

fis = mamfis('Name', 'ControlBorroso_trayectoria');

%% ---------------- ENTRADAS ----------------
fis = addInput(fis, [0 15], 'Name', 'E_d');
fis = addMF(fis, 'E_d', 'trapmf', [0 0 0.05 0.25], 'Name', 'CERO');
fis = addMF(fis, 'E_d', 'trimf',  [0.05 0.3 0.8],  'Name', 'PEQUENA');
fis = addMF(fis, 'E_d', 'trimf',  [0.3 1 2.5],     'Name', 'MEDIA');
fis = addMF(fis, 'E_d', 'trapmf', [1 2.5 15 15],   'Name', 'GRANDE');

fis = addInput(fis, [-pi pi], 'Name', 'E_theta');
fis = addMF(fis, 'E_theta', 'trapmf', [-4 -4 -1.5 -0.6], 'Name', 'NEG_GRANDE');
fis = addMF(fis, 'E_theta', 'trimf',  [-1.2 -0.4 0],       'Name', 'NEG_PEQ');
fis = addMF(fis, 'E_theta', 'trimf',  [-0.2 0 0.2],        'Name', 'CERO');
fis = addMF(fis, 'E_theta', 'trimf',  [0 0.4 1.2],         'Name', 'POS_PEQ');
fis = addMF(fis, 'E_theta', 'trapmf', [0.6 1.5 4 4],     'Name', 'POS_GRANDE');

%% ---------------- SALIDAS ----------------
fis = addOutput(fis, [0 2], 'Name', 'V');
fis = addMF(fis, 'V', 'trimf', [0 0 0.15],     'Name', 'CERO');
fis = addMF(fis, 'V', 'trimf', [0.1 0.3 0.5],  'Name', 'LENTA');
fis = addMF(fis, 'V', 'trimf', [0.3 0.7 1.1],  'Name', 'MEDIA');
fis = addMF(fis, 'V', 'trimf', [1 2 2],        'Name', 'RAPIDA');

fis = addOutput(fis, [-1 1], 'Name', 'W');
fis = addMF(fis, 'W', 'trimf', [-1 -1 -0.4],   'Name', 'NEG_GRANDE');
fis = addMF(fis, 'W', 'trimf', [-0.6 -0.3 0],  'Name', 'NEG_PEQ');
fis = addMF(fis, 'W', 'trimf', [-0.1 0 0.1],   'Name', 'CERO');
fis = addMF(fis, 'W', 'trimf', [0 0.3 0.6],    'Name', 'POS_PEQ');
fis = addMF(fis, 'W', 'trimf', [0.4 1 1],      'Name', 'POS_GRANDE');

%% ---------------- REGLAS ----------------
% Tabla V (filas E_d, columnas E_theta):      Tabla W:
%            NG    NP    CE    PP    PG                NG  NP  CE  PP  PG
%  CERO     CERO  CERO  LENTA CERO  CERO      CERO     NP  NP  CE  PP  PP
%  PEQUENA  CERO  LENTA MEDIA LENTA CERO      resto    NG  NP  CE  PP  PG
%  MEDIA    CERO  MEDIA RAPID MEDIA CERO
%  GRANDE   LENTA MEDIA RAPID MEDIA LENTA
tablaV = [1 1 2 1 1;
          1 2 3 2 1;
          1 3 4 3 1;
          2 3 4 3 2];
tablaW = [2 2 3 4 4;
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

writeFIS(fis, 'ControlBorroso_trayectoria');
fprintf('Controlador guardado en ControlBorroso_trayectoria.fis (%d reglas)\n', numel(fis.Rules));

%% ---------------- FIGURAS ----------------
if ~exist('figuras', 'dir'), mkdir figuras; end
f = figure('Position', [100 100 1000 650], 'Visible', 'off');
subplot(2,2,1); plotmf(fis, 'input', 1);  title('E\_d'); xlim([0 4]);
subplot(2,2,2); plotmf(fis, 'input', 2);  title('E\_theta');
subplot(2,2,3); plotmf(fis, 'output', 1); title('V');
subplot(2,2,4); plotmf(fis, 'output', 2); title('W');
exportgraphics(f, 'figuras/v2_funciones_pertenencia.png', 'Resolution', 150);

opt = gensurfOptions('NumGridPoints', 41);
f2 = figure('Position', [100 100 1100 450], 'Visible', 'off');
opt.OutputIndex = 1; subplot(1,2,1); gensurf(fis, opt); title('Superficie V(E\_d, E\_theta)');
opt.OutputIndex = 2; subplot(1,2,2); gensurf(fis, opt); title('Superficie W(E\_d, E\_theta)');
exportgraphics(f2, 'figuras/v2_superficies.png', 'Resolution', 150);
