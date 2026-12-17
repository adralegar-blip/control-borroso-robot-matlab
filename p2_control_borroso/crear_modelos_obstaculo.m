%% PRÁCTICA 2 - CONTROL BORROSO (II)
%  Apartados d) y e): construcción de los modelos de Simulink con evitación
%  de obstáculos.
%
%   - EvitarObstaculo.slx           : esquema de la Figura 2 (refx, refy, obsx, obsy)
%   - EvitarObstaculoTrayectoria.slx: Figura 2 con refx, refy sustituidos por
%                                     Trajectory_generation (apartado e)
%
%  Ambos contienen los subsistemas Robot, Position_errors, Position_errors_obs
%  (el mismo subsistema de errores aplicado al obstáculo) y "Controlador
%  Borroso" con 4 entradas (Figura 3).
%
%  Requiere haber ejecutado antes crear_controlador_obstaculo.m.

clear; clc;
crear_modelo('EvitarObstaculo',           false, 'ControlBorrosoObs.fis');
crear_modelo('EvitarObstaculoTrayectoria', true,  'ControlBorrosoObs_trayectoria.fis');
disp('Modelos creados: EvitarObstaculo.slx y EvitarObstaculoTrayectoria.slx');

%% ======================================================================
function crear_modelo(mdl, conTrayectoria, ficheroFIS)
    if bdIsLoaded(mdl), close_system(mdl, 0); end
    if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end
    new_system(mdl);

    % Valores por defecto de los parámetros (se pueden sobrescribir desde script)
    init = ['if ~exist(''Ts'',''var''), Ts = 100e-3; end' newline ...
            'if ~exist(''x_ini'',''var''), x_ini = 0; end' newline ...
            'if ~exist(''y_ini'',''var''), y_ini = 0; end' newline ...
            'if ~exist(''theta_ini'',''var''), theta_ini = 0; end' newline ...
            'if ~exist(''dist_stop'',''var''), dist_stop = 0.1; end' newline];
    if conTrayectoria
        init = [init ...
            'if ~exist(''x_0'',''var''), x_0 = -2; end' newline ...
            'if ~exist(''y_0'',''var''), y_0 = -1; end' newline ...
            'if ~exist(''th_0'',''var''), th_0 = 0; end' newline ...
            'if ~exist(''t_fin_tray'',''var''), t_fin_tray = 87; end' newline ...
            'if ~exist(''obsx'',''var''), obsx = -1; end' newline ...
            'if ~exist(''obsy'',''var''), obsy = 1; end' newline];
    else
        init = [init ...
            'if ~exist(''refx'',''var''), refx = 5; end' newline ...
            'if ~exist(''refy'',''var''), refy = 5; end' newline ...
            'if ~exist(''obsx'',''var''), obsx = 2.5; end' newline ...
            'if ~exist(''obsy'',''var''), obsy = 2.5; end' newline];
    end
    set_param(mdl, 'InitFcn', init, ...
        'SolverType', 'Fixed-step', 'Solver', 'FixedStepAuto', ...
        'FixedStep', 'Ts', 'StopTime', ternario(conTrayectoria, '115', '60'), ...
        'ReturnWorkspaceOutputs', 'off', 'SaveTime', 'off', 'SaveOutput', 'off', ...
        'SignalLogging', 'off');

    crear_robot([mdl '/Robot'],                    [620 150 720 250]);
    crear_errores([mdl '/Position_errors'],        [250 150 350 250]);
    crear_errores([mdl '/Position_errors_obs'],    [250 400 350 500]);
    crear_control([mdl '/Controlador Borroso'],    [430 160 530 290], ficheroFIS);

    % ---------------- Referencias ----------------
    if conTrayectoria
        load_system('Trajectory_generator');
        add_block('Trajectory_generator/Trajectory_generation', ...
                  [mdl '/Trajectory_generation'], 'Position', [20 140 110 260]);
        refXsrc = 'Trajectory_generation/1';
        refYsrc = 'Trajectory_generation/2';
        close_system('Trajectory_generator', 0);
        % Registrar la referencia para poder dibujarla
        tw([mdl '/salida_xref'], [180 300 250 320]);
        tw([mdl '/salida_yref'], [180 340 250 360]);
        add_line(mdl, refXsrc, 'salida_xref/1', 'autorouting', 'on');
        add_line(mdl, refYsrc, 'salida_yref/1', 'autorouting', 'on');
    else
        add_block('simulink/Sources/Constant', [mdl '/refx'], 'Value', 'refx', 'Position', [40 150 90 170]);
        add_block('simulink/Sources/Constant', [mdl '/refy'], 'Value', 'refy', 'Position', [40 200 90 220]);
        refXsrc = 'refx/1';
        refYsrc = 'refy/1';
    end
    add_block('simulink/Sources/Constant', [mdl '/obsx'], 'Value', 'obsx', 'Position', [40 400 90 420]);
    add_block('simulink/Sources/Constant', [mdl '/obsy'], 'Value', 'obsy', 'Position', [40 450 90 470]);

    % Errores respecto a la referencia
    suma(mdl, 'SumX', [170 150 190 170]);  suma(mdl, 'SumY', [190 200 210 220]);
    add_line(mdl, refXsrc, 'SumX/1');
    add_line(mdl, refYsrc, 'SumY/1');
    add_line(mdl, 'SumX/1', 'Position_errors/1');
    add_line(mdl, 'SumY/1', 'Position_errors/2');

    % Errores respecto al obstáculo
    suma(mdl, 'SumXobs', [170 400 190 420]);  suma(mdl, 'SumYobs', [190 450 210 470]);
    add_line(mdl, 'obsx/1', 'SumXobs/1');
    add_line(mdl, 'obsy/1', 'SumYobs/1');
    add_line(mdl, 'SumXobs/1', 'Position_errors_obs/1');
    add_line(mdl, 'SumYobs/1', 'Position_errors_obs/2');

    add_line(mdl, 'Position_errors/1',     'Controlador Borroso/1');
    add_line(mdl, 'Position_errors/2',     'Controlador Borroso/2');
    add_line(mdl, 'Position_errors_obs/1', 'Controlador Borroso/3', 'autorouting', 'on');
    add_line(mdl, 'Position_errors_obs/2', 'Controlador Borroso/4', 'autorouting', 'on');
    add_line(mdl, 'Controlador Borroso/1', 'Robot/1');
    add_line(mdl, 'Controlador Borroso/2', 'Robot/2');

    % Realimentación (x, y, theta a ambos subsistemas de errores)
    add_line(mdl, 'Robot/1', 'SumX/2',    'autorouting', 'on');
    add_line(mdl, 'Robot/2', 'SumY/2',    'autorouting', 'on');
    add_line(mdl, 'Robot/3', 'Position_errors/3', 'autorouting', 'on');
    add_line(mdl, 'Robot/1', 'SumXobs/2', 'autorouting', 'on');
    add_line(mdl, 'Robot/2', 'SumYobs/2', 'autorouting', 'on');
    add_line(mdl, 'Robot/3', 'Position_errors_obs/3', 'autorouting', 'on');

    % ---------------- Sinks ----------------
    tw([mdl '/E_d'],          [400  40 460  60]);
    tw([mdl '/E_theta'],      [400  80 460 100]);
    tw([mdl '/E_d_obs'],      [400 540 460 560]);
    tw([mdl '/E_theta_obs'],  [400 580 460 600]);
    tw([mdl '/V'],            [620  40 680  60]);
    tw([mdl '/W'],            [620  80 680 100]);
    tw([mdl '/salida_x'],     [870 150 940 170]);
    tw([mdl '/salida_y'],     [870 200 940 220]);
    tw([mdl '/salida_theta'], [870 250 940 270]);
    add_line(mdl, 'Position_errors/1',     'E_d/1',         'autorouting', 'on');
    add_line(mdl, 'Position_errors/2',     'E_theta/1',     'autorouting', 'on');
    add_line(mdl, 'Position_errors_obs/1', 'E_d_obs/1',     'autorouting', 'on');
    add_line(mdl, 'Position_errors_obs/2', 'E_theta_obs/1', 'autorouting', 'on');
    add_line(mdl, 'Controlador Borroso/1', 'V/1',           'autorouting', 'on');
    add_line(mdl, 'Controlador Borroso/2', 'W/1',           'autorouting', 'on');
    add_line(mdl, 'Robot/1', 'salida_x/1',     'autorouting', 'on');
    add_line(mdl, 'Robot/2', 'salida_y/1',     'autorouting', 'on');
    add_line(mdl, 'Robot/3', 'salida_theta/1', 'autorouting', 'on');

    add_block('simulink/Sinks/XY Graph', [mdl '/XY Graph'], 'Position', [870 60 910 100]);
    add_line(mdl, 'Robot/1', 'XY Graph/1', 'autorouting', 'on');
    add_line(mdl, 'Robot/2', 'XY Graph/2', 'autorouting', 'on');

    % ---------------- Condición de parada ----------------
    % Igual que en la parte 1: E_d < dist_stop (y, con trayectoria, t >= t_fin_tray).
    add_block('simulink/Logic and Bit Operations/Compare To Constant', ...
              [mdl '/Llegada'], 'relop', '<', 'const', 'dist_stop', 'Position', [450 330 510 360]);
    add_block('simulink/Sinks/Stop Simulation', [mdl '/Stop'], 'Position', [650 330 680 360]);
    add_line(mdl, 'Position_errors/1', 'Llegada/1', 'autorouting', 'on');
    if conTrayectoria
        add_block('simulink/Sources/Clock', [mdl '/Clock'], 'Position', [380 380 400 400]);
        add_block('simulink/Logic and Bit Operations/Compare To Constant', ...
                  [mdl '/FinTrayectoria'], 'relop', '>=', 'const', 't_fin_tray', 'Position', [450 370 510 400]);
        add_block('simulink/Logic and Bit Operations/Logical Operator', [mdl '/AND'], ...
                  'Operator', 'AND', 'Position', [560 330 590 400]);
        add_line(mdl, 'Clock/1', 'FinTrayectoria/1');
        add_line(mdl, 'Llegada/1', 'AND/1', 'autorouting', 'on');
        add_line(mdl, 'FinTrayectoria/1', 'AND/2', 'autorouting', 'on');
        add_line(mdl, 'AND/1', 'Stop/1');
    else
        add_line(mdl, 'Llegada/1', 'Stop/1', 'autorouting', 'on');
    end

    save_system(mdl, [mdl '.slx']);
    close_system(mdl, 0);
end

%% ------------------- Subsistema Robot (igual que en la parte 1) -------------------
%  x_k = x_{k-1} + V_{k-1} Ts cos(theta_{k-1})
%  y_k = y_{k-1} + V_{k-1} Ts sin(theta_{k-1})
%  theta_k = theta_{k-1} + w_{k-1} Ts
function crear_robot(ss, pos)
    add_block('simulink/Ports & Subsystems/Subsystem', ss, 'Position', pos);
    Simulink.SubSystem.deleteContents(ss);
    add_block('simulink/Sources/In1',  [ss '/V'], 'Position', [20  40  50  55]);
    add_block('simulink/Sources/In1',  [ss '/w'], 'Position', [20 200  50 215]);
    integ = @(n, ic, p) add_block('simulink/Discrete/Discrete-Time Integrator', [ss '/' n], ...
        'IntegratorMethod', 'Integration: Forward Euler', 'gainval', '1', ...
        'InitialCondition', ic, 'SampleTime', 'Ts', 'Position', p);
    integ('Int_theta', 'theta_ini', [100 190 140 225]);
    integ('Int_x',     'x_ini',     [380  30 420  65]);
    integ('Int_y',     'y_ini',     [380 110 420 145]);
    add_block('simulink/Math Operations/Trigonometric Function', [ss '/cos'], 'Operator', 'cos', 'Position', [190 60 230 90]);
    add_block('simulink/Math Operations/Trigonometric Function', [ss '/sin'], 'Operator', 'sin', 'Position', [190 130 230 160]);
    add_block('simulink/Math Operations/Product', [ss '/Px'], 'Position', [290 30 320 65]);
    add_block('simulink/Math Operations/Product', [ss '/Py'], 'Position', [290 110 320 145]);
    add_block('simulink/Sinks/Out1', [ss '/x'],     'Position', [480 40 510 55]);
    add_block('simulink/Sinks/Out1', [ss '/y'],     'Position', [480 120 510 135]);
    add_block('simulink/Sinks/Out1', [ss '/theta'], 'Position', [480 200 510 215]);
    add_line(ss, 'w/1', 'Int_theta/1');
    add_line(ss, 'Int_theta/1', 'cos/1', 'autorouting', 'on');
    add_line(ss, 'Int_theta/1', 'sin/1', 'autorouting', 'on');
    add_line(ss, 'Int_theta/1', 'theta/1', 'autorouting', 'on');
    add_line(ss, 'V/1', 'Px/1', 'autorouting', 'on');
    add_line(ss, 'V/1', 'Py/1', 'autorouting', 'on');
    add_line(ss, 'cos/1', 'Px/2', 'autorouting', 'on');
    add_line(ss, 'sin/1', 'Py/2', 'autorouting', 'on');
    add_line(ss, 'Px/1', 'Int_x/1');
    add_line(ss, 'Py/1', 'Int_y/1');
    add_line(ss, 'Int_x/1', 'x/1');
    add_line(ss, 'Int_y/1', 'y/1');
end

%% --------------- Subsistema de errores (igual que Position_errors) ---------------
%  E_d     = sqrt(x_error^2 + y_error^2)
%  E_theta = atan2(y_error, x_error) - theta, normalizado a [-pi, pi]
%            mediante atan2(sin(a), cos(a))
function crear_errores(ss, pos)
    add_block('simulink/Ports & Subsystems/Subsystem', ss, 'Position', pos);
    Simulink.SubSystem.deleteContents(ss);
    add_block('simulink/Sources/In1', [ss '/x_error'], 'Position', [20  40 50  55]);
    add_block('simulink/Sources/In1', [ss '/y_error'], 'Position', [20 100 50 115]);
    add_block('simulink/Sources/In1', [ss '/theta'],   'Position', [20 200 50 215]);
    add_block('simulink/Math Operations/Math Function', [ss '/hypot'], 'Operator', 'hypot', 'Position', [150 30 200 70]);
    add_block('simulink/Math Operations/Trigonometric Function', [ss '/atan2'], 'Operator', 'atan2', 'Position', [150 100 200 140]);
    add_block('simulink/Math Operations/Sum', [ss '/Resta'], 'Inputs', '+-', 'Position', [250 110 270 150]);
    add_block('simulink/Math Operations/Trigonometric Function', [ss '/sinW'], 'Operator', 'sin', 'Position', [310 90 350 120]);
    add_block('simulink/Math Operations/Trigonometric Function', [ss '/cosW'], 'Operator', 'cos', 'Position', [310 150 350 180]);
    add_block('simulink/Math Operations/Trigonometric Function', [ss '/Normaliza'], 'Operator', 'atan2', 'Position', [400 110 450 160]);
    add_block('simulink/Sinks/Out1', [ss '/E_d'],     'Position', [500 40 530 55]);
    add_block('simulink/Sinks/Out1', [ss '/E_theta'], 'Position', [500 128 530 143]);
    add_line(ss, 'x_error/1', 'hypot/1', 'autorouting', 'on');
    add_line(ss, 'y_error/1', 'hypot/2', 'autorouting', 'on');
    add_line(ss, 'y_error/1', 'atan2/1', 'autorouting', 'on');   % atan2(y, x)
    add_line(ss, 'x_error/1', 'atan2/2', 'autorouting', 'on');
    add_line(ss, 'atan2/1', 'Resta/1', 'autorouting', 'on');
    add_line(ss, 'theta/1', 'Resta/2', 'autorouting', 'on');
    add_line(ss, 'Resta/1', 'sinW/1', 'autorouting', 'on');
    add_line(ss, 'Resta/1', 'cosW/1', 'autorouting', 'on');
    add_line(ss, 'sinW/1', 'Normaliza/1', 'autorouting', 'on');
    add_line(ss, 'cosW/1', 'Normaliza/2', 'autorouting', 'on');
    add_line(ss, 'hypot/1', 'E_d/1', 'autorouting', 'on');
    add_line(ss, 'Normaliza/1', 'E_theta/1', 'autorouting', 'on');
end

%% --------------- Subsistema Controlador Borroso de 4 entradas (Figura 3) ---------------
function crear_control(ss, pos, ficheroFIS)
    add_block('simulink/Ports & Subsystems/Subsystem', ss, 'Position', pos);
    Simulink.SubSystem.deleteContents(ss);
    nombres = {'E_d', 'E_theta', 'E_d_obs', 'E_theta_obs'};
    for k = 1:4
        add_block('simulink/Sources/In1', [ss '/' nombres{k}], 'Position', [20 20+60*k 50 35+60*k]);
    end
    add_block('simulink/Signal Routing/Mux', [ss '/Mux'], 'Inputs', '4', 'Position', [110 60 115 300]);
    load_system('fuzblock');
    add_block(sprintf('fuzblock/Fuzzy Logic \nController'), [ss '/Fuzzy Logic Controller'], ...
              'FIS', ['''' ficheroFIS ''''], 'Position', [170 150 250 210], ...
              'NoRuleFiredMessage', 'none', 'OutOfRangeInputValueMessage', 'none');
    add_block('simulink/Signal Routing/Demux', [ss '/Demux'], 'Outputs', '2', 'Position', [300 130 305 230]);
    add_block('simulink/Sinks/Out1', [ss '/V'], 'Position', [370 140 400 155]);
    add_block('simulink/Sinks/Out1', [ss '/W'], 'Position', [370 205 400 220]);
    for k = 1:4
        add_line(ss, [nombres{k} '/1'], sprintf('Mux/%d', k));
    end
    add_line(ss, 'Mux/1', 'Fuzzy Logic Controller/1');
    add_line(ss, 'Fuzzy Logic Controller/1', 'Demux/1');
    add_line(ss, 'Demux/1', 'V/1');
    add_line(ss, 'Demux/2', 'W/1');
end

function suma(mdl, nombre, pos)
    add_block('simulink/Math Operations/Sum', [mdl '/' nombre], 'Inputs', '+-', ...
              'IconShape', 'round', 'ShowName', 'off', 'Position', pos);
end

function tw(path, pos)
    add_block('simulink/Sinks/To Workspace', path, 'VariableName', get_nombre(path), ...
              'SaveFormat', 'Structure With Time', 'ShowName', 'off', 'Position', pos);
end

function n = get_nombre(path)
    k = strfind(path, '/'); n = path(k(end)+1:end);
end

function r = ternario(c, a, b)
    if c, r = a; else, r = b; end
end
