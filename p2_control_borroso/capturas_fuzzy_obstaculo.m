%% Capturas de la interfaz de la Fuzzy Logic Toolbox para la parte 2
%  (ControlBorrosoObs.fis, Figuras 4 y 5 del enunciado de la parte 2). Requiere ejecutarse con pantalla
%  (no en modo -batch), porque captura las ventanas tal como se dibujan.
if ~exist('figuras', 'dir'), mkdir figuras; end
warning('off', 'all');

controladores = {'ControlBorrosoObs', 'gui_v3'};
for c = 1:size(controladores, 1)
    fis = readfis([controladores{c,1} '.fis']);
    p = controladores{c,2};

    % FIS Editor (Figura 4 de la parte 2)
    fuzzy(fis);
    capturar(fullfile('figuras', [p '_fis_editor.png']));

    % Membership Function Editor: entradas nuevas E_d_obs y E_theta_obs
    vars = {'input',3,'E_d_obs'; 'input',4,'E_theta_obs'};
    for k = 1:size(vars,1)
        mfedit(fis);
        seleccionar_variable(vars{k,1}, vars{k,2});
        capturar(fullfile('figuras', sprintf('%s_mf_%s.png', p, vars{k,3})));
    end

    % Rule Editor (Figura 5 de la parte 2)
    ruleedit(fis);
    capturar(fullfile('figuras', [p '_rule_editor.png']));
end

function seleccionar_variable(tipo, indice)
    % Equivale a hacer clic en el icono de la variable dentro del MF Editor
    drawnow; pause(2);
    set(groot, 'ShowHiddenHandles', 'on');
    f = findall(groot, 'Type', 'figure'); f = f(1);
    ax = findobj(f, 'Type', 'axes', 'Tag', tipo, 'UserData', indice);
    hijos = get(ax, 'Children');
    set(f, 'CurrentObject', hijos(end));
    figure(f);
    mfedit('#selectvar');
    set(groot, 'ShowHiddenHandles', 'off');
end

function capturar(fichero)
    % Las ventanas del editor clásico tienen HandleVisibility='off', por lo
    % que gcf no las devuelve: se buscan entre todas las figuras abiertas.
    drawnow; pause(3);
    figs = findall(groot, 'Type', 'figure');
    f = figs(1);                              % la más reciente
    fprintf('Capturando "%s" -> %s\n', f.Name, fichero);
    figure(f); drawnow; pause(2);
    frame = getframe(f);
    imwrite(frame.cdata, fichero);
    delete(figs);
end
