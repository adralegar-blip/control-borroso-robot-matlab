%% Capturas de la interfaz de la Fuzzy Logic Toolbox (editor clásico, como
%  en las Figuras 4-8 del enunciado). Requiere ejecutarse con pantalla
%  (no en modo -batch), porque captura las ventanas tal como se dibujan.
if ~exist('figuras', 'dir'), mkdir figuras; end
warning('off', 'all');

controladores = {'ControlBorroso', 'gui_v1'; 'ControlBorroso_trayectoria', 'gui_v2'};
for c = 1:size(controladores, 1)
    fis = readfis([controladores{c,1} '.fis']);
    p = controladores{c,2};

    % FIS Editor (Figura 5)
    fuzzy(fis);
    capturar(fullfile('figuras', [p '_fis_editor.png']));

    % Membership Function Editor (Figuras 6-7), una captura por variable
    vars = {'input',1,'E_d'; 'input',2,'E_theta'; 'output',1,'V'; 'output',2,'W'};
    for k = 1:size(vars,1)
        mfedit(fis);
        seleccionar_variable(vars{k,1}, vars{k,2});
        capturar(fullfile('figuras', sprintf('%s_mf_%s.png', p, vars{k,3})));
    end

    % Rule Editor (Figura 8)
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
