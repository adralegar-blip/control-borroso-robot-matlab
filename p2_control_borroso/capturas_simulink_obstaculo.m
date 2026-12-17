%% Capturas de los esquemas de Simulink de la parte 2 para la memoria
if ~exist('figuras', 'dir'), mkdir figuras; end
sistemas = {
    'EvitarObstaculo',                           'sim_EvitarObstaculo'
    'EvitarObstaculo/Controlador Borroso',       'sim_ControladorBorrosoObs_interior'
    'EvitarObstaculoTrayectoria',                'sim_EvitarObstaculoTrayectoria'
};
load_system('EvitarObstaculo'); load_system('EvitarObstaculoTrayectoria');
for k = 1:size(sistemas,1)
    print(['-s' sistemas{k,1}], '-dpng', '-r150', fullfile('figuras', [sistemas{k,2} '.png']));
end
close_system('EvitarObstaculo', 0); close_system('EvitarObstaculoTrayectoria', 0);
