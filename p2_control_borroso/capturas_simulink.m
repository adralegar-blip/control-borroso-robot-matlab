%% Capturas de los esquemas de Simulink para la memoria
if ~exist('figuras', 'dir'), mkdir figuras; end
sistemas = {
    'PositionControl',                       'sim_PositionControl'
    'PositionControl/Controlador Borroso',   'sim_ControladorBorroso_interior'
    'PositionControl/Robot',                 'sim_Robot'
    'PositionControl/Position_errors',       'sim_Position_errors'
    'TrajectoryControl',                     'sim_TrajectoryControl'
};
load_system('PositionControl'); load_system('TrajectoryControl');
for k = 1:size(sistemas,1)
    print(['-s' sistemas{k,1}], '-dpng', '-r150', fullfile('figuras', [sistemas{k,2} '.png']));
end
close_system('PositionControl', 0); close_system('TrajectoryControl', 0);
