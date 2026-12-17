# Control borroso de un robot móvil (MATLAB / Simulink)

Prácticas de *Sistemas de Control Inteligente* (Grado en Matemáticas y Computación).

- **P2, control borroso.** Controladores **Mamdani** que llevan un robot diferencial a un punto, siguen una trayectoria y **esquivan obstáculos**. Se diseñan por código con la Fuzzy Logic Toolbox y se simulan en Simulink.
- **P1, red neuronal desde cero.** Un MLP para regresión escrito sin la Deep Learning Toolbox: retropropagación, regularización L2, partición 70/15/15 y barrido de hiperparámetros.

<p align="center">
  <img src="p2_control_borroso/figuras/obs_e_trayectoria_1.png" width="48%">
  <img src="p2_control_borroso/figuras/v1_superficies.png" width="48%">
</p>

## P2: control borroso

| Controlador | Entradas → salidas | Uso |
|---|---|---|
| `ControlBorroso.fis` | E_d, E_θ → V, W | Ir a un punto fijo |
| `ControlBorroso_Vcte.fis` | E_θ → W (V constante) | Primera etapa de diseño |
| `ControlBorroso_trayectoria.fis` | E_d, E_θ → V, W | Seguimiento de trayectoria, con conjuntos más finos cerca de 0 |
| `ControlBorrosoObs.fis` | E_d, E_θ, E_d_obs, E_θ_obs → V, W | Punto fijo con evitación de obstáculos |
| `ControlBorrosoObs_trayectoria.fis` | 4 entradas → V, W | Trayectoria con obstáculo |

Todos se generan con scripts reproducibles, sin la interfaz gráfica:

| Script | Qué hace |
|---|---|
| `crear_controlador*.m` | Define funciones de pertenencia y reglas, y guarda el `.fis` |
| `crear_modelos*.m` | Construye los modelos de Simulink por código |
| `prueba_V_constante.m`, `pruebas_posicion.m` | Pruebas con referencias aleatorias y casos límite |
| `seguimiento_trayectoria.m` | Compara el controlador de punto fijo con el ajustado para trayectoria |
| `evitar_obstaculo.m`, `obstaculo_trayectoria.m` | Evaluación de la evitación (colisión si el robot entra en un círculo de 0,3 m) |
| `capturas_*.m` | Exportan las figuras de `figuras/` |

Detalle de diseño: los trapecios extremos de E_θ se prolongan más allá de ±π. Si no, cuando el objetivo queda justo detrás del robot no se activa ninguna regla y el robot se aleja en línea recta.

**Requisitos:** MATLAB R2020a o posterior, Simulink y Fuzzy Logic Toolbox. Para regenerar `TrajectoryControl.slx` hace falta el bloque `Trajectory_generator.slx`, que proporciona la asignatura y no se incluye aquí. Los modelos ya generados sí están en el repositorio.

```matlab
cd p2_control_borroso
crear_controlador; pruebas_posicion; seguimiento_trayectoria
crear_controlador_obstaculo; evitar_obstaculo; obstaculo_trayectoria
```

## P1: MLP desde cero

`p1_mlp_desde_cero/mlp_regresion.m` entrena un perceptrón multicapa (10 neuronas `tansig`) sobre `simplefit_dataset`. Implementa a mano la propagación hacia delante, la retropropagación y la regularización L2. Sigue el MSE de validación en cada época y compara varias configuraciones de neuronas, tasa de aprendizaje, λ y activación.

## Autoría

Trabajo en pareja: Adrián (`adralegar-blip`) y su compañero de prácticas (coautor).
