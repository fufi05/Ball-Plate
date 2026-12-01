# Revisión histórica de Nivel 1: plataforma de balanceo

> **Estado físico vigente:** el análisis del ZIP CAD, parámetros NaN,
> cinemática exacta genérica, runner y validación están en
> [MIL_fisico.md](./MIL_fisico.md). El contenido de esta nota describe Nivel 1
> (inclinación ideal), no el MIL físico; sus resultados no incluyen actuadores.

## Inventario reutilizado

La carpeta `Simulaciones/` ya contiene:

| Recurso | Qué aporta | Qué no representa |
|---|---|---|
| `ball_plate_lazo_abierto.slx` | Modelo inicial de ejes x/y, servos transferenciales y bloques MATLAB Function | No contiene la cinemática real de tres uniones; su S-Function no permite verificar el interior desde el archivo |
| `ball_plate_comparacion.slx` | Comparación de plantas lineal y no lineal por eje | Entrada virtual en grados; no tiene la cámara ni el mecanismo Stewart |
| `ball_plate_control.slx` | PID 2-DOF por eje con anti-windup | No compara PID/LQR y limita la salida virtual antes de cualquier mapeo a servos |
| `crear_ball_plate.m`, `crear_control_ball_plate.m` | Generadores programáticos de los dos últimos modelos | Sus supuestos y parámetros no corresponden a la configuración física declarada |
| `ball_plate_params.m`, `init_ball_plate.m` | Intentos previos de centralizar parámetros/modelos | Contienen parámetros incompatibles y variables no definidas; no deben ser la fuente del nuevo MIL |

Se conservan los modelos existentes, sin sobrescribirlos. El nuevo punto de
partida centralizado es `ball_plate_mil_params.m`; la comprobación ejecutable
de geometría es `validate_ball_plate_mil_geometry.m`. `ball_plate_ik_heights.m`
y `ball_plate_tilt_from_heights.m` implementan ambos sentidos de inclinación
a alturas nominales (no la conversión aún desconocida de servo a altura).

## Hallazgos de unidades, parámetros y signos

1. Los scripts previos usan una bola de 0.26 kg y `J=4.16e-5 kg m^2`,
   valores compatibles con una esfera **sólida** de radio 20 mm. Los valores
   anteriores de 2.7 g, radio 20 mm y bola hueca se comunicaron, pero no se
   confirmaron para la bola final. Para una cáscara esférica delgada,
   `J=(2/3) m r^2`, por lo que `1/(1+J/(mr^2))=3/5`, no `5/7`. La masa se
   cancela en el modelo ideal de rodadura, aunque sí importa en pérdidas,
   deslizamiento y el empujón.
2. `ball_plate_params.m` usa `Lx/Ly=134/168 mm`, brazo `rM=24.5 mm` y entrada
   angular conceptual. Son datos de otro modelo. Sus ganancias `Gx/Gy`
   están en aceleración por radián, mientras los comentarios generales dicen
   grados; no se debe conectar directamente un comando en grados sin `pi/180`.
3. `init_ball_plate.m` referencia `rM`, `Lx`, `Ly`, `Kb`, `taus` y `Ks` sin
   asignarlos localmente. Tampoco es coherente con la dinámica de los modelos
   que define. No se usa para la nueva configuración.
4. El modelo previo de servo es de primer orden, pero `tau` no es un retardo
   puro. `tau_x=0.187` s aparece en un archivo como “retardo”; la cámara,
   en cambio, sí requiere un retardo de transporte separado (20 ms nominal).
5. Convención usada aquí: `z=ax+by+c`, `alpha=atan(a)`, `beta=atan(b)`.
   Con la unión fija en `(R,0)` y alturas móviles `d1` en el punto con `+y`,
   `d2` en el punto con `-y`:

   ```
   a = -(d1+d2)/(3R)
   b =  (d1-d2)/(sqrt(3)R)
   d1 = -3R/2*tan(alpha) + sqrt(3)R/2*tan(beta)
   d2 = -3R/2*tan(alpha) - sqrt(3)R/2*tan(beta)
   ```

   La relación proporcionada es geométricamente consistente bajo este orden
   de uniones. La ganancia en altura para `alpha` frente a `beta` difiere por
   `sqrt(3)`. Para `z` creciente hacia `+x/+y`, la aceleración de rodadura
   apunta cuesta abajo: `xdd=-c*g*sin(alpha)`, `ydd=-c*g*sin(beta)`.
   La validación programática prueba el mapeo de ida y vuelta y el signo/
   factor pequeño-angular.
6. La planta legada usa una conversión aproximada de servo a inclinación por
   `rM/L`. No es la cinemática inversa de la plataforma especificada.

## Dato físico que falta; límite de lo validable

Los valores `R`, brazo y biela no determinan por sí solos el ángulo de servo
que produce una altura. Faltan, como mínimo:

- coordenadas/orientación de los ejes de los servos respecto al centro y a las
  uniones móviles;
- punto de anclaje de cada biela en la plataforma y altura/plano de referencia;
- ángulos de neutro, offsets y sentido positivo de cada servo;
- recorrido y velocidad medidos bajo carga, zona muerta e identificación de
  la constante de tiempo;
- resolución/FOV/distancia de cámara para derivar ruido y cuantización en
  metros.

La versión física actual deja la geometría 3D del equipo como `NaN` y añade
los solvers genéricos de cierre exacto; ver `MIL_fisico.md`. No se inventan
calibraciones ni se presentan resultados comparativos físicos.

## Siguiente ejecución MIL y toolbox

Tras medir la cinemática, llenar los campos de geometría/calibración de
`ball_plate_mil_params.m`, ejecutar las validaciones y cotejar el runner
`run_ball_plate_physical_mil.m` con el modelo Simulink nuevo. Los pasos se
enumeran en `MIL_fisico.md`.

El diseño y simulación de los diagramas requieren **MATLAB y Simulink**.
`Control System Toolbox` resulta necesario para las utilidades `ss`, `tf`,
`lqr/dlqr` y diseño clásico usadas en los scripts existentes o en una
implementación equivalente. `Simulink Control Design` es opcional para
linearización desde el modelo. `Simulink Coder`/`Embedded Coder` no son
necesarios para MIL; serían pertinentes en etapas de generación de código.
La cámara en MIL puede modelarse con bloques discretos/retardos de Simulink;
no se necesita Computer Vision Toolbox si sólo se modelan las señales de
medición.

## Nivel 1: MIL de control con inclinación ideal

`run_ball_plate_level1_mil.m` ejecuta la primera etapa sin esperar la geometría
de los servos:

```matlab
addpath('Simulaciones')
results = run_ball_plate_level1_mil;
```

También se puede ejecutar con `false` para omitir las gráficas. El simulador
muestreado aplica cada inclinación en grados como entrada ideal a la dinámica
no lineal de la bola; la cámara se muestrea a 57.5 fps con retardo, ruido y
cuantización configurables. Implementa PID con derivada filtrada sobre la
medición y LQR con integral y observador de velocidad que extrapola la
medición retrasada. El barrido incluye tres condiciones iniciales, círculo,
empujón provisional de 1 mN por 50 ms y 27 combinaciones de masa/radio/retardo
(cada combinación probada con ambos controladores).

La ejecución guarda los resultados en `Simulaciones/resultados_nivel1/`:
`metricas_nivel1.csv`, `datos_nivel1.mat`, `posiciones_nivel1.png`,
`inclinacion_virtual_nivel1.png` y `respuesta_lineal_no_lineal.png`. Las
gráficas, títulos, escenarios y encabezados del CSV están en español.
Las métricas disponibles son establecimiento (sólo regulación/perturbación),
sobreimpulso de regulación, error estacionario, IAE, ISE, RMS/máximo de error
y esfuerzo virtual (inclinación máxima y tasa máxima de cambio).

Resultados del barrido nominal (`x0=[0.04,0] m`, semilla fija; valores
provisionales):

| Escenario | Control | Establecimiento (s) | IAE (m·s) | ISE (m²·s) | Error RMS (m) | Máx. tilt virtual (°) | Máx. tasa virtual (°/s) |
|---|---:|---:|---:|---:|---:|---:|---:|
| Regulación | PID | 5.97 | 0.0472 | 0.000801 | 0.00816 | 2.28 | 84.2 |
| Regulación | LQR | 7.79 | 0.0806 | 0.001548 | 0.01135 | 0.67 | 2.90 |
| Círculo | PID | n/a | 0.1444 | 0.001763 | 0.01211 | 1.02 | 87.4 |
| Círculo | LQR | n/a | 0.0445 | 0.000431 | 0.00599 | 0.26 | 3.12 |
| Empujón | PID | 7.11 | 0.0061 | 0.000008 | 0.00082 | 1.12 | 82.7 |
| Empujón | LQR | 10.87 | 0.0216 | 0.000085 | 0.00266 | 0.22 | 2.77 |

Lectura preliminar: LQR sigue mejor el círculo y genera una señal virtual más
suave; PID regula y recupera el empujón más rápido en esta sintonía, pero su
derivada amplifica la cuantización/ruido. Estas tasas **no son velocidades de
servo**. No elegir todavía para SIL: falta introducir saturaciones y dinámica
del actuador real, confirmar el impulso/ruido de sensor y volver a ajustar
ambos controladores con esas limitaciones.

**Límites:** no se simulan servos, no hay saturación real en el espacio de
servos ni anti-windup activable en esta etapa; la acción integral no puede
acumularse por saturación virtual. La inclinación y su tasa son señales
virtuales, no ángulos ni velocidades de servo. La amplitud circular y el
empujón son provisionales. Con la cáscara ideal `J=(2/3)mr^2`, cambiar masa y
radio no cambia la aceleración de rodadura sin perturbación; la masa sí afecta
el efecto del empujón modelado como fuerza. La tasa de variación del radio no
altera la dinámica ideal mientras se conserve esa ley de inercia.

Esta primera etapa es un simulador MATLAB muestreado, no un diagrama `.slx`
nuevo. Se puede correr en MATLAB; se verificó la misma implementación en
Octave 8.4. Para la entrega final MBD habrá que trasladar/recrear sus bloques
en Simulink y cotejar resultados en MATLAB/Simulink.

En el entorno de esta revisión hay GNU Octave 8.4 y paquetes `control` y
`symbolic`, pero no MATLAB/Simulink. La geometría y los 64 casos del simulador
de nivel 1 se ejecutaron en Octave. Los modelos `.slx` previos no se pudieron
simular/modificar aquí; tampoco se ha validado la planta física servo-biela.

## Qué sigue

1. Recopilar las medidas y vistas ortogonales enumeradas en `MIL_fisico.md`;
   no copiar cotas del CAD de tres ramas a la unidad de dos servos.
2. Identificar con mediciones el neutro, límites y sentido de cada MG996R,
   tasa máxima bajo carga, zona muerta y constante de tiempo. Añadir esos
   límites en el espacio de servos, la saturación vectorial y anti-windup.
3. Calibrar cámara a metros/píxel y medir el retardo efectivo; sustituir las
   hipótesis de ruido/cuantiación y empujón por datos observados.
4. Repetir exactamente estos escenarios con ambas estrategias en la planta
   física MIL, agregar esfuerzo de servo real y recién entonces recomendar
   cuál pasa a SIL.

El runner físico se detiene con una lista explícita de parámetros faltantes.
No se ejecutó el barrido ni se generó un `.slx` nuevo en este entorno.
