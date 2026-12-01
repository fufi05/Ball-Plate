# Revisión y estado de MIL: plataforma de balanceo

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
a alturas (no la conversión aún desconocida de servo a altura).

## Hallazgos de unidades, parámetros y signos

1. Los scripts previos usan una bola de 0.26 kg y `J=4.16e-5 kg m^2`,
   valores compatibles con una esfera **sólida** de radio 20 mm. El hardware
   informado tiene 2.7 g y es hueca. Para una cáscara esférica delgada,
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

Por eso el Jacobiano local altura-servo se deja como `NaN` en la inicialización,
en vez de inventar una calibración o presentar resultados comparativos falsos.
Los límites, dinámica y sensor provisionales están etiquetados en ese archivo
y deben sustituirse antes de cerrar el MIL cuantitativo.

## Siguiente ejecución MIL y toolbox

Tras medir la cinemática, llenar `p.actuator.height_jacobian_mm_per_deg` y
`p.actuator.servo_neutral_deg` en el archivo central. Después, construir el
bloque geométrico exacto (o reemplazar el Jacobiano por la solución no lineal
de las dos bielas), aplicar límites en los dos servos antes de mapear la
altura a inclinación y añadir la saturación/anti-windup vectorial.

El diseño y simulación de los diagramas requieren **MATLAB y Simulink**.
`Control System Toolbox` resulta necesario para las utilidades `ss`, `tf`,
`lqr/dlqr` y diseño clásico usadas en los scripts existentes o en una
implementación equivalente. `Simulink Control Design` es opcional para
linearización desde el modelo. `Simulink Coder`/`Embedded Coder` no son
necesarios para MIL; serían pertinentes en etapas de generación de código.
La cámara en MIL puede modelarse con bloques discretos/retardos de Simulink;
no se necesita Computer Vision Toolbox si sólo se modelan las señales de
medición.

En el entorno de esta revisión hay GNU Octave 8.4 y paquetes `control` y
`symbolic`, pero no MATLAB/Simulink. Se ejecutó la comprobación numérica de
la geometría con Octave. Los modelos `.slx` existentes no se pudieron
simular/modificar aquí. No se declaran validados el lazo cerrado, los
controladores, escenarios de trayectoria/perturbación, sensibilidades ni las
métricas de comparación.
