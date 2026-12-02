# Ball and Plate — paquete de trabajo MBD

**Estado: base reproducible de desarrollo; no certificación de las etapas MBD.** Preparado para adaptar la guía TCLab (EL5409, II semestre 2026) a la planta Ball and Plate. El repositorio de referencia es https://github.com/fufi05/Ball-Plate. Se pudo confirmar la existencia del repositorio y las carpetas `Simulaciones` y `report`, no recuperar su contenido interno. Aunque se confirmó la conexión GitHub, no se expusieron acciones de lectura del repositorio en esta sesión. No se recibieron registros CSV/MAT nuevos en el último mensaje. No se modificó el repositorio remoto ni la Raspberry.

## 1. Qué está comprobado y qué no

- Planta física según el chat: cámara inferior, Raspberry Pi, PCA9685, servos LFD-06 (izquierdo) y LDX-335MG (derecho), tres apoyos de los cuales uno fijo. Equilibrio ordenado 98°/80°. Centro (334,281) px. PID de mejor resultado: Kp=0.25, Ki=0.01, Kd=0.20; inversión experimental del eje X en actuación; saturación y velocidad de consigna adaptativas; histéresis e integral condicionada. La pelota llega a detenerse y resiste perturbaciones pequeñas; las fuertes pueden hacerla caer. Son hechos reportados, no métricas verificadas independientemente.
- Modelo: esfera ideal maciza, pendiente equivalente nominal 0.04 por unidad de control, retardo de servo de primer orden tau=0.10 s, amortiguamiento equivalente 0.12 1/s, radio virtual 4 cm. Estos últimos parámetros son SUPUESTOS de simulación, no parámetros medidos. No se conoce masa, radio real de bola/plato, geometría exacta, dinámica individual de servos, pendiente de equilibrio, acoplamiento, latencia y ruido cuantificados. La matriz de actuación supone el mapa geométrico con inversión X, sin otro intercambio no confirmado. El modelo no incluye cámara, filtro Kalman, PWM cuantizado, colisiones ni fuente limitada. El LQR recibe estados completos ideales, incluidos los estados angulares simulados; para implementación necesitaría observador/medición. Por tanto su comparación es preliminar.
- Discretización Euler a 20 ms (50 Hz) elegida para la simulación; no equivale a la tasa de cámara observada (~65 FPS) ni a un WCET medido. El controlador de campo usa dt variable; el SUT reproduce funcionalmente el algoritmo descrito, no garantiza igualdad con el último firmware Python, que no está adjunto. La captura histórica suministrada conserva valores de calibración anteriores y NO debe desplegarse.
- Se ejecutó simulación numérica en Python y prueba back-to-back de la versión C independiente en el host. No se ejecutó MATLAB/Simulink, Embedded Coder, MATLAB Coder ni procesador Raspberry Pi desde este entorno. No hay archivos SLX binarios: los crea el script `A9_crear_simulink.m` en una instalación de MATLAB real. La generación y prueba deben verificarse allí. No se ejecutaron SIL/PIL oficiales ni HIL. La guía TCLab excluye HIL de su alcance.

## 2. Modelo matemático y unidades

Estado `X=[x,y,vx,vy,qL,qR]` con posiciones en cm, velocidades en cm/s y ángulos relativos al equilibrio en grados. `q` son consignas angulares y `qL,qR` dentro del estado son ángulos físicos *simulados*. `u` es una acción normalizada, limitada por eje a [-1,1]. Matriz nominal de asignación `M = 16*[0.8660254,-1.5;0.8660254,1.5]`. La inversión X experimental está incorporada. Calibración de imagen `Mcm=[-0.01549304,-0.00461753;-0.00370618,0.01458169]`, `p=Mcm*(pixel-[334;281])`.

Se aproxima `q_real_dot = (q_cmd - q_real)/tau`, `p_dot=v`, `v_dot=(5/7)*g*s/sqrt(1+s'*s)-drag*v+d`, `s=H*inv(M)*q_real*slope`, `g=981 cm/s²`, `H=I`. El factor 5/7 supone rodadura sin deslizamiento de una esfera maciza ideal; no es un parámetro identificado. Linealización de la pendiente alrededor de cero reemplaza el denominador por 1. `bp_parametros.m` calcula A,B,Ad,Bd; la planta no es FOPDT térmica. Posee dinámica integradora; no copiar las reglas SIMC térmicas sin justificación.

PID: `e=r-p`, `u=Kp*e+Ki*I-Kd*v`; I condicionada al error y velocidad, limitada ±2, anti-windup por eje, reposo con histéresis, 10 muestras válidas, retorno a equilibrio en datos no válidos, saturación angular coordinada 8–16° y velocidad de consigna 90–165°/s. El LQR se diseña con pesos Q=diag(4,4,.35,.35,.001,.001), R=3I, referencia central (0,0), y emplea el mismo límite angular y velocidad; el diseño no garantiza estabilidad frente a todas las restricciones. Para una comparación estricta adicional, ambos deben compartir la misma lógica de arranque y pérdida de detección (en el banco actual LQR es realimentación ideal sin espera de 10 cuadros, decisión explícita para comparar su comportamiento nominal). No presentar el LQR como mejor en la planta real.

## 3. Secuencia de trabajo en MATLAB/Simulink

Abrir MATLAB, extraer el ZIP en una carpeta de trabajo y seleccionar la carpeta `BallPlate_MBD/matlab` como Current Folder. Ejecutar cada función de forma independiente:

| Paso guía | Archivo/comando | Evidencia que produce |
|---|---|---|
| 4–5 Modelado y linealización | `A1_A2_modelado` | PNG/FIG, matrices y polos |
| 6 Verificación | `A3_verificar_calibracion` | Gráfica de calibración y consignas nominales |
| 7–9 Identificación/validación | `A3_A6_datos` | Dos modelos ARX MIMO, gráficas de cada cruce y residuos; requiere datos reales |
| 10–12 Diseño de dos controladores y MIL | `A7_A8_MIL` | Comparativas PID/LQR y tabla de métricas |
| 13–14 SUT y modelo referenciado | `A9_crear_simulink` | Controller.slx, BP_Modelos.slx, BP_MIL.slx, BP_Test_SIL.slx |
| 11–12 MIL Simulink | `A10_ejecutar_simulink('MIL')` | Scopes, curvas y MAT |
| 15 Generación e inspección | `A9_generar_codigo` | Código C y cabeceras vía Embedded Coder |
| 16–18 SIL | `A10_ejecutar_simulink('SIL')` | Normal–SIL, residuos, Scopes y MAT |
| 19–23 PIL | `A11_generar_portable`, banco SSH descrito abajo, `A11_scope_PIL` | Ejecución C en Pi con planta simulada; gráficos y Scope de reproducción |
| 24 Planta física | `A12_validar_fisico('ruta/al/diagnostico.csv')` | Gráficas y métricas de registros físicos |

`bp_*.m` son funciones auxiliares; no abren gráficos por sí solas. Los modelos de prueba tendrán Scopes de estado, control y ángulos, con registro To Workspace. Controller.slx no contiene Scope porque es el SUT y la instrumentación queda deliberadamente fuera de su frontera. Las fuentes de referencia y perturbación, la planta y la visualización no pertenecen al SUT. En `BP_Modelos` abrir los Scopes de ambos modelos y ejecutar Run. El caso MIL en Simulink incluye una perturbación a 5 s y el estado inicial nominal; las demás pruebas se realizan desde el script A7_A8. La generación SIL usa Model Reference en modo Software-in-the-loop. Requiere Simulink Coder/Embedded Coder y compilador configurado; inspeccionar las advertencias de Model Advisor y Code Generation Advisor antes de generar código. Las ganancias están embebidas como constantes en el núcleo actual; si el profesor exige objetos Simulink.Parameter ExportedGlobal, adaptar el SUT y repetir MIL/SIL/PIL.

A3_A6 usa ARX de orden 2, MIMO con dos consignas y dos posiciones. Resamplea al periodo fijo, rechaza pérdidas de detección/huecos y falta de excitación. Usa los dos primeros puntos como condición inicial y simulación libre; conservar datos originales y no reajustar parámetros con validación. Comparar RMSE, MAE, sesgo y residuos; si el modelo es inestable/no representativo, no seleccionarlo. Los controladores actuales siguen usando el modelo físico nominal hasta identificar y seleccionar un modelo experimental adecuado y revisar el diseño. No se debe alegar que la selección del modelo nominal ya está respaldada experimentalmente.

## 4. Prueba portátil y gráficas (sin MATLAB)

En Ubuntu o Raspberry con Python 3, NumPy/SciPy/Matplotlib, GCC y SSH:

```bash
cd BallPlate_MBD
python3 -m venv .venv
source .venv/bin/activate
pip install numpy scipy matplotlib
python portable/verificar.py
```

Los resultados incluidos provienen de esa ejecución real en el host: cinco comparaciones nominales (dos condiciones iniciales, perturbación pequeña, perturbación fuerte y variación supuesta de la dinámica), gráficos y CSV, más dos comparaciones Python–C compilado. La prueba Python–C usa implementación C **escrita independientemente**, no código generado: es una prueba preliminar de equivalencia del algoritmo, no SIL formal de Simulink. `resumen_simulaciones.json` conserva métricas. El radio virtual no representa el borde real; cuando se excede, el modelo matemático continúa por conveniencia de análisis y no predice el movimiento de una pelota que cayó. Los tiempos medidos del proceso C son ida/vuelta con host, no WCET. Las unidades de los errores de equivalencia son las de cada canal.

### PIL en Raspberry Pi (planta en la PC)

Primero verificar `ssh usuario@IP` y `gcc --version` en la Pi. Con la planta simulada en PC, el banco envía estados al controlador compilado en Raspberry, recibe sus salidas y avanza un paso de la simulación en PC. **No controla servos, no toca GPIO y no requiere la cámara.**

```bash
python portable/verificar.py --pil gaboras@IP_DE_LA_PI --solo-pil
```

Esta variante utiliza C manual (preparación para PIL, no el C generado requerido por la guía). Para ejecutar fuente generada a partir del mismo núcleo MATLAB `bp_pid_core.m`, ejecutar primero `A11_generar_portable` en MATLAB con MATLAB Coder; revisar el encabezado generado. Luego:

```bash
bash portable/build_generated.sh
python portable/verificar.py --generated
python portable/verificar.py --pil gaboras@IP_DE_LA_PI --solo-pil --generated
```

La variante generada es un banco PIL personalizado, distinto del SIL/PIL Manager de Simulink y de la generación con Embedded Coder. El adaptador presupone la firma estándar del código generado, confirmar contra `bp_pid_core.h` si su versión difiere. Requiere que el C generado sea portable y compilable con gcc en ARM. No se ha ejecutado esta variante. La Raspberry real y el host ejecutarán el intercambio por SSH sin pretensión de tiempo real. Para visualizar los resultados PIL en un Scope, ejecutar `A11_scope_PIL('generado')` (o `'manual'` para C independiente), después de capturarlos. Este SLX reproduce resultados reales del banco PIL, no es por sí mismo la ejecución PIL.

## 5. Datos y requisitos pendientes

Poner los CSV físicos en `datos/`, conservar las capturas originales en `referencias/`. Ver `datos/LEEME.md` y `raspberry/LEEME.md`. Para completar la guía con rigor: recuperar datos originales del repositorio y la Raspberry, documentar geometría y alimentación, caracterizar ambos ejes y medir retardo, validar con ensayos independientes, seleccionar modelo y comparar estrategias con las mismas especificaciones, ejecutar MIL y SIL nativos, PIL sobre hardware, registrar la implementación real y justificar limitaciones. Establecer requisitos del proyecto (error, establecimiento, perturbación admisible, recorrido medido) antes de declarar cumplimiento. No sustituir la evidencia real faltante por resultados simulados. La decisión preliminar de conservar PID para el despliegue se basa en la evidencia física reportada; la selección definitiva por MIL depende de la validación del modelo.
