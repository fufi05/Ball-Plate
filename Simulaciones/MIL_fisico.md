# MIL físico de la plataforma de balanceo

## Estado actual y alcance

Se conservan los `.slx` de Nivel 1 sin cambios. El Nivel 1 legado acepta
inclinación ideal y sus resultados no incluyen actuadores físicos. El nuevo
conjunto versionado de funciones MATLAB es `run_ball_plate_physical_mil.m`
y los módulos `ball_plate_servo_ik.m`, `ball_plate_tilt_from_servos.m`,
`ball_plate_servo_step.m` y `ball_plate_ball_acceleration.m`.

El MIL físico está **bloqueado intencionalmente** por geometría y calibración
de la unidad que no están en las fuentes disponibles. El runner no sustituye
esos datos con dimensiones inferidas del CAD de referencia y no produce
métricas físicas hasta completar geometría y actuadores. La cámara equivalente
se modela en metros aunque su escala píxel-metro siga pendiente; el resultado
se marca provisional. Si la bola aún no está confirmada, se admite análisis
paramétrico con marca explícita, no resultados de planta final. En este
entorno hay GNU Octave 8.4, no MATLAB ni Simulink; por tanto no se generó ni simuló un `.slx`
nuevo. Los archivos `.slx` legados tampoco fueron ejecutados.

## Inventario y dependencias

| Recurso | Uso/observación |
|---|---|
| `ball_plate_mil_params.m` | Única inicialización del MIL; separa valores informados, datos del CAD de referencia, supuestos y NaN pendientes. |
| `ball_plate_ik_heights.m`, `ball_plate_tilt_from_heights.m` | Mapeo nominal de alturas y pendientes con XY de referencia constante; apropiado para el modelo de plano de Nivel 1, no para el cierre rígido finito de bielas. |
| `ball_plate_plate_rotation.m` | Orientación rígida que respeta `alpha=atan(a)`, `beta=atan(b)` y usa grados en la interfaz. |
| `ball_plate_servo_ik.m`, `ball_plate_servo_ik_saturated.m`, `ball_plate_tilt_from_servos.m` | Cierre geométrico exacto, proyección hacia la pose neutra si la inclinación es inalcanzable y solución FK no lineal. |
| `ball_plate_servo_step.m` | Primer orden discreto, zona muerta, límite de velocidad, límites de posición y ganancia/offset calibrables en coordenadas de servo. |
| `ball_plate_ball_acceleration.m` | Planta no lineal y ganancia linealizada pequeña, con masa, radio e inercia explícitos. |
| `ball_plate_camera_sample.m` | Retardo submuestra por interpolación, ruido y cuantización parametrizables en metros. |
| `ball_plate_physical_gains.m` | PID por colocación de polos usando la tau servo más lenta y LQR discreto con Jacobiano local medido, taus individuales y DARE iterativa. |
| `run_ball_plate_level1_mil.m`, `resultados_nivel1/` | Simulador/resultados legados de inclinación ideal; se mantienen sin sobrescribir. |
| `run_ball_plate_physical_mil.m` | Comparación física PID/LQR; se detiene con una lista explícita de geometría/actuador/sensor pendiente. Al habilitarse ejecuta regulación, círculo, empujón y barrido de masa/radio/retardo, guardando en `resultados_mil_fisico/`. |
| `ball_plate_comparacion.slx`, `ball_plate_control.slx`, `ball_plate_lazo_abierto.slx` | Modelos previos; no modificados. Los generadores `crear_*.m` necesitan MATLAB/Simulink. |

El código nuevo usa funciones básicas de MATLAB/Octave; no requiere
Control System Toolbox para las pruebas actuales ni para el DARE implementado
por iteración en el runner. La creación/ejecución del diagrama `.slx` sí
requiere MATLAB y Simulink. Computer Vision Toolbox no es necesario para
modelar una señal de sensor ya convertida a metros.

## Inspección del repositorio CAD de referencia

El ZIP `/home/felipe/Descargas/Ball-Balancing-Robot-main.zip` se leyó sin
alterarlo ni extraerlo sobre el proyecto. Contiene STEP AP242 de piezas
individuales (`Base`, `Bottom`, `Middle`, `Link1`, `Link2`, `top_panel`,
`top_ring`, `Camera_Mount`), un STL de placa y un paquete `3MF`. Los STEP
declaran milímetros. No se encontró un STEP de ensamblaje con transformaciones
comunes, juntas, ejes de servo y pose neutra de la unidad fotografiada.
El 3MF contiene objetos colocados para impresión en la cama, no un ensamblaje
cinemático; sus traslaciones son de fabricación, no transformaciones de montaje.

| Dato | Fuente/procedencia | Unidades | Confianza | Confirmación para la unidad |
|---|---|---:|---|---|
| Unidades de STEP | Declaraciones `SI_UNIT(.MILLI.,.METRE.)` | mm | Alta para piezas CAD | Sí; el CAD no es el conjunto físico |
| Orden triangular de referencia: punto 2 en `(+R,0)`, puntos 1/3 en `(-R/2,+/-sqrt(3)R/2)` | `robotKinematics.py`: `A2/B2` en +x, `A1/B1` en +y y `A3/B3` en -y | proporción; unidad del código no declarada | Alta para el orden que usa ese código | Sí; no asigna las ramas de la foto |
| Tres ramas/actuadores | `robotKinematics.py` resuelve `theta1..3`; BOM ofrece pack de 3 servos “20KG” y la calibración incluye `s1..s3` | — | Alta para el diseño del ZIP | Sí; difiere del dato de dos MG996R |
| `lp=7.125`, `lb=4.00`, `l1=6.20`, `l2=4.50` | Valores por defecto del código de cinemática; no declara unidades | unidad desconocida | Baja como cota dimensional; alta como literal del código | Sí; no se convierten en medidas del equipo |
| Envolvente Link1: Y de 0 a 75 | `Link1 v7.step`, rango de vértices | mm | Alta como envolvente de la pieza | Sí; no es longitud centro-a-centro |
| Ejes de agujeros de Link1 en `(x≈0.01482,y=30,52,60,z≈-2)`; radios STEP 2.6, 2.6 y 3.55 | Círculos coaxiales de `Link1 v7.step`; separaciones posibles entre ejes: 8, 22 y 30 mm | mm | Alta como geometría CAD; función de cada agujero incierta | Sí; medir qué agujeros llevan las rótulas |
| Ejes de agujeros Link2 en `(x=0,24,45,y≈0)`; radios/características 2.1/5.0 | `Link2 v9.step`; distancia entre ejes extremos = 45 mm si ambos extremos son los centros de rótula | mm | Alta como geometría CAD; selección funcional no identificada | Sí; medir el armado y ambos C-C |
| Envolvente de `Base v9.step` | Vértices X=[-78.477,74.124], Y=[-79.240,76.426], Z=[-6,30.236] | mm | Alta como caja de la pieza; no es marco global de ensamblaje | Sí |
| Malla `Bottom Plate Revised Holes R4.STL` | Caja de vértices 160×160×19; 14,304 triángulos, sin nombres de centros/ejes | mm | Alta como envolvente de la malla, no como referencias cinemáticas | Sí; cotejar en la unidad |
| Radio de característica 71.25 | Vector/círculo de `top_panel v5.step`; no es un centro de unión identificado | mm | Alta como característica CAD, baja como radio cinemático | Sí |
| R=78.821 mm, brazo=44.46 mm, biela=73.83 mm | Valores informados para este proyecto; no se localizaron como conjunto cinemático equivalente en el ZIP | mm | Media como dato comunicado; no medido aquí | Sí; medir las dos ramas, cada cota y centros de rótulas |
| Centro-a-centro real de cada biela | No hay asignación inequívoca de agujeros/ensamble y la unidad física no coincide necesariamente con el CAD | mm | Desconocida | Sí; medir directamente entre centros de las rótulas en ambas ramas |
| Coordenadas de pivotes/ejes y pose neutra del equipo | No están en el CAD ensamblado | m en parámetros MIL | Desconocida; se deja `NaN` | Sí |
| Masa 2.7 g, radio 20 mm, bola hueca | Valores previos comunicados, no verificados para la bola final | kg, m | Pendiente | Sí; pesar, medir y medir/inferir justificadamente la inercia |
| Retardo 20 ms y cámara 55–60 fps | Requisitos comunicados para la unidad | s, Hz | Nominal, no medido aquí | Medir retardo/FPS de extremo a extremo |
| Escala cámara-píxel a metros | No aparece en `camera.json` del ZIP (está vacío); no hay calibración válida para esta unidad | m/píxel | Desconocida | Sí |
| Ruido y cuantización cámara en `p.camera` | Suposiciones de Nivel 1 | m | Baja/provisional | Sí; calibrar con imagen estática y patrón |

El ZIP describe un mecanismo de **tres ramas**, mientras el requisito de este
MIL indica **dos servos MG996R y una unión fija**. La foto muestra el plato,
un soporte oscuro trasero, piezas/bielas claras y un servo frontal; la
perspectiva no determina qué soporte es fijo, qué ramas son accionadas ni
qué dirección corresponde a +y o -y. No se midieron dimensiones desde la
foto. El STL no conserva nombres de agujeros, ejes ni marcos de ensamblaje.
Por estas diferencias, el orden del código del ZIP confirma la convención
del diseño de referencia, pero **no confirma** la orientación de la unidad.

La cámara del código de referencia usa un límite de duración de cuadro de
8333 us (aprox. 120 Hz) y el README describe visión en torno a 50 Hz; esto
tampoco es evidencia de la cámara ni del lazo de la unidad actual. El JSON de
calibración del ZIP es de tres servos con límites 10–100 y offsets distintos;
no se copia a los dos MG996R del presente trabajo.
La bola azul de la foto se usa sólo como referencia visual; no se toma su
masa, radio o distribución de masa como propiedades de la bola final.

## Marcos y geometría parametrizada

- **Base B:** origen en el circuncentro de la geometría triangular en el plano
  de base; +z hacia arriba. +x apunta hacia la unión fija candidata y +y
  completa el marco dextrógiro.
- **Plataforma P:** origen en el circuncentro de las uniones superiores en
  neutro; en neutro, ejes paralelos a B. La orientación inclinada se obtiene
  con `ball_plate_plate_rotation`.
- **Servo S_i:** origen en el centro del eje del servo, eje z_S sobre el eje
  medido y x_S sobre el vector del brazo en neutro; y_S=z_S×x_S.
- **Punto fijo:** `geometry.fixed_joint_base_m` y su coordenada local
  `geometry.fixed_joint_platform_m`.
- **Biela inferior/superior:** centro de eje de servo más brazo rotado y centro
  de la rótula superior solidaria a P, respectivamente. Sus coordenadas,
  eje, vector de brazo y distancia C-C son parámetros NaN hasta medición.

En el archivo central los valores que no se extraen de CAD se dejan de forma
explícita como `NaN`: fijo base/plataforma
`geometry.fixed_joint_base_m`/`fixed_joint_platform_m`, uniones móviles
`geometry.moving_joints_platform_m`, ejes de servo
`actuator.servo_pivot_base_m` y `servo_axis_base`, brazo neutro
`servo_arm_vector_neutral_m`, centros inferiores/superiores de biela
(pivote más brazo / unión móvil transformada) y
`rod_length_center_to_center_m`. También son pendientes los ángulos neutros,
límites mecánicos y la calibración comando-servo de cada rama. Ninguno de esos
vectores se completa a partir de la foto.

El solver transforma cada rótula superior desde P a B y resuelve
`norm(P_superior - P_extremo_brazo(theta)) = longitud_biela` de forma analítica
para ambas ramas trigonométricas; selecciona la rama más próxima al neutro,
informa límites, residuo y singularidad. La FK resuelve numéricamente las dos
ecuaciones de cierre para `[alpha,beta]`. La saturación por límites de comando
se aplica en las coordenadas de servo antes de calcular la inclinación
realizable. Si la pose solicitada no cierra geométricamente, el comando se
proyecta por búsqueda hacia el neutro. El anti-windup usa la diferencia entre
inclinación pedida y la recuperada desde el comando de servo saturado por FK
exacta; también se guarda la diferencia de comandos de servo.

La conversión previa de alturas satisface, para puntos XY nominales fijos y
`z=a*x+b*y+c`:

```
d1 = -3R/2*tan(alpha) + sqrt(3)R/2*tan(beta)
d2 = -3R/2*tan(alpha) - sqrt(3)R/2*tan(beta)
```

Es consistente con la orientación triangular del código de referencia, pero
no es una cinemática servo-biela ni una transformación rígida exacta a grandes
ángulos si las uniones XY rotan con la plataforma. Se conserva para Nivel 1;
el nuevo cierre de bielas usa pose rígida. Las entradas/salidas angulares son
grados; se usan `sind/cosd/tand/atand` explícitamente. Para el balón,
`xdd=-c*g*sin(alpha)` y `ydd=-c*g*sin(beta)` bajo rodadura ideal, con
`c=1/(1+J/(m*r^2))`. La hipótesis de cáscara delgada da `J=2/3*m*r^2` y
`c=3/5`, pero no se impone para la bola final.

## Identificación y parámetros pendientes

`ball_plate_mil_params.m` mantiene la masa/radio comunicados como valores
paramétricos no confirmados (`p.ball.confirmed=false`), inercia sustituible,
geometría física faltante como `NaN`, y parámetros de cámara/servo con estado
provisional. La escala `camera.pixel_to_m` puede permanecer `NaN`: el sensor
de simulación opera directamente en metros mediante ruido/cuantización
equivalente y marca `camera.confirmed=false`. Al completar datos, actualizar
los indicadores `geometry.confirmed`, `actuator.confirmed`,
`camera.confirmed` y `ball.confirmed`; las cuatro columnas de estado aparecen
en el CSV. No existe un rango universal de PWM/ángulo MG996R: se requieren
calibraciones individuales.

1. **Geometría en pose neutra:** colocar y desenergizar de forma segura el
   mecanismo; definir B con una marca +x hacia el apoyo fijo. Medir con
   calibre el centro 3D del apoyo fijo, centro del eje de cada servo, ejes de
   giro, dirección y longitud del brazo desde eje a centro de rótula, centros
   superior/inferior de cada biela, C-C de ambas bielas y centros de las dos
   rótulas móviles en P. Registrar coordenadas respecto al centro de base,
   altura, identificación de agujero y tolerancia. Obtener foto ortogonal
   superior con +x/+y marcados, foto lateral alineada a +x, foto lateral
   alineada a +y y primeros planos de los tres apoyos. No usar foto en
   perspectiva para medir.
2. **MG996R individual:** con alimentación y topes seguros, barrer comando
   pequeño desde neutro en ambos sentidos; registrar PWM real, ángulo medido,
   posición de salida y tiempo con carga representativa. Del registro estimar
   offset/ganancia, límites mecánicos seguros, zona muerta, tasa máxima y
   constante de tiempo de primer orden. Repetir para cada servo y dirección;
   nunca mandar 0–180° por defecto ni asumir el rango de otro ejemplar.
3. **Bola final:** pesar con balanza, medir diámetro en varios ejes y
   establecer `J` por construcción/material documentados o ensayo pendular
   apropiado. Configurar `mass_kg`, `radius_m`, `inertia_kgm2` y marcar
   confirmada sólo entonces.
4. **Cámara:** medir m/píxel sobre el plano del plato en posición central y
   bordes, tasa de cuadros procesados, latencia captura→medición→control y
   ruido/cuantización de posición en una secuencia estática. 20 ms y
   57.5 fps son sólo nominales.
5. **Empujón:** medir fuerza con dinamómetro y tiempo con registro; mientras
   tanto se mantiene el impulso de simulación provisional de
   `[1,-0.7] mN` por 50 ms, común a PID y LQR.

## Control, escenarios y límites de los resultados

El runner físico contiene dos alternativas nuevas para la planta servo–bola:

- PID tipo PD+I con derivada filtrada sobre posición medida, retardo de
  cámara parametrizado y anti-windup realimentado desde el comando de servo
  realizable.
- LQR integral para el modelo linealizado que incluye la dinámica de primer
  orden de cada servo y el Jacobiano local inclinación-comando identificado,
  con observador de velocidad y extrapolación parcial del retardo.

Las ganancias físicas son valores de arranque en `p.physical`, no las
ganancias de Nivel 1. El PID inicia con la tau identificada más lenta y el
LQR usa el Jacobiano local evaluado por FK; ambos se deben resintonizar/
validar tras identificar geometría, servos y sensor. La comparación aplica
semilla fija, referencias, perturbación y condiciones idénticas a ambos
controladores. El barrido
paramétrico de masa, radio y retardo es ±25% en cada variable. Con bola sin
confirmar, la tabla añade `PARAMETRICA_NO_CONFIRMADA` y no se presenta como
respuesta de la planta final.

Cuando se habilite, el CSV incluye establecimiento, sobreimpulso, error
estacionario, IAE, ISE, RMS, inclinación de plato y ángulo/velocidad máximos
de **cada servo**. La inclinación del plato se informa por separado del ángulo
real de eje/servo. No se recomienda PID ni LQR para SIL todavía: faltan
geometría, constantes de servo y límites identificados. Sin calibración de escala cámara
el sensor se considera provisional y los resultados no representan la unidad.
La Raspberry Pi 5 puede ejecutar un lazo a 55–60 Hz si se mantiene la visión
ligera, pero hay que medir tiempo de peor caso y jitter,
separar alimentación de servos, compartir tierra, evitar bloqueos de cámara/
I2C y definir salida segura ante frames perdidos; Linux/Python no ofrece por
sí solo temporización dura.

## Validación ejecutada en este entorno

Comando ejecutado:

```sh
octave --quiet --no-gui --eval "addpath('Simulaciones'); report=validate_ball_plate_physical_mil();"
```

Resultado: pruebas correctas de convención de signo/grados, ida-vuelta del
mapeo nominal, normal del plano, cierre cinemático neutral, ida-vuelta IK/FK
de fixture (error máximo 0 grados), límites/saturación, zona muerta,
singularidad, bloqueo explícito de parámetros NaN y coincidencia lineal/no
lineal para escalones angulares pequeños (diferencia máxima de aceleración
`7.76e-7 m/s^2` para el fixture de propiedades). La síntesis del controlador
también pasó en el fixture: polos PID en semiplano izquierdo y radio espectral
LQR cerrado `0.9962`. **El fixture cinemático y
las propiedades usados en estas pruebas son sintéticos y sólo validan el
código; no representan la unidad.**

También se inspeccionó el diagnóstico del runner:

```sh
octave --quiet --no-gui --eval "addpath('Simulaciones'); run_ball_plate_physical_mil(false);"
```

Se detiene como se espera e informa que faltan centros 3D, ejes y brazos,
longitudes C-C, neutros/límites/calibración de servos. La escala de cámara y
propiedades de bola permanecen provisionales pero no bloquean la simulación;
sus estados se incluirán en el CSV. No se ejecutó el barrido ni se generaron
gráficas/resultados físicos. Las pruebas `.slx` quedan pendientes de MATLAB/
Simulink.

## Pasos en MATLAB/Simulink

1. Completar en `ball_plate_mil_params.m` sólo geometría/actuador medidos o
   calibrados y sus estados de confirmación; conservar NaN si no se conocen.
   La cámara puede quedar provisional en metros, y la bola no confirmada sólo
   puede producir resultados rotulados paramétricos.
2. Ejecutar:

   ```matlab
   addpath('Simulaciones');
   validate_ball_plate_mil_geometry;
   validate_ball_plate_physical_mil;
   results = run_ball_plate_physical_mil(true);
   ```

3. Validar en pose neutra los residuos de cierre, límites y signo de cada
   actuador; comparar la salida física del runner con la planta implementada
   en bloques.
4. Crear/guardar el diagrama como `ball_plate_physical_mil_v1.slx`, sin
   sobrescribir los tres `.slx` legados. Separar subsistemas de controlador,
   IK, saturación/dinámica de servos, FK/plataforma, bola no lineal y sensor.
   Comparar señales y métricas de ambos modelos antes de aceptar MIL.
5. Ejecutar el mismo conjunto de casos y semillas en Simulink; registrar
   versión MATLAB, Simulink y toolboxes en el informe.

## Prompt para el siguiente entorno con Simulink

> Trabaja en `Simulaciones/` sin modificar ni sobrescribir los `.slx` legados.
> Lee `MIL_fisico.md`, `MIL_revision.md` y `ball_plate_mil_params.m`. Primero
> revisa que las coordenadas reales de ambos servos, ejes, brazos, rótulas y
> longitudes centro-a-centro, calibraciones MG996R, bola final y cámara estén
> medidas y completas; no reemplaces NaN con dimensiones del ZIP de
> referencia. Ejecuta las dos funciones `validate_ball_plate_*`. Sólo si
> pasan y geometría/servos no tienen NaN, crea
> `ball_plate_physical_mil_v1.slx` con
> subsistemas separados: PID PD+I derivada filtrada, LQR integral-observador
> con compensación parcial del retardo, IK exacta servo-biela, saturación y
> anti-windup en unidades de servo, primer orden/zona muerta/tasa del servo,
> FK rígida, bola no lineal/lineal y cámara discreta con retardo/ruido/
> cuantización. Usa interfaces de inclinación en grados y conversiones
> explícitas. Reproduce regulación desde cada condición inicial, círculo,
> empujón con la misma fuerza/duración y semilla, y barrido ±25% de masa,
> radio y retardo para ambos controladores; etiqueta los barridos como
> paramétricos mientras la bola no esté confirmada y registra el sensor como
> provisional si `camera.pixel_to_m` sigue NaN. Exporta tabla y gráficas
> en español con establecimiento, sobreimpulso, error estacionario, IAE,
> ISE, RMS, inclinación del plato y máximo de ángulo/velocidad para cada
> servo. Comprueba resultados y no recomiendes SIL si los límites/actuadores
> no están identificados. Entrega la lista de cambios, versiones y comando
> exacto de simulación.
