# Control de la planta Ball & Plate (Simulink)

Documento de diseño del lazo cerrado sobre el modelo reducido por ejes de `crear_ball_plate.m`.
Referencia del modelo: Lefrouni y Taibi (2024).

> **Estado:** diseño analítico. Los valores de ganancias están calculados a mano a partir de los parámetros;
> el modelo en lazo cerrado **aún debe simularse en MATLAB** para validarlos (ver sección 7).

---

## 1. Archivos

| Archivo | Función |
|---|---|
| `ball_plate_params.m` | Parámetros físicos y modelos en espacio de estados / TF (requiere Control System Toolbox). |
| `crear_ball_plate.m` | Genera `ball_plate_comparacion.slx`: lazo **abierto**, modelo lineal vs. no lineal. |
| `ball_plate_comparacion.slx` | Salida del script anterior. |
| `ball_plate_lazo_abierto.slx` | Modelo de lazo abierto (no inspeccionado: binario). |
| `crear_control_ball_plate.m` | **Nuevo.** Genera `ball_plate_control.slx`: lazo **cerrado** de dos ejes. |

Uso:

```matlab
crear_ball_plate;                 % si aún no existe ball_plate_comparacion.slx
mdl = crear_control_ball_plate;   % crea ball_plate_control.slx
out = sim(mdl);
figure; plot(out.pos_x); hold on; plot(out.pos_y); grid on
xlabel('t [s]'); ylabel('posición [m]'); legend('x','y')
figure; plot(out.u_x); hold on; plot(out.u_y); grid on
ylabel('comando de servo [grados]')
```

---

## 2. Planta por eje

Cada eje se modela como doble integrador alimentado por la dinámica del servo.

Bola rodando sin deslizar, plato inclinado un ángulo $\alpha$:

$$\ddot{x} = \frac{m_b g r_b^2}{m_b r_b^2 + J_b}\,\sin\alpha = g\,c\,\sin\alpha,\qquad c=\frac{m_b r_b^2}{m_b r_b^2+J_b}$$

El comando es el ángulo del motor $\theta$ (grados) y $\alpha \approx \theta\, r_M/L$. Servo de primer orden:

$$\tau_s\,\dot\theta_{real} = K_s\,u - \theta_{real}$$

**Planta linealizada** (entrada en grados, salida en metros):

$$P_x(s)=\frac{K_b\,K_s}{s^2(\tau_s s+1)},\qquad K_b = \frac{g\,c\,r_M}{L}\cdot\frac{\pi}{180}$$

### Valores numéricos

Con $m_b=0.26$ kg, $r_b=0.02$ m, $J_b=4.16\times10^{-5}$ kg·m², $r_M=0.0245$ m, $K_s=1$, $\tau_s=0.1$ s:

| Magnitud | Eje x ($L_x=0.134$) | Eje y ($L_y=0.168$) |
|---|---|---|
| $c$ | 5/7 ≈ 0.7143 | 5/7 ≈ 0.7143 |
| $H = g\,c\,r_M/L$ [m/s²·rad] | 1.2812 | 1.0219 |
| $K_b$ [m/s² por grado] | 0.022362 | 0.017835 |

El modelo no lineal del script añade: $\sin(\cdot)$, saturación de posición del servo ($\pm$`p.thmax` = 30°) y de velocidad ($\pm$`p.vmax` = 400 °/s).

---

## 3. Estructura del controlador

Un controlador **independiente por eje**, tipo **PID de 2 grados de libertad en forma I-PD**:

$$u = K_i\!\int (r - y)\,dt \;-\; K_p\,y \;-\; K_d\,\dot y_{filtrado}$$

- Integral sobre el error: elimina error estacionario ante perturbaciones constantes (plato desnivelado, offset de sensor).
- Proporcional y derivativo **sobre la medida** (`b = 0`, `c = 0`): sin “patada” en el escalón de referencia y sin ceros en lazo cerrado, por lo que la respuesta no tiene sobreimpulso.
- Filtro derivativo `N = 100` rad/s.
- Saturación de salida ±`p.thmax` con anti-windup por *clamping*.

Bloque usado: `PID Controller (2DOF)` (solo Simulink).

---

## 4. Diseño por colocación de polos

Ecuación característica del lazo cerrado (ignorando el filtro derivativo):

$$\tau_s s^4 + s^3 + K_bK_s K_d\, s^2 + K_bK_s K_p\, s + K_bK_s K_i = 0$$

Se imponen 4 polos reales iguales $\tau_s (s+a)^4$:

$$a=\frac{1}{4\tau_s},\quad K_d=\frac{6a^2\tau_s}{K_bK_s},\quad K_p=\frac{4a^3\tau_s}{K_bK_s},\quad K_i=\frac{a^4\tau_s}{K_bK_s}$$

Con $\tau_s=0.1$ s → $a = 2.5$ rad/s.

### Ganancias resultantes

| Ganancia | Eje x | Eje y | Unidades |
|---|---|---|---|
| $K_p$ | 279.5 | 350.4 | grados/m |
| $K_i$ | 174.7 | 219.0 | grados/(m·s) |
| $K_d$ | 167.7 | 210.3 | grados·s/m |

Comportamiento esperado (sin retardo ni saturación): sin sobreimpulso, tiempo de asentamiento al 2 % ≈ 2.8 s.

**Cómo sintonizar:** subir $a$ acelera la respuesta pero exige más comando y menos margen ante el retardo; el script usa $a=1/(4\tau_s)$, que es el máximo compatible con que el coeficiente de $s^3$ sea 1. Para otro $a$ hay que resolver con un polo adicional (no se puede fijar libremente con 3 ganancias).

---

## 5. Parámetros que condicionan el diseño

| Parámetro | Valor en el modelo | Observación |
|---|---|---|
| `p.taus` | 0.1 s | Provisional; **determina directamente las ganancias**. |
| `p.Ks` | 1 | Supuesto. |
| `p.thmax` | 30° | Límite relativo provisional. |
| `p.vmax` | 400 °/s | Provisional. |

**Inconsistencia detectada:** `ball_plate_params.m` usa `tau_x = 0.187` s (descrito como *retardo*) también como constante de tiempo del servo, y `Ksx = 0.1878`. El modelo Simulink usa `taus = 0.1` s y `Ks = 1`. Hay que decidir qué valores son los reales y **rediseñar** con ellos: un retardo puro no es lo mismo que una constante de tiempo.

---

## 6. Limitaciones

1. **Retardo no modelado.** Si 0.187 s es un retardo real del sensor/lazo, a $\omega\approx 2.5$ rad/s aporta ≈ 27° de pérdida de fase. Probablemente aceptable, pero debe verificarse; si el margen es bajo, reducir $a$ o añadir un bloque `Transport Delay` en la medida.
2. **Saturación.** Una referencia de 5 cm no debería acercarse a ±30°, pero referencias grandes saturarán el comando y el diseño lineal deja de ser válido.
3. **Modelo reducido:** sin acoplamiento entre ejes, sin rozamiento ni deslizamiento, sin cinemática de los tres servos y sin sensor IR (heredado de `crear_ball_plate.m`).
4. La bola real no mide posición en continuo: al integrar el sensor real habrá que discretizar el controlador.

---

## 7. Plan de validación

1. Ejecutar `crear_control_ball_plate` y `sim`; comprobar que `pos_x`, `pos_y` convergen a 0.05 m sin sobreimpulso.
2. Revisar `u_x`, `u_y`: deben quedar bien por debajo de 30°.
3. Cambiar `p.rx` en el Model Workspace (0.02, 0.1, 0.15 m) y observar cuándo aparece saturación.
4. Añadir retardo de 0.187 s en la medida y verificar estabilidad y sobreimpulso.
5. Perturbación: sumar un escalón de ±1° en el comando y comprobar que la integral lo rechaza.
6. (Con Control System Toolbox) linealizar el lazo y usar `margin` / `allmargin` para margen de fase y ganancia.
7. Cuando se identifique el servo real, actualizar `taus`, `Ks` y regenerar el modelo (las ganancias se recalculan en el script).

---

## 8. Siguientes pasos sugeridos

- Identificar el servo (MG996R u otro) para fijar `taus`, `Ks`, y límites reales.
- Pasar a discretización (tiempo de muestreo del sensor) y a trayectorias de referencia (círculo, ocho).
- Extender a la plataforma de tres servos con cinemática inversa.
