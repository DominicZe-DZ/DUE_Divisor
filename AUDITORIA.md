# Auditoría: cómo conseguir el mejor movimiento del divisor

Objetivo: **fluidez máxima del divisor sin perder el sincronismo con la regla X**, con la mesa
movida a mano (volante) o por el avance automático, que arranca y para de golpe.
Base: v3 (`88341f6`). Las cifras salen de `DUE_DIVISOR_Calculadora/test/comparativa.cpp`.

```
cd DUE_DIVISOR_Calculadora && g++ -std=c++17 -O2 -o comparativa test/comparativa.cpp && ./comparativa
```

---

## 0. Antes de nada: la calculadora helicoidal da un avance erróneo

`showHelicoidal()` calcula el avance con `π·d·tan β`. Para un helicoidal con β medido desde el
eje (el mismo β con el que el código calcula `mt = mn / cos β`) el avance es **`π·d / tan β`**.

| z = 30, mn = 2, β = 20° | Código | Correcto |
|---|---|---|
| Avance (mm/vuelta) | 73,01 | **551,12** |
| Grados por mm | 4,9308 | **0,6532** |
| Hélice que se tallaría | **70,0°** | 20,0° |
| Diámetro exterior | d + 2·mt = 68,107 | **d + 2·mn = 67,851** |

Las dos fórmulas no son coherentes entre sí. **No uses la calculadora para tallar** hasta
corregirla. Si ya has tallado alguna pieza con ella, la hélice habrá salido mal.

Relacionado: el teclado solo admite **2 decimales**, así que 0,6532 °/mm se queda en 0,65. Además,
abrir "1. Grados por mm" y pulsar OK trunca el valor exacto que dejó la calculadora. Con 0,65 la
hélice sale de 19,91° en lugar de 20°. Hacen falta 4 decimales para los grados/mm.

---

## 1. Cómo se mueve de verdad la mesa

Avances automáticos habituales en fresadoras (tipo Align AL-310 y sus clones):

- Motor de ~200 rpm con reductora sobre el husillo, **en lazo abierto**.
- Avance de trabajo hasta ~965 mm/min y retroceso rápido de ~1385 mm/min.
- Palanca de dirección (marcha, inversión, paro), botón de rápido y potenciómetro de velocidad.
  Los listados no mencionan arranque suave: la mesa pasa de 0 a la velocidad en lo que tardan en
  embalarse el motor y la mesa (decenas de ms).
- Al ser lazo abierto, la velocidad cae con la carga del corte, y a velocidad mínima puede llegar
  a calarse.
- Con el volante: tirones, paradas e inversiones.

El banco simula exactamente eso:
- **palanca:** escalón de velocidad, con τ = 15 ms;
- **rizado:** ±5 % de velocidad a 10 Hz;
- **carga:** caída del 15 % durante el corte;
- **rápido:** 1385 mm/min, y luego retroceso;
- **volante:** tirones, paradas e inversión;
- **regla:** ruido en el instante de los flancos.

Divisor de la simulación: micropaso 2, reducción 90 y un helicoidal real (z30, mn 2, β 20° →
0,6532 °/mm).

**Consecuencia:** en un escalón de la mesa, un PAP con aceleración limitada **no puede** seguir al
instante. Perder sincronismo un momento es inevitable. Lo que el algoritmo sí debe garantizar:

1. Recuperar en el **mínimo tiempo** que permita el motor.
2. **No pedir al motor más de lo que da.** Un paso perdido es un error **permanente** que nadie
   detecta, porque el divisor no tiene encoder y el DRO cuenta pasos mandados. Un retraso medido,
   en cambio, se recupera y se avisa en pantalla.
3. Con la mesa a velocidad constante, **girar a velocidad constante**, sin tirones.

## 2. El algoritmo de seguimiento es el cuello de botella

**A, actual (v1–v3).** Objetivo = k·pulsos. El generador corre hacia el objetivo y para al llegar
(todo/nada), con la rampa original.

**C, propuesto.** Un lazo de control a 2 kHz estima la velocidad de la regla a partir del tiempo
entre flancos y manda al motor esa velocidad × k (*feedforward*). Encima suma una corrección de
posición `min(Kp·|e|, √(2·a·|e|))`, que recupera lo más rápido posible sin pasarse. Toda la
velocidad mandada se limita a la aceleración **a** del motor, en rev/s², configurable.

Resultados (micropaso 2; 1 paso = 0,01°):

| Escenario | Algoritmo | Retraso máx. | Recuperación | Sobrepaso | Error en corte | Rizado | Aceleración pedida |
|---|---|---|---|---|---|---|---|
| Avance 300 mm/min | A actual | 0,015° | – | 0,005° | 0,013° | 18 % | 352 rev/s² |
| | C 200 rev/s² | 0,020° | 9 ms | 0,011° | 0,011° | **4 %** | 30 rev/s² |
| Avance 900 mm/min | A actual | **0,847°** | **254 ms** | 0,005° | 0,013° | 21 % | **5.894 rev/s²** |
| | C 50 rev/s² | 0,166° | 128 ms | 0,102° | 0,011° | 4 % | 61 rev/s² |
| | C 200 rev/s² | **0,028°** | **37 ms** | 0,016° | 0,011° | **4 %** | 147 rev/s² |
| Corte que frena la mesa 15 % | A actual | 0,015° | – | 0,005° | 0,013° | 19 % | 352 rev/s² |
| | C 200 rev/s² | 0,020° | 9 ms | 0,010° | 0,012° | 9 % | 33 rev/s² |
| Rápido 1385 y vuelta | A actual | **1,888°** | 375 ms | 0,008° | 0,013° | 26 % | 5.931 rev/s² |
| | C 50 rev/s² | 0,412° | 190 ms | **0,315°** | 0,011° | 2 % | 99 rev/s² |
| | C 200 rev/s² | **0,045°** | 103 ms | 0,023° | 0,011° | 2 % | 210 rev/s² |
| Volante | A actual | 0,016° | – | 0,008° | – | – | 205 rev/s² |
| | C 200 rev/s² | 0,020° | 12 ms | 0,008° | – | – | 43 rev/s² |

El rizado del 4 % (9 % con la caída por carga) de C es el de la propia mesa: el divisor la copia.

Lectura:

- **El algoritmo actual va a tirones.** Pide aceleraciones de miles de rev/s² entre un paso y el
  siguiente y, aun así, en un escalón de la mesa se queda **más atrás** y tarda más en recuperar.
  Su rampa empieza muy suave (~740 pasos/s² a baja velocidad) y la pérdida se acumula ahí. Si el
  motor no da esos picos, pierde pasos sin aviso.
- **C, con una aceleración moderada (200 rev/s²), es mejor en todo:** retrasos 10–40 veces
  menores, recuperación varias veces más rápida, giro constante en el corte y nunca pide más de
  lo configurado.
- **La aceleración configurada manda.** Con 50 rev/s² un paro brusco de la mesa a 1385 mm/min deja
  al divisor 0,3° por delante, porque no puede frenar tan rápido. Es física: la solución es
  configurar la aceleración real del motor, que se mide en la máquina (ver plan).
- **Con mesa a velocidad constante los dos van a ~1 paso.** La ganancia de C está en la suavidad
  y en las transiciones.
- **Limitaciones del banco.** No simula la inercia ni la resonancia del motor. Las cifras comparan
  algoritmos; la aceleración real hay que medirla.

### Micropaso: mantener 2 (o probar 4)

Al subir el micropaso **cae el par incremental** de cada micropaso: par de paso completo × sin(90°/N).

| Micropaso | Par incremental | Resolución |
|---|---|---|
| 2 | 71 % | 0,0100° |
| 4 | 38 % | 0,0050° |
| 8 | 20 % | 0,0025° |
| 16 | 10 % | 0,00125° |

Con 16, la resolución extra es ficticia bajo carga: el rotor se queda atrás varios micropasos
antes de vencer el rozamiento. La fluidez que buscas **la da el algoritmo C, no el micropaso**: con
micropaso 2 ya gira a velocidad constante. Micropaso 4 es un compromiso razonable que se puede
probar después. Con el algoritmo actual, subir el micropaso lo empeora.

## 3. La aceleración del motor, en unidades físicas y medida en la máquina

La rampa original (−20 µs por paso desde 3000 µs) está expresada en pasos y cambia de significado
con el micropaso. Propuesta: un parámetro **aceleración (rev/s²)**, más la velocidad máxima, que
el firmware convierte a pasos.

Para medirla, añadir una **prueba en el menú**: movimientos de ida y vuelta con aceleración
creciente, comprobando con una marca o un reloj comparador que el divisor vuelve exactamente al
cero. La aceleración a la que empieza a perder pasos es el límite; se configura el **50–60 %** de
ese valor. Es la misma idea que el ajuste de aceleración en cualquier CNC con PAP.

## 4. Robustez de la regla (entorno real)

Un pulso perdido o inventado es un error **permanente** de sincronismo y de DRO.

- **Contar transiciones inválidas** (A y B cambian a la vez): la tabla QDEC ya las ignora, pero
  nadie se entera. Un contador y un aviso en pantalla dirían si hay ruido del variador o del
  driver. Cuesta muy poco en la ISR.
- **Niveles.** El Due funciona a **3,3 V**. Si la regla da 5 V TTL, hace falta un adaptador de
  nivel. Si es diferencial (RS-422, A/A̅ B/B̅), conviene un receptor de línea (AM26C32 o similar)
  junto al Due, cable apantallado con la malla a tierra en un solo extremo, y separarlo de los
  cables del motor y del variador.
- **Velocidad máxima de la regla.** A 5 m/min son ~16.700 flancos/s en cuadratura 4x (uno cada
  ~60 µs). La ISR va sobrada (~1–2 µs), pero conviene confirmarlo en rápidos con el contador
  de errores.
- **Contador hardware.** El SAM3X tiene decodificador de cuadratura por hardware, pero sus pines
  (2/13 o 4/5) los ocupa la pantalla. No es viable sin mover el TFT.

## 5. Driver y mecánica (sin tocar código)

- **DM556S, corriente en reposo (SW4).** Por defecto la reduce a la mitad cuando el motor está
  parado. Al tallar rectos (β = 0) o mientras el divisor mantiene una posición, eso **reduce el par
  de retención a la mitad**. Ponla a corriente completa (comprobar la temperatura del motor).
- **Tensión de alimentación.** Cuanto más alta, dentro del máximo del driver, más par a velocidad.
  Es lo que permite seguir a la mesa sin perderse.
- **Corriente** ajustada a la nominal del motor.
- **Holgura del sinfín.** La compensación por software ayuda, pero cuanto menor sea la holgura real
  (precarga, ajuste del sinfín), menos se depende de ella. Medirla con el reloj comparador y meter
  ese valor en el menú 5.
- **Acoplamiento motor–sinfín** sin juego (fuelle o láminas, no de mordaza con elastómero blando).

## 6. Otros puntos del código

- **Salir de la pantalla SYNC con SYNC activo** deja el divisor siguiendo a la regla mientras estás
  en menús. Es útil para cambiar DER/IZQ, pero conviene un indicador visible en el menú ("SYNC
  ACTIVO").
- **Botón SYNC con el motor moviéndose** (manual a medias): bloquearlo hasta que pare.
- **Velocidad en mm/min del DRO**: se calcula cada 200 ms; con el feedforward se podría mostrar la
  estimada por el lazo, más estable.

---

## Plan propuesto (por impacto / riesgo)

> **Estado:** los puntos 1–4 están hechos en la rama `v4-seguimiento-suave`, probados en el PC
> con el sketch real (ver README, sección v4). Falta probarlos en la máquina. Los puntos 5–6 son
> de hardware.

| # | Cambio | Impacto | Riesgo | Esfuerzo |
|---|---|---|---|---|
| 1 | **Corregir la calculadora** (avance, diámetro exterior) y 4 decimales en grados/mm | Piezas correctas | Bajo | Bajo |
| 2 | **Contador de errores de regla** con aviso | Diagnóstico de ruido | Bajo | Bajo |
| 3 | **Prueba de aceleración** en el menú y parámetro **aceleración (rev/s²)** | Conocer el límite real del motor | Bajo | Bajo |
| 4 | **Seguimiento C** (feedforward + recuperación de tiempo mínimo) en SYNC, **seleccionable desde el menú** (clásico / C) | **Muy alto** | Medio | Medio |
| 5 | DM556S: corriente completa en reposo, tensión alta, corriente nominal | Medio | Bajo | Hardware |
| 6 | Micropaso 4 (opcional, después de 4) | Bajo–medio | Bajo | DIP + menú 6 |

El punto 4 va con selector para comparar los dos modos en la máquina sin reprogramar, y volver al
clásico (el que ya conoces) si algo no convence. El 3 va antes porque C necesita saber la
aceleración que aguanta tu motor.

## Fuentes

- Avances automáticos tipo AL-310: [ficha en Home Depot](https://www.homedepot.com/p/SKYSHALO-X-Axis-Power-Feed-for-Milling-Machine-0-in-Swing-Distance-0-200RPM-Adjustable-9-Speed-Drill-Press-with-1-5-8-in-AL-310SXCZDQ00000V1-S310/335248579),
  [Busy Bee AL-500PX](https://www.busybeetools.com/products/power-feeder-for-milling-machines-al500px.html),
  [Chronos ALSGS (mandos)](https://chronos.ltd.uk/product/alsgs-power-feed-attachment-for-milling-machines-x-axis-240-v/),
  [Model Engineer: experiencia de usuarios](https://www.model-engineer.co.uk/?p=811533),
  [Hobby-Machinist: velocidad mínima](https://www.hobby-machinist.com/threads/thirsty-again-double-pots.111514/),
  [Penn Tool: avances servo](https://www.penntoolco.com/servo-power-milling-table-feeds).
- Par incremental por micropaso: [Monolithic Power, "Why microstepping isn't as good as you think"](https://media.monolithicpower.com/mps_cms_document/w/h/why_microstepping_isnt_as_good_as_you_think_r1.0.pdf),
  [Machine Design, "Microstepping myths"](https://machinedesign.com/archive/microstepping-myths),
  [Wevolver](https://www.wevolver.com/article/microstepping-explained-full-step-half-step-microstep).
