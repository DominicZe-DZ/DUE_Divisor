# Auditoría: cómo conseguir el mejor movimiento del divisor

Objetivo: que el divisor siga a la regla X con el giro más suave y preciso que permita el PAP.
Base: v3 (`88341f6`). Las cifras salen de `DUE_DIVISOR_Calculadora/test/comparativa.cpp`,
un banco que simula la mesa como en uso real (acelera en vacío 0,3 s y corta 3 s a velocidad
constante) con micropaso 2 y 16, reducción 90 y 1,2 °/mm.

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

## 1. El seguimiento todo/nada es lo que más limita la suavidad

El generador actual (v1, v2 y v3) corre hacia el objetivo y para cuando lo alcanza. La posición
media es buena, pero la **velocidad instantánea** del motor oscila mucho.

**Feedforward de velocidad**: un lazo a 2 kHz estima la velocidad de la regla a partir del tiempo
entre pulsos. Manda al motor esa velocidad multiplicada por k y corrige solo el error de posición
pequeño (proporcional). La velocidad mandada se limita por aceleración en rev/s².

### Mesa perfecta

| Micro | mm/min | Algoritmo | Error en corte | Error al acelerar | Rizado | Intervalo entre pasos (ideal) | Aceleración pedida |
|---|---|---|---|---|---|---|---|
| 2 | 300 | actual | 0,0061° | 0,025° | **40 %** | 840–2480 µs (1667) | 1.186 rev/s² |
| 2 | 300 | feedforward | 0,0011° | 0,013° | **1 %** | 1652–1683 µs | 11 rev/s² |
| 2 | 600 | actual | 0,0102° | **0,357°** | 20 % | 435–1265 µs (833) | 4.436 rev/s² |
| 2 | 600 | feedforward | 0,0011° | 0,016° | 0 % | 827–838 µs | 28 rev/s² |
| 16 | 300 | actual | 0,0069° | 0,436° | **91 %** | 67–768 µs (208) | **13.994 rev/s²** |
| 16 | 300 | feedforward | **0,0001°** | 0,011° | 0 % | 208–209 µs | 36 rev/s² |

### Mesa real: velocidad ±5 % a 10 Hz y ±20 µs de ruido en la regla

| Micro | mm/min | Algoritmo | Error en corte | Rizado | Aceleración pedida |
|---|---|---|---|---|---|
| 2 | 300 | actual | 0,0102° | 37 % | 1.244 rev/s² |
| 2 | 300 | feedforward | 0,0038° | 4 % | 18 rev/s² |
| 16 | 600 | actual | 0,0079° | 84 % | 47.407 rev/s² |
| 16 | 600 | feedforward | 0,0053° | 4 % | 236 rev/s² |

Lectura:

- **Aceleración pedida.** El algoritmo actual pide al motor aceleraciones de miles de rev/s² en
  cada paso, imposibles para un PAP. Se convierten en vibración, ruido y riesgo de perder pasos.
  Seguramente esto es buena parte de lo que costó ajustar en la máquina.
- **Rizado con feedforward.** Con mesa real, el 4 % de rizado del feedforward es el de la propia
  mesa: el divisor la está copiando, que es lo correcto.
- **Error al acelerar en vacío.** Baja de hasta 0,36° (micro 2) o 0,98° (micro 16) a menos de 0,02°.
- **Limitaciones del banco.** El modelo es ideal en lo mecánico: no simula la inercia ni la
  resonancia del motor. Las cifras comparan algoritmos, no garantizan el resultado en la máquina.

## 2. Más micropasos, pero solo con el algoritmo nuevo

Con micropaso 2 el motor trabaja a medio paso: el par tiene mucho rizado y los paso a paso
resuenan a velocidades medias. A 600 mm/min (1,2 °/mm) el motor va a 180 rpm, en plena zona
típica de resonancia de media banda.

- Con **micropaso 8–16** el giro es mucho más suave y la resolución pasa de 0,01° a 0,00125°.
- v3 ya lo soporta: genera hasta 40.000 pasos/s, y 400 rpm con micropaso 16 son 21.333 pasos/s.
  v1 y v2 no podían, porque el tick fijo de 100 µs los limitaba a 5.000 pasos/s.
- **Con el algoritmo actual, subir el micropaso empeora las cosas**: rizado del 84–95 % y
  aceleraciones de decenas de miles de rev/s², porque cada pulso de regla añade ~5 pasos de golpe.
  Primero el feedforward y después el micropaso.

## 3. La rampa debe ir en unidades físicas

La rampa original (−20 µs por paso desde 3000 µs) está expresada en pasos. Al cambiar el micropaso
cambia su significado:

- Con micropaso 16, 3000 µs son 6 rpm de arranque.
- Arriba, los mismos −20 µs suponen una aceleración enorme.

Propuesta: configurar **velocidad de arranque (rpm)** y **aceleración (rev/s²)** del motor, y que
el firmware lo convierta a pasos según el micropaso. Esos dos números son los que se ajustan una
vez en la máquina; luego sirven para cualquier micropaso.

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

| # | Cambio | Impacto | Riesgo | Esfuerzo |
|---|---|---|---|---|
| 1 | **Corregir la calculadora** (avance, diámetro exterior) y 4 decimales en grados/mm | Piezas correctas | Bajo | Bajo |
| 2 | **Contador de errores de regla** con aviso | Diagnóstico de ruido | Bajo | Bajo |
| 3 | **Seguimiento feedforward** en SYNC, **seleccionable desde el menú** (clásico / feedforward) para comparar en la máquina | **Muy alto** | Medio | Medio |
| 4 | Rampa en **rpm de arranque + rev/s²** (menú) | Alto | Medio | Bajo |
| 5 | **Micropaso 8–16** en el DM556S (después de 3 y 4) | Alto | Bajo | DIP + menú 6 |
| 6 | DM556S: corriente en reposo completa, tensión, corriente | Medio | Bajo | Ninguno (hardware) |

El punto 3 va con selector para que puedas comparar los dos modos en la máquina sin reprogramar,
y volver al clásico (el que ya conoces) si algo no te convence.
