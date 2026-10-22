# Divisor DUE con calculadora helicoidal: notas técnicas

Sketch en `DUE_DIVISOR_Calculadora/` (abrir `DUE_DIVISOR_Calculadora.ino` con el IDE de Arduino;
los `.h` de la misma carpeta van con él).

Arduino Due + regla óptica en X (5 µm, cuadratura 4x = 200 pulsos/mm) + PAP con DM556S
en el divisor. **Prioridad 1: que el divisor siga a la regla.**

## Versiones

| Commit | Qué es | Estado |
|---|---|---|
| `dad7172` | v1 original | **Probada en máquina** |
| `bbbaf33` | v2: objetivo SYNC en la ISR de la regla, punto fijo, registros PIO | Sin probar |
| `88341f6` | v3: núcleo de tiempo real separado (`nucleo.h`), un solo generador de pasos | Sin probar en máquina |
| v4 (rama `v4-seguimiento-suave`) | Seguimiento SUAVE seleccionable, calculadora corregida, aceleración configurable, errores de regla | Sin probar en máquina; compilada para el Due y probada en PC con el sketch real (13 escenarios, 98 comprobaciones) |

---

## v4: seguimiento SUAVE

### Qué cambia para el usuario

- **Menú "3. Motor"** (antes "Velocidad Motor"):
  - **Velocidad** (rpm).
  - **Aceleración** (rev/s²). Solo la usa el modo SUAVE.
  - **Modo: CLÁSICO / SUAVE.** Se guarda en memoria.
  - **Prueba de aceleración.**
- **Modo CLÁSICO:** el de siempre (todo/nada con la rampa original). Es el modo por defecto.
- **Modo SUAVE:** el divisor gira a la velocidad de la regla × grados/mm y solo corrige el error
  pequeño que quede. Nunca pide al motor más aceleración que la configurada, también en los
  movimientos manuales, al apagar SYNC en marcha y al recoger la holgura.
- **Pantalla SYNC, línea de arriba:**
  - el modo activo;
  - el **avance máximo** que admite la configuración. Por encima, el motor no llega y sale el
    aviso rojo. Por ejemplo, con 3 °/mm, micropaso 2, reducción 90 y 400 rpm son 533 mm/min;
  - **ERRORES REGLA** si la regla da transiciones imposibles (ruido). Se borra con Reset.
- **Calculadora helicoidal corregida:**
  - avance `π·d / tan β` (antes `π·d·tan β`: con β = 20° tallaba una hélice de 70°);
  - diámetro exterior `d + 2·mn`;
  - β = 0 → 0 °/mm.
- **Grados/mm y grados/pulsación con 4 decimales** (0,6532 °/mm; 360/37 = 9,7297°).

### Primeros pasos en la máquina con el modo SUAVE

1. Menú Motor → **Modo: SUAVE**.
2. **Medir la aceleración:**
   - Haz una marca en el **eje del motor** o en el acoplamiento, no en el divisor: la holgura del
     sinfín confundiría la medida.
   - Lanza **Prueba aceleración**: 5 idas y vueltas de 10 vueltas de motor.
   - Si la marca vuelve exacta, sube la aceleración y repite. Cuando deje de volver exacta, ese es
     el límite: configura el **50–60 %** de ese valor.
3. Probar SYNC como siempre: lento, ida y vuelta, y comprobar que el DRO vuelve a 0.
4. Pasada real con avance automático: mirar que no quede el aviso amarillo.

El modo CLÁSICO sigue disponible tal cual. Para comparar, cambia de modo con SYNC apagado y el
motor parado; si no, la pantalla avisa.

### Cómo funciona el modo SUAVE

```
 Regla X ──► encoderISR()   [prioridad 0]  cuenta, objetivo (punto fijo), backlash, INV,
                                           y marca de tiempo de cada flanco (DWT, 84 MHz)
 TC4 2 kHz ► controlSuave() [prioridad 2]  velocidad de la regla (pendiente entre flancos)
                                           -> velocidad del motor = regla x pasos/pulso
                                              + min(Kp·e, sqrt(2·a·e))      (corrección)
                                           limitada a la aceleración configurada
 TC3 ──────► generadorSuave() [prioridad 1] oscilador numérico: integra la velocidad y da
                                           el paso al pasar por medio paso (redondeo)
```

Corrección de posición: `Kp = 120 /s` (en `nucleo.h`). Probado de 40 a 200 en el banco: más alto
da arranque y parada más rápidos, pero deja pasar más ruido de la regla; 120 saca casi toda la
mejora (a 2 °/mm y 200 mm/min: sincroniza en 24 ms en vez de 60 y se pasa 0,012° al parar en vez
de 0,028°).

`controlSuave()` es la única parte con `float`. Está estimado en unos 3.400 ciclos por tick
(~6–8 % de CPU) por recuento de operaciones del código ARM; **no está medido en el Due**.

### Fallos encontrados y corregidos en v4 gracias al banco del sistema

| Fallo | Desde | Arreglo |
|---|---|---|
| La pulsación que abre una pantalla "atraviesa" y pulsa lo que hay debajo en la nueva (p. ej. "5. Backlash" tecleaba un 2) | v1 | `esperarSoltar()` al entrar en cada pantalla |
| Una pulsación larga en las flechas daba varias divisiones; en DER/IZQ, varios cambios | v1 | Una pulsación = una acción (espera a soltar) |
| `'<'` con el cursor al final del campo escribía fuera del array de cifras | v1 | Comprobación de límite |
| Al activar SYNC, desfase de 0 a 1 lectura de regla (siempre por delante) | v1 | El primer flanco cuenta media lectura: queda centrado (±0,5) |
| (SUAVE, durante el desarrollo) el lazo usaba la fase del generador con hasta 1 ms de retraso | – | Se proyecta al instante actual |
| (SUAVE, durante el desarrollo) la parada final superaba la aceleración configurada | – | El asentamiento mira la velocidad de antes del tick |
| (SUAVE, durante el desarrollo) al pararse la mesa el motor daba unos pasos atrás (la estimación de velocidad iba por detrás al frenar y el objetivo volvía a la última lectura), lo que metía la holgura del sinfín al reanudar | – | Estimación sobre 4 lecturas / 2 ms; si el motor está dentro de la última lectura (+ medio paso), espera en vez de retroceder |

### Banco de pruebas del sistema (`test/sistema/`)

Compila **el `.ino` real** en el PC contra un Due simulado (pantalla, táctil, flash y timers en
`stubs/`). Simula:

- una mesa de fresadora: avance automático con escalones de palanca, rizado de ±5 % y carga;
  rápido; volante;
- la regla en cuadratura;
- los pines STEP/DIR.

Un "operador" pulsa la pantalla y comprueba lo que se ve, lo que queda en la flash y lo que hace
el motor frente a la posición **verdadera** de la mesa.

```
cd DUE_DIVISOR_Calculadora/test/sistema && ./probar.sh     # g++ y python3
```

| Escenario | Qué prueba |
|---|---|
| memoria / reinicio | Flash vacía → valores por defecto; configurar todo desde la pantalla; "apagar y encender"; OK sin cambios no escribe; EXIT; > 360 rechazado |
| calculadora | z30 mn2 β20° → 0,6532 °/mm, 551,1 mm/vuelta, Ø ext 67,851; β = 0 |
| sync_suave / sync_clasico | Uso real: helicoidales de 0,1 – 6 °/mm × 50 – 200 mm/min × DER/IZQ, más un caso a propósito por encima de la capacidad del motor (aviso) |
| respuesta | Arranque y parada de la palanca a 0,65 y 2 °/mm, 100 y 200 mm/min, con 50 / 100 / 150 / 300 rev/s²: retraso, tiempo hasta sincronizar, adelanto al parar, tiempo hasta quedarse quieto, retroceso |
| transiciones | Rápido 1385 en vacío ida y vuelta; mando de velocidad girado en pleno corte; **palanca OFF a mitad de pasada y ON otra vez** (sin retroceso y corte correcto al reanudar); caída por carga; volante |
| backlash_inv | Holgura de 12 pasos ida y vuelta; inversión automática cada 10 mm |
| manual | Flechas en los dos modos; pulsación larga |
| seguridad | Cambio de modo bloqueado con SYNC o con el motor en marcha; grados/mm cambiado con SYNC y mesa en marcha; SYNC apagado a 600 mm/min |
| prueba_acel | La prueba del menú vuelve exacta al origen con la aceleración configurada |
| ruido | Flancos perdidos → contador y aviso; Reset lo borra |
| avisos | Aviso rojo en arranque brusco, sin aviso amarillo |

Resultados en el uso real (0,1 – 6 °/mm, 50 – 200 mm/min; micropaso 2, reducción 90,
aceleración 150 rev/s², mesa con ±5 % de rizado):

| | CLÁSICO | SUAVE |
|---|---|---|
| Tiempo hasta sincronizar tras la palanca | 0–0,4 s; a 6 °/mm y 150–200 mm/min no llega a estabilizarse | **≤ 130 ms (≤ 0,4 mm de mesa)** |
| Error en el corte (vs. posición verdadera de la mesa) | hasta 0,039° | **≤ 0,021°** (≤ 0,007° hasta 0,65 °/mm) |
| Rizado de velocidad del divisor | hasta 71 % (a 6 °/mm) | **≤ 4,6 %** (el de la mesa) |
| Aceleración pedida al motor | hasta ~1.450 rev/s² | ≤ 40 rev/s² en SYNC; ≤ 150 (lo configurado) en manual |
| Al parar la mesa | – | No retrocede (salvo a 6 °/mm y ≥ 100 mm/min con 150 rev/s², donde la frenada del motor supera una lectura de regla); en reposo queda a ≤ 2 lecturas + 1 paso, y al reanudar corrige |
| Volante (tirones e inversiones) | – | ≤ 0,016° |

El **avance máximo** depende de los grados/mm: 1600 / (°/mm) mm/min con 400 rpm y reducción 90
(533 mm/min a 3 °/mm, 266 a 6 °/mm). La pantalla SYNC lo muestra.

**Limitaciones:** el banco no simula la inercia ni la resonancia del motor, ni el ruido real del
táctil. Compara algoritmos y prueba la lógica completa del firmware; la última palabra la tiene
la máquina.

---

## Arquitectura v3

```
 Regla X ──► encoderISR()  [PIOD, prioridad 0]
               cuenta pulsos, objetivo SYNC (punto fijo), backlash, inversión cada X mm
                    │ pasosPendientes
                    ▼
             syncStepISR() [TC1 canal 0 / TC3_IRQn, prioridad 1]
               ÚNICO sitio que toca STEP/DIR. SYNC y MANUAL. Rampa original.
                    │
 loop()  ───────────┘ solo cambia objetivos y parámetros (pantalla, táctil, flash)
 Serial  [prioridad 2]
```

Dentro de las ISR no hay `float`, `digitalRead`/`digitalWrite` ni librerías.

## Problemas encontrados y solución

| # | Problema | En | Solución v3 |
|---|---|---|---|
| 1 | **Backlash en SYNC no saltaría en v2.** Se detectaba por el signo del retraso del motor (≥3 pasos), pero en v2 el motor sigue a la regla con ~1 paso de retraso | v2 | La inversión se detecta en la propia regla, con 4 pulsos (20 µm) de histéresis. El ruido de ±1 pulso no la dispara |
| 2 | Con el sentido en **IZQ**, la toma de holgura corría el cero del DRO con el signo cambiado | v1, v2 | Se corrige el signo según el sentido físico |
| 3 | La inversión DER/IZQ (botón o automática) invierte el motor físicamente sin recoger holgura | v1, v2 | Se recoge holgura también en ese caso |
| 4 | v2 invertía DIR **a la velocidad que llevara** (v1 volvía a 3000 µs) | v2 | Toda inversión de giro arranca a 3000 µs, como en v1 |
| 5 | **Jitter de paso** por el tick fijo de 100 µs: a 375 µs los pasos salían a 300/400 µs (±26 %) | v1, v2 | El timer se programa evento a evento: cada paso sale en su instante (24 ns). 2 interrupciones por paso en lugar de 10.000/s fijas |
| 6 | Con periodos < 200 µs (micropasos altos) el STEP se bajaba y se subía en el mismo tick: pulso bajo de ns y pasos perdidos | v2 | STEP 10 µs en alto, DIR 20 µs antes del paso; límite de 25 µs/paso |
| 7 | MANUAL con AccelStepper: `motor.run()` solo se llamaba entre repintados del TFT (ms), así que el movimiento iba a tirones | v1, v2 | El mismo generador por timer hace el manual, con frenada planificada para llegar exacto. Sin AccelStepper |
| 8 | Inversión automática cada X mm evaluada en el bucle: decenas de ms de latencia, que a 600 mm/min son décimas de mm | v1, v2 | Se evalúa en la ISR de la regla, con enteros y en el pulso exacto |
| 9 | Flash: 4 borrados de página por cada float y por cada OK, aunque el valor no cambiase. Todos los parámetros están en la misma página (~10.000 ciclos), así que daba para unas 2.500 pulsaciones de OK | v1, v2 | Se escribe una vez y solo si cambia |
| 10 | El menú se pintaba antes de leer la flash (INV salía en OFF) y la velocidad máxima no se recalculaba con lo guardado ni al cambiar micropasos | v1, v2 | Orden de `setup()` corregido; se recalcula al arrancar y en el menú 6 |
| 11 | Resultado de la calculadora helicoidal no se guardaba; `CalculadoraHelicoidal()` duplicaba cálculo y dividía por Z = 0 | v1, v2 | Se guarda; se deja solo `showHelicoidal()` (con protección) |
| 12 | Reset con la inversión automática activa provocaba un cambio DER/IZQ espurio | v1, v2 | Reset reinicia el índice de inversión |
| 13 | Serial (UART) con la misma prioridad que la regla | v1, v2 | UART a prioridad 2 |

### Aviso de seguimiento (nuevo)

La ISR mide el retraso entre objetivo y motor. En la pantalla SYNC:

- **Rojo `SEGUIMIENTO PERDIDO n pasos`**: ahora mismo el motor va más de 5 pasos por detrás, sin contar la toma de holgura. Es normal al acelerar en vacío por el límite del PAP, y desaparece al recuperar.
- **Amarillo `PERDIDA EN CORTE: max n`**: se ha perdido con la mesa a velocidad estable, es decir, cortando. La pieza puede tener error. Se borra con **Reset**.

### Rampa

Por defecto se usa **la rampa de v1, ajustada en la máquina**: −20 µs por paso desde 3000 µs. Queda la misma curva y solo cambia la precisión del instante de cada paso.

Existe una rampa opcional de aceleración constante (`#define RAMPA_ACEL_CONSTANTE` en `nucleo.h`), **sin probar en máquina**. La original acelera ~740 pasos/s² al arrancar y ~380.000 pasos/s² a 375 µs, al revés de la curva de par de un PAP. En simulación reduce el retraso de arranque de 26–36 pasos a 1–2. Para probarla, empezar con `ACEL_PASOS_S2` bajo.

## Simulación (sin hardware)

`test/sim.cpp` compila `nucleo.h` tal cual, con pines y timer simulados, y comprueba los tiempos del DM556S, el seguimiento, el backlash, la inversión y la frenada.

```
cd DUE_DIVISOR_Calculadora
g++ -std=c++17 -O2 -Wall -o sim test/sim.cpp && ./sim
g++ -std=c++17 -O2 -Wall -DRAMPA_ACEL_CONSTANTE -o sim test/sim.cpp && ./sim
```

Resultados con la rampa original (micropaso 2, reducción 90, 1,2 °/mm):

| Caso | Retraso en aceleración (vacío) | Retraso en el corte |
|---|---|---|
| 100 mm/min | 1 paso | ≤ 1 paso (0,01°) |
| 300 mm/min | 3 pasos | ≤ 1 paso |
| 600 mm/min | 36 pasos (aviso rojo, se recupera) | ≤ 1 paso |

## Pendiente / ideas

- **Rizado de velocidad en el corte.** La posición va a ≤1 paso, pero el seguimiento es todo/nada: a 300 mm/min los pasos salen entre 840 y 2480 µs, cuando el ideal es 1667. Ya pasaba en v1 y v2. Se puede suavizar con *feedforward* de velocidad (estimar la velocidad de la regla y dar los pasos a ese ritmo, corrigiendo solo el error). Habría que probarlo en máquina.
- Activar SYNC con un movimiento manual a medias y el sentido en IZQ invierte ese resto. Es raro, pero se podría bloquear el botón SYNC mientras el motor se mueve.
- Al salir de la pantalla SYNC con SYNC activo, el divisor sigue a la regla (igual que en v2). Cambiar parámetros en el menú con SYNC activo realinea el objetivo.
- Subir el sketch borra la flash (bossac), así que los parámetros vuelven a los valores por defecto. Ya pasaba antes.
- En la pantalla SYNC, el botón DER/IZQ se pinta encima de la flecha derecha. Ya pasaba antes.

## Plan de prueba en máquina (v3)

1. **Sin regla, en MANUAL:** `<` y `>` con varios grados por pulsación. El giro debe ser suave y llegar exacto, y el DRO debe marcar lo pedido.
2. **Sentido:** comprobar que DER/IZQ y el signo del DRO son los mismos que en v1.
3. **SYNC lento** (50–100 mm/min) ida y vuelta: el DRO de grados debe volver a 0.
4. **Backlash:** con el valor medido, invertir la mesa y verificar que no hay salto en la pieza.
5. **Aceleración en vacío a la velocidad de corte habitual:** debe aparecer el rojo y desaparecer, sin amarillo.
6. **Pasada real:** sin amarillo al terminar.
7. **INV cada X mm:** debe invertir en la cota exacta.
8. **Apagar y encender:** los parámetros (incluido el resultado de la calculadora) deben conservarse.

Si algo falla, v1 sigue en el historial:
`git show dad7172:DUE_DIVISOR_Calculadora.ino > DUE_DIVISOR_Calculadora/DUE_DIVISOR_Calculadora.ino`
(la v1 no usa `nucleo.h`; puede quedarse en la carpeta sin molestar).
