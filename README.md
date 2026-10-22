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
| v3 (este) | Núcleo de tiempo real separado (`nucleo.h`), un solo generador de pasos | Sin probar en máquina; compilada para el Due y simulada en PC |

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
