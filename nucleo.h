// =====================================================================
//  nucleo.h — Núcleo de TIEMPO REAL del divisor
//
//  Todo lo que se ejecuta dentro de una interrupción está aquí:
//    - encoderISR():  regla óptica (cuadratura 4x). Prioridad 0 (máxima).
//    - syncStepISR(): generador de pasos ÚNICO (SYNC y MANUAL). TC1 canal 0
//                     (TC3_IRQn), prioridad 1, programado evento a evento.
//
//  Reglas de este fichero:
//    - Nada de float/double (el Cortex-M3 del Due no tiene FPU).
//    - Nada de digitalRead/digitalWrite ni librerías: registros PIO directos.
//    - El bucle principal (pantalla, táctil, flash) SOLO cambia objetivos
//      (pasosPendientes) y parámetros; nunca mueve el motor directamente.
//
//  Se compila igual en el Due y en el PC (carpeta test/), donde los pines
//  se simulan para poder comprobar la temporización sin hardware.
// =====================================================================
#pragma once
#include <stdint.h>

// ---------------- Generador de pasos ----------------
// El timer no tiene tick fijo: cada interrupción programa cuándo llega la
// siguiente. Así cada paso sale en su instante exacto (resolución 24 ns, sin
// el jitter de ±100 µs del tick fijo) y solo hay 2 interrupciones por paso.
const uint32_t F_TIMER         = 42000000UL;        // TC1 canal 0 con MCK/2
const uint32_t TICKS_US        = F_TIMER / 1000000; // 42 ticks por µs
const uint32_t PULSO_TICKS     = 10 * TICKS_US;     // STEP en alto 10 µs   (DM556S: >= 2,5 µs)
const uint32_t DIR_SETUP_TICKS = 20 * TICKS_US;     // DIR estable antes de STEP (DM556S: >= 5 µs)
const uint32_t REPOSO_TICKS    = 250 * TICKS_US;    // parado: mira si hay pasos cada 250 µs

// ---------------- Rampa ----------------
// Por defecto, la rampa AJUSTADA EN LA MÁQUINA (v1): el periodo baja 20 µs por
// paso desde 3000 µs hasta el mínimo, y sube igual al frenar. Misma curva que
// antes; lo único que cambia es que cada paso sale en su instante exacto.
//
// Opción (sin probar en máquina): rampa de aceleración constante. La original
// acelera poco al arrancar (~740 pasos/s²) y mucho a tope (~380.000 pasos/s²
// a 375 µs); un PAP tiene más par abajo que arriba. Para probarla, descomentar
// y ajustar ACEL_PASOS_S2 empezando bajo.
// #define RAMPA_ACEL_CONSTANTE
const uint32_t PERIODO_ARRANQUE_TICKS = 3000 * TICKS_US;  // arranque, parada e inversión (como v1)
const uint32_t RAMPA_TICKS            = 20 * TICKS_US;    // rampa original: ±20 µs por paso
const uint32_t PERIODO_MIN_HW_TICKS   = 25 * TICKS_US;    // STEP 10 µs alto + 15 µs bajo (40 kpasos/s)
#ifdef RAMPA_ACEL_CONSTANTE
const uint32_t ACEL_PASOS_S2 = 20000;                     // pasos/s²
const uint32_t F_TIMER_Q4    = F_TIMER * 16;              // velocidad en pasos/s con 4 bits de fracción
const uint32_t ACEL_Q16      = (uint32_t)(((uint64_t)ACEL_PASOS_S2 * 16 * 65536) / F_TIMER);
#endif

// ---------------- Regla ----------------
// Histéresis para dar por buena una inversión de la regla (backlash en SYNC).
// 4 pulsos = 20 µm: el ruido de ±1 pulso con la mesa parada no dispara nada.
const long HIST_INVERSION_PULSOS = 4;

// ---------------- Estado compartido ISR <-> bucle ----------------
// El bucle principal lee/escribe estas variables SIEMPRE entre noInterrupts()/interrupts().
volatile bool     syncActive        = false;
volatile bool     syncDirRight      = true;     // true = Derecha (DER), false = Izquierda (IZQ)

volatile long     encoderCount      = 0;        // pulsos de regla (absolutos)
volatile long     encoderReferencia = 0;        // CERO de mm (botón Reset)
volatile uint8_t  encUltimoEstado   = 0;

volatile long     pasosPendientes   = 0;        // OBJETIVO en pasos lógicos
volatile long     pasosDados        = 0;        // posición en pasos lógicos
volatile long     pasosFisicosAcum  = 0;        // posición física real (lo que sale por DIR/STEP)
volatile long     pasosRefFisico    = 0;        // CERO del DRO de grados

// Relación pasos/pulso de regla en punto fijo: k = kEnt + kFrac/2^32
volatile uint32_t kEnt              = 0;
volatile uint32_t kFrac             = 0;
volatile uint32_t syncFrac          = 0x80000000UL;   // fracción acumulada (0,5 = redondeo)

volatile uint32_t periodoMinTicks   = 375 * TICKS_US;          // velocidad máxima configurada
volatile uint32_t periodoTicks      = PERIODO_ARRANQUE_TICKS;  // velocidad actual (periodo entre pasos)
volatile bool     stepAlto          = false;    // STEP en alto: se baja en la siguiente interrupción
volatile bool     dirActualHigh     = false;    // nivel actual del pin DIR

// Backlash en SYNC (copia entera de backlashSteps, la pone el bucle)
volatile long     backlashPasosSync = 0;
volatile int8_t   dirRegla          = 0;        // -1, 0 (aún sin sentido), +1
volatile long     extremoRegla      = 0;        // punto más lejano en el sentido actual

// Inversión automática cada X mm (0 = desactivada)
volatile long     invPulsos             = 0;
volatile long     ultimoIndiceInversion = 0;
volatile bool     invCambio             = false;   // aviso al bucle para repintar DER/IZQ

// Vigilancia del seguimiento en SYNC (pasos entre objetivo y motor)
volatile uint32_t retrasoActual     = 0;
volatile uint32_t retrasoMax        = 0;        // máximo de la ventana actual (el bucle lo reinicia)

// ---------------- Acceso a pines ----------------
#ifdef ARDUINO
Pio* stepPort = nullptr;  uint32_t stepMask = 0;
Pio* dirPort  = nullptr;  uint32_t dirMask  = 0;
Pio* encPortA = nullptr;  uint32_t encMaskA = 0;
Pio* encPortB = nullptr;  uint32_t encMaskB = 0;

static inline void pinStep(bool alto) { if (alto) stepPort->PIO_SODR = stepMask; else stepPort->PIO_CODR = stepMask; }
static inline void pinDir(bool alto)  { if (alto) dirPort->PIO_SODR  = dirMask;  else dirPort->PIO_CODR  = dirMask;  }
// Siguiente interrupción del generador dentro de 'ticks' (cuenta desde el
// último compare, así que la latencia de la ISR no se acumula).
static inline void programarSiguiente(uint32_t ticks) {
  TcChannel* ch = &TC1->TC_CHANNEL[0];
  ch->TC_RC = ticks;
  if (ch->TC_CV >= ticks) ch->TC_CCR = TC_CCR_SWTRG;   // seguridad: nunca esperar 102 s a que dé la vuelta
}
static inline uint8_t leerEncoderAB() {
  // 25 y 27 están los dos en PIOD: una sola lectura del puerto
  uint32_t ra = encPortA->PIO_PDSR;
  uint32_t rb = (encPortB == encPortA) ? ra : encPortB->PIO_PDSR;
  return ((ra & encMaskA) ? 2 : 0) | ((rb & encMaskB) ? 1 : 0);
}
#else
// En el PC los pone el simulador (test/sim.cpp)
void    pinStep(bool alto);
void    pinDir(bool alto);
void    programarSiguiente(uint32_t ticks);
uint8_t leerEncoderAB();
#endif

// Tabla de cuadratura 4x: índice = (anterior << 2) | nuevo  (A = bit1, B = bit0)
// +1 / -1 transiciones válidas, 0 sin cambio o inválida (glitch)
static const int8_t QDEC[16] = {
   0, +1, -1,  0,
  -1,  0,  0, +1,
  +1,  0,  0, -1,
   0, -1, +1,  0
};

// Toma de holgura: el motor da 'backlashPasosSync' pasos extra en el sentido
// lógico 'dLogico' y el cero del DRO se corre lo mismo, para que los grados
// mostrados no cambien mientras se recoge la holgura.
// Se llama desde la ISR de la regla o desde el bucle con interrupciones paradas.
static inline void compensarHolgura(int8_t dLogico) {
  long b = backlashPasosSync;
  if (b <= 0 || dLogico == 0) return;
  int8_t dFisico = syncDirRight ? dLogico : -dLogico;
  pasosPendientes += dLogico * b;
  pasosRefFisico  += dFisico * b;
}

static inline void cambioSentidoRegla(int8_t d, long enc) {
  dirRegla     = d;
  extremoRegla = enc;
  compensarHolgura(d);
}

// ---------------------------------------------------------------------
// ISR de la regla: cuenta, inversión automática, objetivo SYNC y backlash.
// Coste: unas pocas sumas/comparaciones y, con INV activo, una división
// entera (UDIV del M3, 2-12 ciclos).
// ---------------------------------------------------------------------
void encoderISR() {
  uint8_t s    = leerEncoderAB();
  int8_t  paso = QDEC[(encUltimoEstado << 2) | s];
  encUltimoEstado = s;
  if (!paso) return;

  long enc = encoderCount + paso;
  encoderCount = enc;

  // --- Inversión automática por intervalos de mm (sin latencia del bucle) ---
  if (invPulsos > 0) {
    long rel = enc - encoderReferencia;
    if (rel < 0) rel = -rel;
    long idx = (rel + 2) / invPulsos;            // +2 pulsos = +0,01 mm, como antes (20.01, 40.01...)
    if (idx != ultimoIndiceInversion) {
      ultimoIndiceInversion = idx;
      syncDirRight = !syncDirRight;              // equivale al botón DER/IZQ
      invCambio    = true;                       // el bucle repinta el botón
      if (syncActive) compensarHolgura(dirRegla);  // el motor invierte físicamente: recoge holgura
    }
  }

  if (!syncActive) return;

  // --- Objetivo SYNC: ± (kEnt + kFrac/2^32) pasos por pulso, con acarreo ---
  uint32_t f = syncFrac, n;
  if (paso > 0) { n = f + kFrac; pasosPendientes += kEnt + (n < f); }   // acarreo
  else          { n = f - kFrac; pasosPendientes -= kEnt + (n > f); }   // préstamo
  syncFrac = n;

  // --- Sentido de la regla con histéresis (para el backlash) ---
  if (dirRegla > 0) {
    if (enc > extremoRegla) extremoRegla = enc;
    else if (extremoRegla - enc >= HIST_INVERSION_PULSOS) cambioSentidoRegla(-1, enc);
  } else if (dirRegla < 0) {
    if (enc < extremoRegla) extremoRegla = enc;
    else if (enc - extremoRegla >= HIST_INVERSION_PULSOS) cambioSentidoRegla(+1, enc);
  } else {
    // Aún sin sentido: el primer movimiento claro lo fija (y recoge holgura, como antes)
    if      (enc - extremoRegla >= HIST_INVERSION_PULSOS) cambioSentidoRegla(+1, enc);
    else if (extremoRegla - enc >= HIST_INVERSION_PULSOS) cambioSentidoRegla(-1, enc);
  }
}

// ---------------------------------------------------------------------
// Generador de pasos. Único sitio que toca STEP y DIR.
//   - SYNC:   sigue a pasosPendientes sin planificar frenada (retraso ~1 paso).
//   - MANUAL: además frena a tiempo para llegar parado al objetivo.
//   - Invertir el giro siempre se hace desde la velocidad de arranque (3000 µs).
// Coste por paso: sumas y comparaciones (rampa original); con RAMPA_ACEL_CONSTANTE
// además 1 multiplicación 32x32->64 (UMULL) y 2 divisiones de 32 bits (UDIV).
// ---------------------------------------------------------------------
// Un paso más rápido / más lento según la rampa elegida
static inline void acelerarUnPaso() {
  uint32_t pmin = periodoMinTicks, p = periodoTicks;
#ifdef RAMPA_ACEL_CONSTANTE
  uint32_t v  = F_TIMER_Q4 / p;
  uint32_t dv = (uint32_t)(((uint64_t)ACEL_Q16 * p) >> 16);
  p = F_TIMER_Q4 / (v + (dv ? dv : 1));
#else
  p = (p > RAMPA_TICKS) ? p - RAMPA_TICKS : 0;
#endif
  periodoTicks = (p > pmin) ? p : pmin;
}

static inline void frenarUnPaso() {
  uint32_t p = periodoTicks;
#ifdef RAMPA_ACEL_CONSTANTE
  uint32_t v  = F_TIMER_Q4 / p;
  uint32_t dv = (uint32_t)(((uint64_t)ACEL_Q16 * p) >> 16);
  dv = dv ? dv : 1;
  p = (v > dv) ? F_TIMER_Q4 / (v - dv) : PERIODO_ARRANQUE_TICKS;
#else
  p += RAMPA_TICKS;
#endif
  periodoTicks = (p < PERIODO_ARRANQUE_TICKS) ? p : PERIODO_ARRANQUE_TICKS;
}

// Pasos necesarios para volver a la velocidad de arranque (frenada en MANUAL)
static inline uint32_t pasosParaParar() {
  uint32_t p = periodoTicks;
  if (p >= PERIODO_ARRANQUE_TICKS) return 0;
#ifdef RAMPA_ACEL_CONSTANTE
  uint32_t v  = F_TIMER / p, v0 = F_TIMER / PERIODO_ARRANQUE_TICKS;
  return (v * v - v0 * v0) / (2 * ACEL_PASOS_S2);
#else
  return (PERIODO_ARRANQUE_TICKS - p + RAMPA_TICKS - 1) / RAMPA_TICKS;
#endif
}

void syncStepISR() {
  // 2ª mitad del paso: STEP abajo y esperar el resto del periodo
  if (stepAlto) {
    pinStep(false);
    stepAlto = false;
    programarSiguiente(periodoTicks - PULSO_TICKS);
    return;
  }

  long diferencia = pasosPendientes - pasosDados;
  uint32_t distancia = (diferencia >= 0) ? (uint32_t)diferencia : (uint32_t)(-diferencia);

  // Vigilancia del seguimiento (la pantalla avisa si se pierde)
  if (syncActive) {
    retrasoActual = distancia;
    if (distancia > retrasoMax) retrasoMax = distancia;
  }

  if (diferencia == 0) {
    // Sin pasos pendientes: decelera al mismo ritmo que acelera
    if (periodoTicks < PERIODO_ARRANQUE_TICKS) {
      uint32_t t = periodoTicks;
      frenarUnPaso();
      programarSiguiente(t);
    } else {
      programarSiguiente(REPOSO_TICKS);
    }
    return;
  }

  // Dirección LÓGICA que reduce el error
  bool forward_logic = (diferencia > 0);

  // Dirección FÍSICA: el botón DER/IZQ solo se aplica en SYNC
  bool invertir     = syncActive && !syncDirRight;
  bool forward_phys = (forward_logic != invertir);

  // Cambio de sentido: DIR ahora, STEP tras DIR_SETUP y desde la velocidad de arranque
  if (forward_phys != dirActualHigh) {
    pinDir(forward_phys);
    dirActualHigh = forward_phys;
    periodoTicks  = PERIODO_ARRANQUE_TICKS;
    programarSiguiente(DIR_SETUP_TICKS);
    return;
  }

  // Rampa. En MANUAL: frenar si los pasos que quedan son los justos para parar.
  // En SYNC no se planifica frenada: el objetivo se mueve con la regla.
  if (!syncActive && distancia <= pasosParaParar()) frenarUnPaso();
  else                                              acelerarUnPaso();

  // Pulso STEP (se baja en la siguiente interrupción, a los 10 µs)
  pinStep(true);
  stepAlto = true;
  programarSiguiente(PULSO_TICKS);

  pasosDados       += forward_logic ? 1 : -1;
  pasosFisicosAcum += forward_phys  ? 1 : -1;    // DRO: dirección FÍSICA real (HIGH = DIR_LEVEL_RIGHT)
}
