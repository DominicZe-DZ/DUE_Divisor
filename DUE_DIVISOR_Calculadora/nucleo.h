// =====================================================================
//  nucleo.h — Núcleo de TIEMPO REAL del divisor
//
//  Todo lo que se ejecuta dentro de una interrupción está aquí:
//    - encoderISR():   regla óptica (cuadratura 4x). Prioridad 0 (máxima).
//    - syncStepISR():  generador de pasos ÚNICO (SYNC y MANUAL). TC1 canal 0
//                      (TC3_IRQn), prioridad 1, programado evento a evento.
//    - controlSuave(): lazo del modo SUAVE a 2 kHz. TC1 canal 1 (TC4_IRQn),
//                      prioridad 2: nunca retrasa a la regla ni a los pasos.
//
//  Dos modos de seguimiento (se eligen en el menú Motor):
//    - CLÁSICO: el generador corre hacia el objetivo y para (todo/nada), con
//      la rampa original de la máquina. Es el de siempre.
//    - SUAVE:   el divisor gira a la velocidad de la regla x grados/mm y solo
//      corrige el error pequeño que quede. Límite de aceleración en rev/s².
//
//  Reglas de este fichero:
//    - Nada de float/double en encoderISR() ni syncStepISR() (el Cortex-M3
//      del Due no tiene FPU). Única excepción: controlSuave(), a 2 kHz y con
//      prioridad baja, donde unas decenas de operaciones float caben de sobra.
//    - Nada de digitalRead/digitalWrite ni librerías: registros PIO directos.
//    - El bucle principal (pantalla, táctil, flash) SOLO cambia objetivos
//      (pasosPendientes) y parámetros; nunca mueve el motor directamente.
//
//  Se compila igual en el Due y en el PC (carpeta test/), donde los pines
//  se simulan para poder comprobar la temporización sin hardware.
// =====================================================================
#pragma once
#include <stdint.h>
#include <math.h>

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

// ---------------- Modo SUAVE ----------------
const uint32_t CONTROL_TICKS    = 500 * TICKS_US;   // lazo de control a 2 kHz
const float    CONTROL_DT       = 0.0005f;          // s
const float    F_RELOJ          = 84000000.0f;      // DWT->CYCCNT: reloj de CPU (marca de tiempo de cada flanco)
const float    S_POR_CICLO      = 1.0f / F_RELOJ;   // (multiplicar es mucho más barato que dividir sin FPU)
#ifndef KP_SUAVE
#define KP_SUAVE 120.0f   // 1/s: corrige un error pequeño en ~8 ms. Probado 40-200 en el banco:
                          // más alto = arranque y parada más rápidos, pero pasa más ruido de regla
#endif
const float    FRAC_ACEL_CORR   = 0.8f;             // parte de la aceleración que se usa para recuperar
const int64_t  UN_PASO          = (int64_t)F_TIMER * 256;   // unidad de la fase del generador
const uint32_t ESPERA_MAX_TICKS = 1000 * TICKS_US;  // el generador revisa la velocidad al menos cada 1 ms
// Estimación de la velocidad de la regla: pendiente entre flancos, sobre al menos
// 4 flancos y 2 ms (ruido) y como mucho 50 ms (retraso: con más flancos, al
// frenar la mesa la estimación va por detrás y el motor se adelanta). Sin flancos en 20 ms
// (o en 3 intervalos) la mesa se da por parada.
const uint8_t  HIST_N           = 64;               // potencia de 2
#ifndef VEL_MIN_FLANCOS
#define VEL_MIN_FLANCOS 4
#endif
#ifndef VEL_MIN_S
#define VEL_MIN_S 0.002f
#endif
const float    VEL_MAX_S        = 0.050f;
const float    PARADA_S         = 0.020f;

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
// Al activar SYNC con la mesa parada no se sabe en qué punto entre dos lecturas
// de regla está (0..1 lectura). El primer flanco ocurre justo en el borde de una
// lectura: en él se cuenta media lectura en vez de una, y el error de arranque
// queda centrado (±0,5 lecturas) en vez de 0..1 lectura por delante.
volatile bool     syncPrimerFlanco  = false;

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

// Errores de la regla: transiciones imposibles (A y B cambian a la vez) = ruido
// eléctrico o flancos demasiado rápidos. Cada una puede ser un pulso perdido.
volatile uint32_t erroresRegla      = 0;

// Modo SUAVE: parámetros (los pone el bucle) y estado
volatile bool     modoSuave         = false;
volatile float    kPasosPulso       = 0;        // pasos por pulso de regla (= kEnt + kFrac/2^32)
volatile float    acelPasosS2       = 20000;    // aceleración máxima del motor (pasos/s²)
volatile float    velMaxPasosS      = 2667;     // velocidad máxima del motor (pasos/s)
volatile int32_t  velFisQ8          = 0;        // velocidad física mandada al generador (pasos/s · 256)
volatile int64_t  faseNCO           = 0;        // fracción de paso acumulada por el generador
volatile uint32_t ultimoIntervalo   = 0;        // ticks del último intervalo programado (para integrar)
volatile uint32_t ultimoEventoGen   = 0;        // instante (ciclos de CPU) de la última interrupción del generador
float             velFis            = 0;        // velocidad física actual (solo el lazo)
volatile float    velReglaPulsosS   = 0;        // última velocidad de regla estimada (pulsos/s, para la pantalla)
// Historial de flancos de la regla: instante (ciclos de CPU) y cuenta
volatile uint32_t histT[HIST_N];
volatile long     histC[HIST_N];
volatile uint32_t histTotal         = 0;        // flancos registrados desde el arranque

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
// Reloj de CPU (84 MHz) para fechar los flancos de la regla: contador de ciclos
// del DWT del Cortex-M3 (el CMSIS del core SAM de Arduino no define DWT)
#define REG_DWT_CTRL    (*(volatile uint32_t*)0xE0001000UL)
#define REG_DWT_CYCCNT  (*(volatile uint32_t*)0xE0001004UL)
static inline uint32_t relojCiclos() { return REG_DWT_CYCCNT; }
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
uint32_t relojCiclos();
#if !defined(HOST_ARDUINO_STUB)
static inline void noInterrupts() {}   // en el PC las "ISR" no interrumpen
static inline void interrupts()   {}
#endif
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
  uint8_t ant  = encUltimoEstado;
  int8_t  paso = QDEC[(ant << 2) | s];
  encUltimoEstado = s;
  if (!paso) {
    if (s != ant) erroresRegla++;   // A y B a la vez: transición imposible
    return;
  }

  long enc = encoderCount + paso;
  encoderCount = enc;

  // Marca de tiempo del flanco (para la velocidad del modo SUAVE)
  uint32_t h = histTotal;
  histT[h & (HIST_N - 1)] = relojCiclos();
  histC[h & (HIST_N - 1)] = enc;
  histTotal = h + 1;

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
  uint32_t ke = kEnt, kf = kFrac;
  if (syncPrimerFlanco) {                       // primer flanco: media lectura (ver arriba)
    kf = (kf >> 1) | ((ke & 1) << 31);
    ke >>= 1;
    syncPrimerFlanco = false;
  }
  uint32_t f = syncFrac, n;
  if (paso > 0) { n = f + kf; pasosPendientes += ke + (n < f); }   // acarreo
  else          { n = f - kf; pasosPendientes -= ke + (n > f); }   // préstamo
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

void generadorSuave();

void syncStepISR() {
  if (modoSuave) { generadorSuave(); return; }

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

// =====================================================================
//  MODO SUAVE
// =====================================================================

static inline void programarSuave(uint32_t ticks) {
  ultimoIntervalo = ticks;
  programarSiguiente(ticks);
}

// ---------------------------------------------------------------------
// Generador del modo SUAVE (sustituye a syncStepISR cuando modoSuave).
// Oscilador numérico: integra la velocidad mandada por el lazo y da un paso
// cada vez que la fase pasa de medio paso (redondeo: el motor está siempre en
// el paso más cercano a la posición mandada, no medio paso por detrás). Así los
// pasos salen equiespaciados a la velocidad mandada, sin arrancar y parar.
// Solo enteros (1 división de 64 bits por evento).
// ---------------------------------------------------------------------
void generadorSuave() {
  if (stepAlto) { pinStep(false); stepAlto = false; }
  ultimoEventoGen = relojCiclos();

  int32_t v = velFisQ8;
  int64_t f = faseNCO + (int64_t)v * ultimoIntervalo;   // integra el intervalo que acaba

  int8_t d = (f >= UN_PASO / 2) ? 1 : (f < -UN_PASO / 2) ? -1 : 0;
  if (d) {
    bool fwd = (d > 0);
    if (fwd != dirActualHigh) {
      // Cambio de sentido: DIR ahora y el paso tras DIR_SETUP (DM556S: >= 5 µs)
      pinDir(fwd);
      dirActualHigh = fwd;
      faseNCO = f;
      programarSuave(DIR_SETUP_TICKS);
      return;
    }
    faseNCO = f - d * UN_PASO;
    pinStep(true);
    stepAlto = true;
    int8_t s = (syncActive && !syncDirRight) ? -1 : 1;   // físico -> lógico
    pasosFisicosAcum += d;
    pasosDados       += d * s;
    programarSuave(PULSO_TICKS);                          // STEP alto 10 µs
    return;
  }

  faseNCO = f;
  // Tiempo hasta completar el siguiente paso a la velocidad actual (máx. 1 ms
  // para notar enseguida los cambios de velocidad del lazo)
  uint32_t t = ESPERA_MAX_TICKS;
  uint32_t av = (v >= 0) ? (uint32_t)v : (uint32_t)(-v);
  if (av) {
    int64_t falta = UN_PASO / 2 - ((v >= 0) ? f : -f);
    int64_t tt = falta / av + 1;
    if (tt < (int64_t)t) t = (uint32_t)tt;
  }
  if (t < PULSO_TICKS) t = PULSO_TICKS;                   // STEP bajo al menos 10 µs
  programarSuave(t);
}

// ---------------------------------------------------------------------
// Velocidad de la regla (pulsos/s) a partir del historial de flancos
// ---------------------------------------------------------------------
static float velocidadRegla(uint32_t ahora, uint32_t* tUltimo) {
  uint32_t total = histTotal;
  if (total < 2) { *tUltimo = ahora; return 0; }
  uint32_t validos = (total < HIST_N) ? total : HIST_N - 1;   // la más antigua puede estar escribiéndose
  uint32_t j = total - 1;
  uint32_t tj = histT[j & (HIST_N - 1)];
  long     cj = histC[j & (HIST_N - 1)];
  *tUltimo = tj;

  uint32_t i = j, ti = tj; long ci = cj;
  const uint32_t minC = (uint32_t)(VEL_MIN_S * F_RELOJ), maxC = (uint32_t)(VEL_MAX_S * F_RELOJ);
  while (j - i < validos - 1) {
    uint32_t tPrev = histT[(i - 1) & (HIST_N - 1)];
    if (tj - tPrev > maxC) break;                              // no más viejo que 50 ms
    i--; ti = tPrev; ci = histC[i & (HIST_N - 1)];
    long dc = cj - ci; if (dc < 0) dc = -dc;
    if (dc >= VEL_MIN_FLANCOS && tj - ti >= minC) break;       // ya hay suficientes
  }
  if (i == j) return 0;
  float dt = (tj - ti) * S_POR_CICLO;
  float vp = (dt > 0) ? (cj - ci) / dt : 0;                  // única división

  // Sin flancos, la velocidad no puede ser mayor que 1 flanco / tiempo sin flancos
  // (|vp|·sinFlancos <= 1), y si no llega ninguno en 20 ms (o en 3 intervalos,
  // sinFlancos·|dc| > 3·dt) la mesa está parada
  float sinFlancos = (ahora - tj) * S_POR_CICLO;
  float avp = vp < 0 ? -vp : vp;
  if (avp * sinFlancos > 1.0f) vp = (vp > 0 ? 1.0f : -1.0f) / sinFlancos;
  long dc = cj - ci; if (dc < 0) dc = -dc;
  if (sinFlancos > PARADA_S && sinFlancos * dc > 3 * dt) vp = 0;
  return vp;
}

// ---------------------------------------------------------------------
// Lazo del modo SUAVE (2 kHz). Calcula la velocidad del motor:
//   velocidad = velocidad de la regla x pasos/pulso      (feedforward)
//             + corrección del error de posición          (min(Kp·e, sqrt(2·a·e)))
// limitada en aceleración. La corrección por raíz recupera un retraso lo más
// rápido que permite el motor y llega sin pasarse.
// ---------------------------------------------------------------------
void controlSuave() {
  if (!modoSuave) { velFis = 0; velFisQ8 = 0; return; }

  long pend, dados; uint32_t frac, tGen; int64_t fase; int32_t vq; bool sync, der;
  noInterrupts();
  uint32_t ahora = relojCiclos();
  pend = pasosPendientes; dados = pasosDados; frac = syncFrac;
  fase = faseNCO; tGen = ultimoEventoGen; vq = velFisQ8; sync = syncActive; der = syncDirRight;
  interrupts();
  // La fase del generador es la de su última interrupción (hasta 1 ms antes):
  // se proyecta a ahora con la velocidad que lleva (2 ciclos de CPU = 1 tick)
  fase += (int64_t)vq * ((ahora - tGen) / 2);

  const float k    = kPasosPulso;
  const float acel = acelPasosS2;
  const float vmax = velMaxPasosS;
  const float s    = (sync && !der) ? -1.0f : 1.0f;           // lógico <-> físico

  // Velocidad de la regla (solo cuenta en SYNC)
  uint32_t tUlt;
  float vp = velocidadRegla(ahora, &tUlt);
  velReglaPulsosS = vp;
  if (!sync) vp = 0;

  // Objetivo continuo (con la fracción del punto fijo) extrapolado a ahora:
  // entre flancos la mesa sigue avanzando (como mucho 1 flanco)
  float objetivo = (float)pend + (frac * (1.0f / 4294967296.0f) - 0.5f);
  if (vp != 0) {
    float avance = vp * ((ahora - tUlt) * S_POR_CICLO);
    if (avance > 1) avance = 1;
    if (avance < -1) avance = -1;
    objetivo += k * avance;
  }

  // Sentido (lógico) del último movimiento de la regla
  static int8_t dirRegl = 0;
  if (!sync) dirRegl = 0;
  else if (vp > 0) dirRegl = 1;
  else if (vp < 0) dirRegl = -1;

  // Mesa parada tras moverse: está en algún punto entre la última lectura y la
  // siguiente (en el sentido en que iba). Si el motor ya está en ese tramo (más
  // medio paso, porque el motor solo puede estar en pasos enteros), se queda
  // donde está: no retrocede por la holgura del sinfín. Si se ha quedado atrás,
  // va a la mitad del tramo; si se ha pasado, vuelve al final del tramo.
  const float margen = k + 0.5f;                                // una lectura + medio paso
  if (sync && vp == 0 && dirRegl != 0) {
    float pos = (float)dados;
    float desde = objetivo;
    float dentro = (pos - desde) * dirRegl;                      // avance desde la última lectura
    if (dentro < 0)           objetivo = desde + 0.5f * k * dirRegl;
    else if (dentro > margen) objetivo = desde + margen * dirRegl;
    else                      objetivo = pos;
  }

  // Error: en marcha con la posición interpolada (paso + fase, fase en
  // [-0,5, 0,5)); parado, con la física, para acabar en el paso más cercano
  float posFis = (float)fase * (1.0f / (float)UN_PASO);        // fracción de paso física
  float err = (vp != 0) ? objetivo - ((float)dados + s * posFis) : objetivo - (float)dados;

  if (sync) {
    float e = err < 0 ? -err : err;
    retrasoActual = (uint32_t)e;
    if ((uint32_t)e > retrasoMax) retrasoMax = (uint32_t)e;
  }

  // corr = min(Kp·e, sqrt(2·a·e)). La raíz solo hace falta si Kp·e la supera,
  // es decir, (Kp·e)² > 2·a·e: con errores grandes (recuperar un retraso)
  float ae = err < 0 ? -err : err;
  float corr = KP_SUAVE * ae;
  float dosAE = 2.0f * FRAC_ACEL_CORR * acel * ae;
  if (corr * corr > dosAE) corr = sqrtf(dosAE);
  if (err < 0) corr = -corr;

  float deseadaLog = k * vp + corr;
  // Por delante menos de una lectura de regla en el sentido de la marcha: la mesa
  // puede estar ahí (la regla no lo distingue). Esperar en vez de retroceder.
  if (sync && dirRegl != 0 && deseadaLog * dirRegl < 0 && -err * dirRegl < margen) deseadaLog = 0;
  float deseada = s * deseadaLog;                              // física
  if (deseada >  vmax) deseada =  vmax;
  if (deseada < -vmax) deseada = -vmax;
  float dmax = acel * CONTROL_DT;
  float velAntes = velFis;
  float dv = deseada - velFis;
  if (dv >  dmax) dv =  dmax;
  if (dv < -dmax) dv = -dmax;
  velFis += dv;

  // Asentamiento: sin movimiento de regla, en el paso correcto y ya casi parado
  // (velocidad de ANTES de este tick <= dmax: pararse no supera la aceleración)
  float errFis = objetivo - (float)dados;
  if (vp == 0 && errFis <= 0.5f && errFis >= -0.5f && velAntes <= dmax && velAntes >= -dmax) {
    velFis = 0;
    noInterrupts();
    faseNCO = 0;
    interrupts();
  }
  velFisQ8 = (int32_t)(velFis * 256.0f);
}
