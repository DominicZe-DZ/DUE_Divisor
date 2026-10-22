// === INCLUDES ===
#include <Adafruit_GFX.h>
#include <MCUFRIEND_kbv.h>
#include <TouchScreen.h>
#include <DueFlashStorage.h>
#include "iconos.h"
#include "nucleo.h"   // ISR de la regla + generador de pasos (todo el tiempo real)

#define MINPRESSURE 200
#define MAXPRESSURE 1000

#define FLASH_GRADOS_MM          0
#define FLASH_GRADOS_PULS        4
#define FLASH_VELOCIDAD_MOTOR    8
#define FLASH_BACKLASH          12
#define FLASH_MICROSTEPPING     16
#define FLASH_REDUCTION         20
#define FLASH_DIENTES_Z         24
#define FLASH_BETA              28
#define FLASH_MODULO            32
#define FLASH_INVERSION_MM      36
#define FLASH_ACELERACION       40
#define FLASH_MODO              44

// === ESTADO DEL SISTEMA ===
enum SystemState { IDLE, MANUAL, SYNC };
SystemState currentState = IDLE;

// Touchscreen
const int XP = 6, XM = A2, YP = A1, YM = 7;
const int TS_LEFT = 887, TS_RT = 167, TS_TOP = 894, TS_BOT = 99;
TouchScreen ts = TouchScreen(XP, YP, XM, YM, 300);

// TFT
MCUFRIEND_kbv tft;
#define TFT_WIDTH  480
#define TFT_HEIGHT 320

// Flash
DueFlashStorage dueFlashStorage;

// Configuración de parámetros
float gradosPorMM = 1.00;
float gradosPorPulsacion = 1.00;
float gradosActuales = 0.0;
float mmActuales = 0.0;

float velocidadMotor = 400.0;  // rpm del motor a velocidad máxima
float aceleracionMotor = 100.0; // rev/s² del motor (modo SUAVE). Se mide con la prueba del menú Motor
float modoSeguimiento  = 0;     // 0 = CLÁSICO, 1 = SUAVE (float para guardarlo como el resto)

// Encoder
#define ENCODER_A 27
#define ENCODER_B 25

// Motor paso a paso
#define STEP_PIN 31
#define DIR_PIN 29

// Ajusta si tu driver considera RIGHT con LOW:
const uint8_t DIR_LEVEL_RIGHT = HIGH;

float microstepping = 2;
const int pasosPorVuelta = 200;
float reduction = 40; //El de Abraham es 40 y el mio es 90
float gradosPorPaso = 360.0 / (pasosPorVuelta * microstepping * reduction);

constexpr float PULSOS_POR_MM = 200.0f; // Regla 5 µm @ leyendo en cuadratura completa 4x

// =================== Backlash: configuración y estado ===================
// Valor introducido por menú 5 (compensación medida)
float  backlashSteps = 0;      // pasos de backlash
// En SYNC la inversión se detecta en la ISR de la regla (nucleo.h, con histéresis)
// =======================================================================

// Centrado horizontalmente (ajusta si hace falta según tamaño) Para no tener que recalcularlo siempre
float velocidadMMmin = 0.0;
char buffer[32]; // espacio suficiente para "    0.00  " + '\0'
int velX = 0;
int velY = 0;
bool redraw = true;

// Línea de estado de la pantalla SYNC: modo de seguimiento y errores de regla
uint32_t estadoMostrado = 0xFFFFFFFF;

// Aviso de seguimiento perdido en SYNC (ver avisoSeguimiento)
const uint32_t UMBRAL_RETRASO_PASOS = 5;
int8_t   avisoMostrado    = -1;          // -1 forzar repintado, 0 nada, 1 rojo, 2 amarillo
uint32_t avisoMaxMostrado = 0;
uint32_t retrasoEnCorte   = 0;           // máx. retraso con la mesa a velocidad estable (Reset lo borra)
uint8_t  muestrasEstables = 0;           // muestras de velocidad seguidas sin cambio (cada 200 ms)

// Prototipos explícitos (el generador automático del IDE falla con firmas largas o partidas)
void drawButton(int x, int y, int w, int h, uint16_t fillColor, const char* text, uint16_t textColor);
void repintadoLigero(float gradosMostrar, float mmActuales, float velocidadMMmin,
                     int gradosXNum, int gradosY, int mmXNum, int mmY, int velXn, int velYn);
void showCalculator(const char* title, float* target, int flashAddress, bool grados, int decimales);

// UI
struct MenuItem {
  String label;
  int x, y, w, h;
};

MenuItem menuItems[6] = {
  {"1. Grados por mm",        10,  10, 340, 40},
  {"2. Grados por pulsacion", 10,  60, 340, 40},
  {"3. Motor",                10, 110, 340, 40},
  {"4. Sincronizar",          10, 160, 340, 40},
  {"5. Backlash",             10, 210, 340, 40},
  {"6. Pasos y Reduccion",    10, 260, 340, 40}
};

// Calculadora de engranajes (arriba derecha)
const int CALC_BTN_X = 370;
const int CALC_BTN_Y = 10;
const int CALC_BTN_W = 100;
const int CALC_BTN_H = 90;
const int CALC_BTN_MARGIN = 10;

float dientesZ = 0.0;
float modulo = 0.0;
float anguloHelice = 0;

// Cambio de Derechas a Izquierdas
const int DER_IZQ_BTN_X = 370;
const int DER_IZQ_Y = 110;
const int DER_IZQ_W = 100;
const int DER_IZQ_H = 90;
const int DER_IZQ_MARGIN = 10;

// Estado del botón de sentido: syncDirRight (nucleo.h), por defecto Derecha

// --- Botón Intervalo(mm) ---
const int INTERVAL_BTN_X = 370;   // abajo a la derecha (hueco libre)
const int INTERVAL_BTN_Y = 210;
const int INTERVAL_BTN_W = 100;
const int INTERVAL_BTN_H = 90;

// Inversión automática por intervalos de mm (0 => desactivado)
float inversionCadaMM = 0.0f;     // la ISR usa su equivalente en pulsos (invPulsos)

// === SETUP ===
void setup() {
  Serial.begin(9600);
  Serial.setInterruptPriority(3);   // por debajo de regla (0), pasos (1) y lazo SUAVE (2)
  // Reloj de ciclos de CPU (84 MHz) para fechar los flancos de la regla
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  REG_DWT_CYCCNT = 0;
  REG_DWT_CTRL  |= 1;               // CYCCNTENA
  setupPins();
  setupVariables();      // ANTES de la UI: el menú pinta valores guardados (INV)
  prepararKSync();
  recalcularVelocidadMax();
  aplicarModo(modoSeguimiento >= 0.5f);
  setupEncoder();
  setupUI();
  setupTimers();
  currentState = IDLE;

  snprintf(buffer, sizeof(buffer), "Vel: %6.1f mm/min", velocidadMMmin);
  velX = (TFT_WIDTH - (strlen(buffer) * 18)) / 2;  // aprox. 18px por letra en size 3
  velY = 190;  // centro aproximado entre y=160 y y=250
}

// === LOOP ===
void loop() {
  handleUI();
  handleEncoderLogic();
  handleSyncLogic();
  updateStatus();
}

// === SETUP FUNCIONES ===
void setupPins() {
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(ENCODER_A, INPUT);
  pinMode(ENCODER_B, INPUT);

  // Registros PIO para las ISR
  stepPort = g_APinDescription[STEP_PIN].pPort;   stepMask = g_APinDescription[STEP_PIN].ulPin;
  dirPort  = g_APinDescription[DIR_PIN].pPort;    dirMask  = g_APinDescription[DIR_PIN].ulPin;
  encPortA = g_APinDescription[ENCODER_A].pPort;  encMaskA = g_APinDescription[ENCODER_A].ulPin;
  encPortB = g_APinDescription[ENCODER_B].pPort;  encMaskB = g_APinDescription[ENCODER_B].ulPin;
}

// Relación pasos/pulso de regla en punto fijo (FUERA de la ISR; aquí sí puede haber float)
void prepararKSync() {
  double k = (double)gradosPorMM / PULSOS_POR_MM / gradosPorPaso;
  if (!(k > 0)) k = 0;
  uint32_t ent  = (uint32_t)k;
  uint32_t frac = (uint32_t)((k - ent) * 4294967296.0);
  noInterrupts();
  kEnt  = ent;
  kFrac = frac;
  kPasosPulso = (float)k;          // la misma relación para el lazo SUAVE
  interrupts();
}

// Velocidad máxima y aceleración del motor a partir de rpm, rev/s² y micropasos.
// Acotado a lo que da el hardware (STEP necesita tiempo en alto y en bajo).
void recalcularVelocidadMax() {
  const float pasosRev = pasosPorVuelta * microstepping;
  float p = 60.0f * F_TIMER / (pasosRev * velocidadMotor);   // ticks (modo CLÁSICO)
  if (!(p >= PERIODO_MIN_HW_TICKS))  p = PERIODO_MIN_HW_TICKS;    // también NaN
  if (p > PERIODO_ARRANQUE_TICKS)    p = PERIODO_ARRANQUE_TICKS;
  float vmax = (float)F_TIMER / p;                            // pasos/s (modo SUAVE, mismo límite)
  float acel = aceleracionMotor * pasosRev;                   // pasos/s²
  if (!(acel >= 100.0f)) acel = 100.0f;                       // también NaN
  noInterrupts();
  periodoMinTicks = (uint32_t)p;
  velMaxPasosS    = vmax;
  acelPasosS2     = acel;
  interrupts();
}

// Cambia entre CLÁSICO y SUAVE. Solo con SYNC apagado y el motor parado.
bool aplicarModo(bool suave) {
  if (syncActive) return false;
  noInterrupts();
  bool parado = (pasosPendientes == pasosDados) && velFisQ8 == 0;
  if (parado) {
    modoSuave       = suave;
    pasosPendientes = pasosDados;
    velFis          = 0;
    velFisQ8        = 0;
    faseNCO         = 0;
    periodoTicks    = PERIODO_ARRANQUE_TICKS;
  }
  interrupts();
  return parado;
}

// Inversión automática: mm -> pulsos enteros para la ISR, sin disparar un cambio al configurarla
void prepararInversion() {
  long n = (inversionCadaMM > 0.0f) ? lroundf(inversionCadaMM * PULSOS_POR_MM) : 0;
  noInterrupts();
  invPulsos = n;
  long rel = encoderCount - encoderReferencia; if (rel < 0) rel = -rel;
  ultimoIndiceInversion = (n > 0) ? (rel + 2) / n : 0;
  interrupts();
}

// Backlash para la ISR (entero)
void prepararBacklash() {
  long b = (backlashSteps > 0) ? lroundf(backlashSteps) : 0;
  noInterrupts();
  backlashPasosSync = b;
  interrupts();
}

// Tras cambiar la relación con SYNC activo: el objetivo pasa a ser la posición actual
void realinearObjetivo() {
  noInterrupts();
  pasosPendientes  = pasosDados;
  syncFrac         = 0x80000000UL;
  syncPrimerFlanco = true;          // como al activar: la mesa está entre dos lecturas
  interrupts();
}

static inline IRQn_Type irqDePuerto(Pio* p) {
  if (p == PIOA) return PIOA_IRQn;
  if (p == PIOB) return PIOB_IRQn;
  if (p == PIOC) return PIOC_IRQn;
  return PIOD_IRQn;
}

void setupVariables(){
  gradosPorMM        = leerFloatFlash(FLASH_GRADOS_MM);
  if (isnan(gradosPorMM)) gradosPorMM = 1;

  gradosPorPulsacion = leerFloatFlash(FLASH_GRADOS_PULS);
  if (isnan(gradosPorPulsacion)) gradosPorPulsacion = 1;

  velocidadMotor     = leerFloatFlash(FLASH_VELOCIDAD_MOTOR);
  if (isnan(velocidadMotor)) velocidadMotor = 400;

  backlashSteps      = leerFloatFlash(FLASH_BACKLASH);
  if (isnan(backlashSteps)) backlashSteps = 0;

  microstepping      = leerFloatFlash(FLASH_MICROSTEPPING);
  if (isnan(microstepping)) microstepping = 2;

  reduction          = leerFloatFlash(FLASH_REDUCTION);
  if (isnan(reduction)) reduction = 90;

  inversionCadaMM    = leerFloatFlash(FLASH_INVERSION_MM);
  if (isnan(inversionCadaMM)) inversionCadaMM = 0.0f;

  aceleracionMotor   = leerFloatFlash(FLASH_ACELERACION);
  if (isnan(aceleracionMotor) || aceleracionMotor <= 0) aceleracionMotor = 100.0f;

  modoSeguimiento    = leerFloatFlash(FLASH_MODO);
  if (isnan(modoSeguimiento)) modoSeguimiento = 0;

  gradosPorPaso = 360.0f / (pasosPorVuelta * microstepping * reduction);

  prepararInversion();
  prepararBacklash();
}

void setupEncoder() {
  // Estado real de partida (la primera transición se cuenta bien)
  encUltimoEstado = ((encPortA->PIO_PDSR & encMaskA) ? 2 : 0) |
                    ((encPortB->PIO_PDSR & encMaskB) ? 1 : 0);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B), encoderISR, CHANGE);
  // Prioridad 0 (máxima): la regla no puede esperar a nadie
  NVIC_SetPriority(irqDePuerto(encPortA), 0);
  NVIC_SetPriority(irqDePuerto(encPortB), 0);
}

void setupUI() {
  uint16_t ID = tft.readID();
  tft.begin(ID);
  tft.setRotation(1);
  tft.fillScreen(TFT_BLACK);
  // Aquí se mantiene todo tu código gráfico intacto
  drawMenu();
}

// Generador de pasos en TC1 canal 0 (= Timer3 de DueTimer, TC3_IRQn), configurado a mano:
// cada interrupción programa la siguiente (programarSiguiente) en vez de un tick fijo.
void setupTimers() {
  // DIR en un nivel conocido antes de arrancar el generador
  pinDir(dirActualHigh);

  pmc_set_writeprotect(false);
  pmc_enable_periph_clk(ID_TC3);
  TC_Configure(TC1, 0, TC_CMR_WAVE | TC_CMR_WAVSEL_UP_RC | TC_CMR_TCCLKS_TIMER_CLOCK1);  // MCK/2 = 42 MHz
  TC_SetRC(TC1, 0, REPOSO_TICKS);
  TC1->TC_CHANNEL[0].TC_IER = TC_IER_CPCS;     // interrupción en el compare RC
  TC1->TC_CHANNEL[0].TC_IDR = ~TC_IER_CPCS;
  NVIC_SetPriority(TC3_IRQn, 1);               // justo por debajo de la regla
  NVIC_ClearPendingIRQ(TC3_IRQn);
  NVIC_EnableIRQ(TC3_IRQn);
  TC_Start(TC1, 0);

  setupTimerControl();
}

void TC3_Handler() {
  TC1->TC_CHANNEL[0].TC_SR;   // leer SR borra el flag
  syncStepISR();
}

// Lazo del modo SUAVE: TC1 canal 1 (TC4_IRQn) a 2 kHz, prioridad 2
void setupTimerControl() {
  pmc_enable_periph_clk(ID_TC4);
  TC_Configure(TC1, 1, TC_CMR_WAVE | TC_CMR_WAVSEL_UP_RC | TC_CMR_TCCLKS_TIMER_CLOCK1);  // 42 MHz
  TC_SetRC(TC1, 1, CONTROL_TICKS);
  TC1->TC_CHANNEL[1].TC_IER = TC_IER_CPCS;
  TC1->TC_CHANNEL[1].TC_IDR = ~TC_IER_CPCS;
  NVIC_SetPriority(TC4_IRQn, 2);               // por debajo de regla y generador
  NVIC_ClearPendingIRQ(TC4_IRQn);
  NVIC_EnableIRQ(TC4_IRQn);
  TC_Start(TC1, 1);
}

void TC4_Handler() {
  TC1->TC_CHANNEL[1].TC_SR;
  controlSuave();
}

// Espera a que se levante el dedo (y 30 ms sin toque). Sin esto, la misma
// pulsación que abre una pantalla "atraviesa" y pulsa lo que haya debajo en la
// pantalla nueva, y una pulsación larga cuenta dos veces (p. ej. dos divisiones).
void esperarSoltar() {
  unsigned long libre = millis(), t0 = libre;
  while (millis() - libre < 30 && millis() - t0 < 3000) {
    TSPoint p = ts.getPoint();
    pinMode(YP, OUTPUT);
    pinMode(XM, OUTPUT);
    if (p.z > MINPRESSURE && p.z < MAXPRESSURE) libre = millis();
  }
}

// === MANEJADORES MULTITAREA ===
void handleUI() {
  TSPoint p = ts.getPoint();
  pinMode(XM, OUTPUT);
  pinMode(YP, OUTPUT);

  // La inversión automática la hace la ISR: aquí solo se repinta el botón
  if (invCambio) { invCambio = false; drawDerIzqButton(); }

  if (p.z > MINPRESSURE && p.z < MAXPRESSURE) {
    int x = map(p.y, TS_TOP, TS_BOT, 0, TFT_WIDTH);
    int y = map(p.x, TS_LEFT, TS_RT, TFT_HEIGHT, 0);

    // --- Toque en Calc. ---
    if (x > CALC_BTN_X && x < (CALC_BTN_X + CALC_BTN_W) &&
        y > CALC_BTN_Y && y < (CALC_BTN_Y + CALC_BTN_H)) {
      showCalculator("Dientes (z)", &dientesZ, FLASH_DIENTES_Z, false, 2);
      showCalculator("Beta (grados)", &anguloHelice, FLASH_BETA, false, 2);
      showCalculator("Modulo (normal)", &modulo, FLASH_MODULO, false, 2);
      showHelicoidal();  // calcula y muestra gradosPorMM / gradosPorPulsacion
      escribirFloatFlash(FLASH_GRADOS_MM,   gradosPorMM);
      escribirFloatFlash(FLASH_GRADOS_PULS, gradosPorPulsacion);
      prepararKSync();   // gradosPorMM ha cambiado
      if (syncActive) realinearObjetivo();
      delay(200);
      drawMenu();
      return;
    }

    // --- Toque en botón Derecha/Izquierda ---
    if (x > DER_IZQ_BTN_X && x < (DER_IZQ_BTN_X + DER_IZQ_W) &&
        y > DER_IZQ_Y     && y < (DER_IZQ_Y     + DER_IZQ_H)) {
      noInterrupts();
      syncDirRight = !syncDirRight;    // alterna estado
      if (syncActive) compensarHolgura(dirRegla);   // el motor invierte físicamente
      interrupts();
      drawDerIzqButton();              // feedback inmediato
      esperarSoltar();                 // una pulsación = un cambio
      return;
    }

        // --- Toque en botón INV (mm) ---
    if (x > INTERVAL_BTN_X && x < (INTERVAL_BTN_X + INTERVAL_BTN_W) &&
        y > INTERVAL_BTN_Y && y < (INTERVAL_BTN_Y + INTERVAL_BTN_H)) {
      showCalculator("Inversion en X(mm)", &inversionCadaMM, FLASH_INVERSION_MM, false, 2);
      prepararInversion();
      drawIntervalButton();
      delay(150);
      drawMenu();
      return;
    }

    for (int i = 0; i < 6; i++) {
      if (x > menuItems[i].x && x < (menuItems[i].x + menuItems[i].w) &&
          y > menuItems[i].y && y < (menuItems[i].y + menuItems[i].h)) {

        switch (i) {
          case 0:
            // Configurar grados por mm
            showCalculator("Grados por mm", &gradosPorMM, FLASH_GRADOS_MM, true, 4);
            /*Necesario para que si cambiamos los grados el motor no se vuelva loco*/
            prepararKSync();   // nueva relación pasos/pulso para la ISR de la regla
            realinearObjetivo();
            drawMenu();  // <-- repinta el menú al volver
            break;
          case 1:
            // Configurar grados por pulsacion
            showCalculator("Grados por pulsacion", &gradosPorPulsacion, FLASH_GRADOS_PULS, true, 4);
            drawMenu();  // <-- repinta el menú al volver
            break;
          case 2:
            // Motor: velocidad, aceleración, modo de seguimiento y prueba de aceleración
            pantallaMotor();
            drawMenu();  // <-- repinta el menú al volver
            break;
          case 3:
            // Modo sincronizado
            currentState = SYNC;
            redraw = true; //Para repintar todo
            mostrarPantallaSincronizacion();
            drawMenu();  // <-- repinta el menú al volver
            break;
          case 4:
            // Ajuste de backlash del divisor (en grados)
            showCalculator("Backlash (pasos)", &backlashSteps, FLASH_BACKLASH, false, 2);
            prepararBacklash();
            drawMenu();   // repinta el menú al volver
            break;
          case 5:
            showCalculator("MicroStepping", &microstepping, FLASH_MICROSTEPPING, false, 2);  // Relacionado con el driver
            showCalculator("Reduccion", &reduction, FLASH_REDUCTION, false, 2);  // Relacionado con el divisor
            gradosPorPaso = 360.0 / (pasosPorVuelta * microstepping * reduction); // Recalculamos la relación
            prepararKSync();   // nueva relación pasos/pulso para la ISR de la regla
            if (syncActive) realinearObjetivo();
            recalcularVelocidadMax();  // el periodo depende de los micropasos
            drawMenu();   // repinta el menú al volver
            break;
        }
        delay(300); // Anti-rebote táctil
        break;
      }
    }
  }
}

void mostrarPantallaSincronizacion() {
   tft.fillScreen(TFT_BLACK);

  // Botones flechas
  int btnLeftX = 60, btnLeftY = 100, btnLeftW = 80, btnLeftH = 60;
  int btnRightX = 340, btnRightY = 100, btnRightW = 80, btnRightH = 60;

  // Botones Reset y Exit juntos abajo
  int btnResetX = 60, btnResetY = 250, btnResetW = 160, btnResetH = 50;
  int btnExitX = btnResetX + btnResetW + 40, btnExitY = 250, btnExitW = 160, btnExitH = 50;

  // Botón Sync arriba
  int btnSyncX = 60, btnSyncY = 30, btnSyncW = 360, btnSyncH = 50;

  // Área valores entre flechas
  int valAreaX = btnLeftX + btnLeftW; // 140
  int gradosY = 110;
  int mmY = 140;

  // Dibuja botones
  auto drawButtons = [&]() {
    uint16_t colorSync = syncActive ? TFT_GREEN : TFT_RED;
    const char* textSync = syncActive ? "SYNC" : "NOSYNC";
    drawButton(btnSyncX, btnSyncY, btnSyncW, btnSyncH, colorSync, textSync, TFT_BLACK);

    drawButton(btnLeftX, btnLeftY, btnLeftW, btnLeftH, TFT_CYAN, "<", TFT_BLACK);
    drawButton(btnRightX, btnRightY, btnRightW, btnRightH, TFT_CYAN, ">", TFT_BLACK);

    drawButton(btnResetX, btnResetY, btnResetW, btnResetH, TFT_ORANGE, "Reset", TFT_BLACK);
    drawButton(btnExitX, btnExitY, btnExitW, btnExitH, TFT_RED, "Exit", TFT_BLACK);
  };

  drawButtons();
  avisoMostrado = -1;   // repintar el aviso de seguimiento en esta pantalla
  estadoMostrado = 0xFFFFFFFF;   // y la línea de estado

  // Dibuja etiquetas fijas solo una vez
  tft.setTextSize(2);
  tft.setTextColor(TFT_WHITE);
  tft.setCursor(valAreaX + 10, gradosY);
  tft.print("Grados: ");
  tft.setCursor(valAreaX + 10, mmY);
  tft.print("mm: ");

  // Posición fija para números después de etiquetas
  int gradosXNum = valAreaX + 90;
  int mmXNum = valAreaX + 70;

  esperarSoltar();   // que la pulsación del menú no active nada aquí

  while (true) {
    TSPoint p = ts.getPoint();
    pinMode(YP, OUTPUT);
    pinMode(XM, OUTPUT);

    static unsigned long lastVelTime = 0;
    static long lastEncoderCount = 0;

    // Constantes (simple y claro)
    const uint16_t VEL_MS        = 200;     // refresco cada ~200 ms
    const float    DEADBAND_MMm  = 0.05f;   // silencio bajo 0.05 mm/min (opcional)

    unsigned long ahora = millis();  // Calculamos la velocidad mm/min
    if (ahora - lastVelTime >= VEL_MS) {
      long enc;
      noInterrupts();
      enc = encoderCount;            // leer UNA vez, atómicamente
      interrupts();

      long  deltaPulsos = enc - lastEncoderCount;
      float dt          = (ahora - lastVelTime) * 0.001f;     // s
      float v_mm_min    = (dt > 0.0f) ? (deltaPulsos / PULSOS_POR_MM) * (60.0f / dt)
                                      : velocidadMMmin;

      // Pequeña zona muerta para evitar parpadeo
      if (fabsf(v_mm_min) < DEADBAND_MMm) v_mm_min = 0.0f;

      // ¿Mesa a velocidad estable (cortando) o acelerando? ±10 % entre muestras
      bool estable = fabsf(v_mm_min) >= 1.0f &&
                     fabsf(v_mm_min - velocidadMMmin) <= 0.1f * fabsf(v_mm_min) + 1.0f;
      muestrasEstables = estable ? (muestrasEstables < 255 ? muestrasEstables + 1 : 255) : 0;

      velocidadMMmin   = v_mm_min;
      lastVelTime      = ahora;
      lastEncoderCount = enc;
    }

    // --- DRO: mm y grados (válido en SYNC y MANUAL) ---
    // 1) mm desde Reset (regla 5 µm @ 4× => 200 pulsos/mm)

    // Para que el Reset funcione, uso encoderReferencia.
    long enc, encRef;
    noInterrupts();
    enc = encoderCount;
    encRef = encoderReferencia;
    interrupts();

    mmActuales = (enc - encRef) / PULSOS_POR_MM;

    // --- Inversión automática: la hace la ISR de la regla; aquí solo se repinta ---
    if (invCambio) {
      invCambio = false;
      drawDerIzqButton();             // feedback
      Serial.println(syncDirRight ? "[AUTO-INV] Derecha" : "[AUTO-INV] Izquierda");
    }

    // --- DRO de grados: siempre pasos FÍSICOS (un solo generador para SYNC y MANUAL) ---
    long pRefFis, pFis;
    noInterrupts();
    pRefFis = pasosRefFisico;      // CERO del DRO
    pFis    = pasosFisicosAcum;    // acumulado físico
    interrupts();

    // Pasos relativos desde Reset
    long pasosRel       = pFis - pRefFis;

    // Si quieres circular 0..360, aplica mod; si prefieres signo real, no lo hagas
    const long PASOS_POR_VUELTA = (long)lroundf(360.0f / gradosPorPaso);
    long resto = pasosRel % PASOS_POR_VUELTA; if (resto < 0) resto += PASOS_POR_VUELTA;
    float gradosMostrar = resto * gradosPorPaso;   // (o: gradosMostrar = pasosRel * gradosPorPaso; con signo)

    // --- Backlash en SYNC: lo hace la ISR de la regla (nucleo.h) en cuanto la regla invierte ---

    repintadoLigero(gradosMostrar, mmActuales, velocidadMMmin,
                gradosXNum, gradosY, mmXNum, mmY, velX, velY);

    avisoSeguimiento();
    lineaEstado();

    if (p.z > MINPRESSURE && p.z < MAXPRESSURE) {
      int x = map(p.y, TS_TOP, TS_BOT, 0, TFT_WIDTH);
      int y = map(p.x, TS_LEFT, TS_RT, TFT_HEIGHT, 0);

      // BOTON SYNC
      if (x >= btnSyncX && x <= (btnSyncX + btnSyncW) && y >= btnSyncY && y <= (btnSyncY + btnSyncH)) {
        if (!syncActive) {
          // --- ACTIVAR SYNC: no mover nada ni cambiar ceros ---
          prepararKSync();

          // Todo se alinea ANTES de poner syncActive = true, con interrupciones paradas:
          // así ninguna ISR ve un estado a medias. A partir de aquí el objetivo
          // lo mueve la ISR de la regla, pulso a pulso.
          noInterrupts();
          syncFrac     = 0x80000000UL;              // redondeo al paso más cercano
          syncPrimerFlanco = true;                  // el primer flanco cuenta media lectura
          extremoRegla = encoderCount;              // referencia para detectar inversión de la regla
          syncActive   = true;
          interrupts();
        }
        else {
          // --- DESACTIVAR SYNC: el motor se queda donde está ---
          noInterrupts();
          syncActive      = false;
          pasosPendientes = pasosDados;   // sin cola pendiente
          interrupts();
        }
        // Feedback visual si quieres:
        drawButtons();
        esperarSoltar();   // una pulsación = un cambio (el motor lo mueve el timer)
        continue;
      }

      //BOTON IZQQUIERDA
      if (!syncActive && x >= btnLeftX && x <= (btnLeftX + btnLeftW) && y >= btnLeftY && y <= (btnLeftY + btnLeftH)) {
        // Solo se permite si NO estamos en modo sincronizado

        moverMotor(-gradosPorPulsacion); // Movemos el motor los grados por pulsación configurados
        Serial.println(String("Grados Pulsacion: ") + gradosPorPulsacion);
        drawButtons();
        esperarSoltar();   // una pulsación = una división
        continue;
      }

      //BOTON DERECHA
      if (!syncActive && x >= btnRightX && x <= (btnRightX + btnRightW) && y >= btnRightY && y <= (btnRightY + btnRightH)) {
        // Solo se permite si NO estamos en modo sincronizado

        moverMotor(gradosPorPulsacion);// Movemos el motor los grados por pulsación configurados
        drawButtons();
        esperarSoltar();   // una pulsación = una división
        continue;
      }

      //BOTON RESET
      if (x >= btnResetX && x <= (btnResetX + btnResetW) && y >= btnResetY && y <= (btnResetY + btnResetH)) {
        gradosActuales = 0.0;
        mmActuales = 0.0;

        noInterrupts();
        encoderReferencia     = encoderCount;
        pasosRefFisico        = pasosFisicosAcum;
        ultimoIndiceInversion = 0;    // mm = 0: sin inversión automática espuria al resetear
        erroresRegla          = 0;
        interrupts();
        retrasoEnCorte = 0;           // nueva pasada: se olvida el aviso de seguimiento

        drawButtons();
        esperarSoltar();
        continue;
      }

      //BOTON SALIR
      if (x >= btnExitX && x <= (btnExitX + btnExitW) && y >= btnExitY && y <= (btnExitY + btnExitH)) {
        esperarSoltar();
        return;
      }
    }

    // El motor lo mueve Timer3 (SYNC y MANUAL): el loop y la pantalla no frenan el movimiento.
  }
}

void handleEncoderLogic() {
  // Procesar encoder si es necesario
}

void handleSyncLogic() {
  if (currentState == SYNC) {
    // Lógica de sincronización
  }
}

void updateStatus() {
  // Actualizaciones a pantalla o debugging
}

char inputDigits[8];           // 3 enteros + '.' + 2 o 4 decimales
int numDigitos = 6;
int cursorPos = 0;

// Teclado numérico. 'grados': exige 0 < valor <= 360. 'decimales': 2 o 4.
void showCalculator(const char* title, float* target, int flashAddress, bool grados, int decimales) {
  const long escala = (decimales == 4) ? 10000L : 100L;
  numDigitos = 4 + decimales;
  float v0 = *target;
  if (isnan(v0) || v0 < 0) v0 = 0;
  long total = lroundf(v0 * escala);
  if (total > 1000L * escala - 1) total = 1000L * escala - 1;   // máximo 999.99(99)
  long entero = total / escala, decimal = total % escala;

  inputDigits[0] = '0' + (entero / 100) % 10;
  inputDigits[1] = '0' + (entero / 10) % 10;
  inputDigits[2] = '0' + (entero % 10);
  inputDigits[3] = '.';
  for (int i = numDigitos - 1; i >= 4; i--) { inputDigits[i] = '0' + decimal % 10; decimal /= 10; }
  cursorPos = 0;

  // UI fija
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_WHITE);
  tft.setTextSize(2);
  tft.setCursor(20, 10);
  tft.print(title);

  // Botones numéricos
  const char* labels[12] = { "7", "8", "9", "4", "5", "6", "1", "2", "3", ".", "0", "<" };
  for (int i = 0; i < 12; i++) {
    int col = i % 3;
    int row = i / 3;
    int bx = 40 + col * 100;
    int by = 120 + row * 45;
    tft.fillRect(bx, by, 80, 40, TFT_ORANGE);
    tft.drawRect(bx, by, 80, 40, TFT_WHITE);
    drawBoldTextCentered(labels[i], bx, by, 80, 40, TFT_BLACK);
  }

  // Dibujar botones OK y EXIT más grandes (100x60)
  int okX = 350, okY = 115, okW = 100, okH = 60;
  int exitX = 350, exitY = 180, exitW = 100, exitH = 60;

  tft.fillRect(okX, okY, okW, okH, TFT_GREEN);
  tft.drawRect(okX, okY, okW, okH, TFT_WHITE);

  tft.fillRect(exitX, exitY, exitW, exitH, TFT_RED);
  tft.drawRect(exitX, exitY, exitW, exitH, TFT_WHITE);

  // Llamadas para dibujar texto negrita centrado en los botones
  drawBoldTextCentered("OK", okX, okY, okW, okH, TFT_BLACK);
  drawBoldTextCentered("EXIT", exitX, exitY, exitW, exitH, TFT_BLACK);

  int arrowY = 66; // la vertical la puedes ajustar para que quede alineada con el número

  // Flecha izquierda (punta en x=40)
  tft.fillTriangle(
    40, arrowY,        // punta izquierda
    60, arrowY - 15,   // vértice superior derecho
    60, arrowY + 15,    // vértice inferior derecho
    TFT_CYAN
  );

  // Flecha derecha
  tft.fillTriangle(
    320, arrowY,
    300, arrowY - 15,
    300, arrowY + 15,
    TFT_CYAN
  );

  // Mostrar valor inicial (24 px por carácter a tamaño 4)
  auto drawValue = [&]() {
    int ancho  = numDigitos * 24;
    int startX = 40 + (280 - ancho) / 2;  // Posición centrada entre flechas
    int startY = 50;
    tft.fillRect(startX, startY, ancho, 32, TFT_BLACK);

    tft.setCursor(startX, startY);
    tft.setTextSize(4);
    for (int i = 0; i < numDigitos; i++) {
      tft.setTextColor(i == cursorPos ? TFT_YELLOW : TFT_GREEN);
      tft.print(inputDigits[i]);
    }
  };

  drawValue();
  esperarSoltar();   // que la pulsación que abrió el teclado no teclee nada

  // Bucle
  while (true) {
    TSPoint p = ts.getPoint();
    pinMode(YP, OUTPUT);
    pinMode(XM, OUTPUT);

    if (p.z > MINPRESSURE && p.z < MAXPRESSURE) {
      int x = map(p.y, TS_TOP, TS_BOT, 0, TFT_WIDTH);
      int y = map(p.x, TS_LEFT, TS_RT, TFT_HEIGHT, 0);

      // OK botón táctil
      if (x >= okX && x <= (okX + okW) && y >= okY && y <= (okY + okH)) {
        // Código para aceptar el valor...
        String result = "";
        for (int i = 0; i < numDigitos; i++) result += inputDigits[i];
        if (strchr(result.c_str(), '_') == nullptr) {  // no hay campos vacíos
          float val = result.toFloat();
          if(grados){
            if (val > 0.00 && val <= 360.00) {
              *target = val;
              escribirFloatFlash(flashAddress, val);
            }
          }else{
            *target = val;
            escribirFloatFlash(flashAddress, val);
          }
        }
        esperarSoltar();
        return;
      }

      // EXIT botón táctil
      if (x >= exitX && x <= (exitX + exitW) && y >= exitY && y <= (exitY + exitH)) {
        esperarSoltar();
        return;
      }

      // Flecha izquierda dibujada en x ~40, y ~66
      // Amplía zona táctil a un rectángulo de 80x60, centrado aprox en esa área:
      if (x >= 10 && x <= 90 && y >= 40 && y <= 100) {
        if (cursorPos > 0) {
          do { cursorPos--; } while (cursorPos == 3 && cursorPos > 0);
          drawValue();
        }
        esperarSoltar();
        continue;
      }

      // Flecha derecha dibujada en x ~320, y ~66
      // Amplía zona táctil a un rectángulo 80x60, centrado aprox en esa área:
      if (x >= 280 && x <= 360 && y >= 40 && y <= 100) {
        if (cursorPos < numDigitos - 1) {
          do { cursorPos++; } while (cursorPos == 3 && cursorPos < numDigitos - 1);
          drawValue();
        }
        esperarSoltar();
        continue;
      }

      // Botones numéricos
      for (int i = 0; i < 12; i++) {
        int col = i % 3;
        int row = i / 3;
        int bx = 40 + col * 100;
        int by = 120 + row * 45;
        if (x > bx && x < (bx + 80) && y > by && y < (by + 40)) {
          char c = labels[i][0];
          if (c >= '0' && c <= '9' && cursorPos < numDigitos) {
            inputDigits[cursorPos] = c;
            // Avanzar automáticamente
            do {
              cursorPos++;
            } while (cursorPos == 3 && cursorPos < numDigitos);
            drawValue();
          } else if (c == '<' && cursorPos < numDigitos) {
            inputDigits[cursorPos] = '_';
            drawValue();
          }
          break;
        }
      }

      esperarSoltar();   // una pulsación = una cifra
    }
  }
}

void drawBoldTextCentered(const char* text, int x, int y, int w, int h, uint16_t color) {
  tft.setTextSize(2);
  int16_t tbx, tby;
  uint16_t tbw, tbh;
  tft.getTextBounds(text, 0, 0, &tbx, &tby, &tbw, &tbh);
  int textX = x + (w - tbw) / 2 - tbx;
  int textY = y + (h - tbh) / 2 - tby;

  // Dibujar texto 4 veces para efecto negrita
  tft.setTextColor(color);
  tft.setCursor(textX, textY);
  tft.print(text);
  tft.setCursor(textX + 1, textY);
  tft.print(text);
  tft.setCursor(textX, textY + 1);
  tft.print(text);
  tft.setCursor(textX + 1, textY + 1);
  tft.print(text);
}


#define FLASH_START_PTR ((const byte*)IFLASH1_ADDR)   // misma zona que usa DueFlashStorage

float leerFloatFlash(int dir) {
  byte buf[4];
  for (int i = 0; i < 4; i++) {
    buf[i] = dueFlashStorage.read(dir + i);
  }
  float val;
  memcpy(&val, buf, sizeof(float));
  return val;
}

void escribirFloatFlash(int dir, float val) {
  byte buf[4];
  memcpy(buf, &val, sizeof(float));
  // Solo si cambia, y los 4 bytes en UNA escritura: todos los parámetros comparten
  // página de flash (~10.000 ciclos de borrado). Antes: 4 borrados por OK, aunque no cambiase.
  if (memcmp(buf, FLASH_START_PTR + dir, sizeof(float)) == 0) return;
  dueFlashStorage.write(dir, buf, sizeof(float));
}

void drawMenu() {
  tft.fillScreen(TFT_BLACK);
  tft.setTextSize(2);
  for (int i = 0; i < 6; i++) {
    tft.drawRect(menuItems[i].x, menuItems[i].y, menuItems[i].w, menuItems[i].h, TFT_WHITE);
    tft.setCursor(menuItems[i].x + 20, menuItems[i].y + 10);
    tft.setTextColor(TFT_WHITE);
    tft.print(menuItems[i].label);
  }
  // << NUEVO: botón Calc arriba-derecha >>
  drawCalcGearButton();
  drawDerIzqButton();
  drawIntervalButton();
}

void drawButton(int x, int y, int w, int h, uint16_t fillColor, const char* text, uint16_t textColor) {
  tft.fillRect(x, y, w, h, fillColor);
  tft.drawRect(x, y, w, h, TFT_WHITE);
  tft.setTextSize(2);
  int16_t tbx, tby;
  uint16_t tbw, tbh;
  tft.getTextBounds(text, 0, 0, &tbx, &tby, &tbw, &tbh);
  int textX = x + (w - tbw) / 2 - tbx;
  int textY = y + (h - tbh) / 2 - tby;
  tft.setCursor(textX, textY);
  tft.setTextColor(textColor);
  tft.print(text);
}

// --- Mover motor (MANUAL) con compensación de backlash ---
// 'grados' es relativo, puede ser positivo o negativo.
// Requiere: 'gradosPorPaso' (p.ej. 0.01°) y 'backlashSteps' (de menú 5) definidos globalmente.
// Solo cambia el objetivo: el movimiento lo hace syncStepISR() (nucleo.h).
void moverMotor(float grados) {
  // 1) convierte grados a pasos (redondeo correcto)
  long pasos = lroundf(grados / gradosPorPaso);   // mantiene el signo
  if (pasos == 0) return;                         // nada que hacer

  // 2) dirección solicitada: -1 / +1
  int8_t dirReq = (pasos > 0) ? +1 : -1;

  // 3) compensación solo si cambia el sentido respecto a la última orden manual
  static int8_t lastDirManual = 0;                // persiste entre llamadas
  long extra = 0;

  if (backlashSteps > 0 && dirReq != 0 && dirReq != lastDirManual) {
    // añade pasos de toma de holgura al objetivo...
    extra = dirReq * lroundf(backlashSteps);
    lastDirManual = dirReq;                       // nuevo sentido registrado
  }

  // 4) objetivo final: pasos solicitados + (eventual) compensación.
  //    Lo ejecuta Timer3 con rampa y frenada; en MANUAL lógico = físico, así que
  //    el cero del DRO se corre 'extra' para que NO cambie durante la toma de holgura.
  noInterrupts();
  pasosPendientes += pasos + extra;
  pasosRefFisico  += extra;
  interrupts();
}

// --- Aviso de seguimiento perdido (SYNC) ---
// El PAP no puede seguir aceleraciones de la mesa por encima de su rampa: es
// normal al acelerar en vacío. Por eso:
//   rojo     -> AHORA el motor va más de UMBRAL pasos por detrás de la regla
//               (temporal: desaparece al recuperar)
//   amarillo -> se ha perdido con la mesa a velocidad ESTABLE, es decir,
//               cortando: la pieza puede tener error. Se queda hasta Reset.
// La toma de holgura (backlash) no cuenta como pérdida.
void avisoSeguimiento() {
  static unsigned long ultimo = 0;
  unsigned long ahora = millis();
  if (ahora - ultimo < 100) return;      // 10 Hz: suficiente para el ojo, no carga el bucle
  ultimo = ahora;

  // Máximo retraso de la ventana de 100 ms (la ISR lo va subiendo; aquí se reinicia)
  uint32_t mx; long b;
  noInterrupts();
  mx = retrasoMax; retrasoMax = 0; b = backlashPasosSync;
  interrupts();
  const uint32_t umbral = UMBRAL_RETRASO_PASOS + (uint32_t)b;

  bool perdido = syncActive && mx > umbral;
  if (perdido && muestrasEstables >= 2 && mx > retrasoEnCorte) retrasoEnCorte = mx;

  int8_t   estado = perdido ? 1 : (syncActive && retrasoEnCorte > 0 ? 2 : 0);
  uint32_t valor  = (estado == 1) ? mx : retrasoEnCorte;
  if (estado == avisoMostrado && valor == avisoMaxMostrado) return;   // nada nuevo que pintar
  avisoMostrado = estado; avisoMaxMostrado = valor;

  const int y = 222;
  tft.fillRect(60, y, 360, 20, TFT_BLACK);
  if (estado == 0) return;
  char txt[40];
  if (estado == 1) snprintf(txt, sizeof(txt), "SEGUIMIENTO PERDIDO %lu pasos", (unsigned long)valor);
  else             snprintf(txt, sizeof(txt), "PERDIDA EN CORTE: max %lu", (unsigned long)valor);
  tft.setTextSize(2);
  tft.setTextColor(estado == 1 ? TFT_RED : TFT_YELLOW, TFT_BLACK);
  tft.setCursor(60, y);
  tft.print(txt);
}

// --- Línea de estado (pantalla SYNC): modo, avance máximo y errores de regla ---
// Avance máximo: la velocidad de mesa a la que el motor llega a su máximo con
// los grados/mm actuales. Por encima, el divisor NO puede seguir (aviso rojo).
// Un error de regla es una transición imposible (A y B cambian a la vez): ruido
// eléctrico (variador, cables del motor) o flancos demasiado rápidos. Cada uno
// puede ser un pulso perdido, es decir, un error PERMANENTE de sincronismo.
void lineaEstado() {
  static unsigned long ultimo = 0;
  unsigned long ahora = millis();
  if (ahora - ultimo < 250) return;
  ultimo = ahora;
  uint32_t err = erroresRegla;
  float k = kPasosPulso;
  uint32_t avanceMax = (k > 0) ? (uint32_t)(60.0f * velMaxPasosS / (PULSOS_POR_MM * k)) : 0;   // mm/min
  uint32_t clave = (err << 1) ^ (avanceMax << 12) ^ (modoSuave ? 1 : 0);
  if (clave == estadoMostrado) return;
  estadoMostrado = clave;

  tft.fillRect(0, 4, TFT_WIDTH, 20, TFT_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(modoSuave ? TFT_CYAN : TFT_WHITE, TFT_BLACK);
  tft.setCursor(60, 6);
  tft.print(modoSuave ? "SUAVE" : "CLASICO");
  char txt[40];
  if (err) {
    snprintf(txt, sizeof(txt), "ERRORES REGLA: %lu", (unsigned long)err);
    tft.setTextColor(TFT_RED, TFT_BLACK);
  } else if (avanceMax) {
    snprintf(txt, sizeof(txt), "Avance max %lu mm/min", (unsigned long)avanceMax);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
  } else {
    txt[0] = 0;
  }
  tft.setCursor(160, 6);
  tft.print(txt);
}

// =====================================================================
//  Menú MOTOR: velocidad, aceleración, modo de seguimiento, prueba
// =====================================================================
void pantallaMotor() {
  const int bx = 10, bw = 300, bh = 50;
  const int yVel = 50, yAcel = 110, yModo = 170, yPrueba = 230;
  const int sx = 330, sy = 230, sw = 140, sh = 50;
  const char* aviso = "";

  while (true) {
    // --- Pintado ---
    tft.fillScreen(TFT_BLACK);
    tft.setTextSize(2);
    tft.setTextColor(TFT_WHITE);
    tft.setCursor(10, 15);
    tft.print("MOTOR");

    char txt[40];
    snprintf(txt, sizeof(txt), "Velocidad: %.0f rpm", velocidadMotor);
    drawButton(bx, yVel, bw, bh, TFT_DARKGREY, txt, TFT_WHITE);
    snprintf(txt, sizeof(txt), "Acel.: %.0f rev/s2", aceleracionMotor);
    drawButton(bx, yAcel, bw, bh, TFT_DARKGREY, txt, TFT_WHITE);
    drawButton(bx, yModo, bw, bh, modoSuave ? TFT_CYAN : TFT_ORANGE,
               modoSuave ? "Modo: SUAVE" : "Modo: CLASICO", TFT_BLACK);
    drawButton(bx, yPrueba, bw, bh, TFT_DARKGREY, "Prueba aceleracion", TFT_WHITE);
    drawButton(sx, sy, sw, sh, TFT_RED, "Salir", TFT_BLACK);

    tft.setTextSize(1);
    tft.setTextColor(TFT_YELLOW);
    tft.setCursor(sx, yVel);
    tft.print(aviso);
    tft.setTextColor(TFT_WHITE);
    tft.setCursor(sx, yAcel);   tft.print("CLASICO: rampa de siempre");
    tft.setCursor(sx, yAcel + 12); tft.print("SUAVE: sigue la velocidad");
    tft.setCursor(sx, yAcel + 24); tft.print("de la regla, sin tirones");
    tft.setCursor(sx, yAcel + 36); tft.print("(usa la aceleracion)");

    // --- Espera un toque ---
    esperarSoltar();
    int x = 0, y = 0;
    while (true) {
      TSPoint p = ts.getPoint();
      pinMode(YP, OUTPUT);
      pinMode(XM, OUTPUT);
      if (p.z > MINPRESSURE && p.z < MAXPRESSURE) {
        x = map(p.y, TS_TOP, TS_BOT, 0, TFT_WIDTH);
        y = map(p.x, TS_LEFT, TS_RT, TFT_HEIGHT, 0);
        break;
      }
    }
    esperarSoltar();
    aviso = "";
    bool enX = (x >= bx && x <= bx + bw);

    if (enX && y >= yVel && y <= yVel + bh) {
      showCalculator("Velocidad Motor (rpm)", &velocidadMotor, FLASH_VELOCIDAD_MOTOR, false, 2);
      recalcularVelocidadMax();
    } else if (enX && y >= yAcel && y <= yAcel + bh) {
      showCalculator("Aceleracion (rev/s2)", &aceleracionMotor, FLASH_ACELERACION, false, 2);
      if (!(aceleracionMotor > 0)) { aceleracionMotor = 100.0f; escribirFloatFlash(FLASH_ACELERACION, aceleracionMotor); }
      recalcularVelocidadMax();
    } else if (enX && y >= yModo && y <= yModo + bh) {
      bool nuevo = !modoSuave;
      if (syncActive)               aviso = "Apaga SYNC para cambiar";
      else if (!aplicarModo(nuevo)) aviso = "Espera a que pare el motor";
      else {
        modoSeguimiento = nuevo ? 1.0f : 0.0f;
        escribirFloatFlash(FLASH_MODO, modoSeguimiento);
      }
    } else if (enX && y >= yPrueba && y <= yPrueba + bh) {
      if (!modoSuave)      aviso = "La prueba es del modo SUAVE";
      else if (syncActive) aviso = "Apaga SYNC para la prueba";
      else                 pruebaAceleracion();
    } else if (x >= sx && x <= sx + sw && y >= sy && y <= sy + sh) {
      return;
    }
  }
}

// --- Prueba de aceleración (modo SUAVE, SYNC apagado) ---
// 5 idas y vueltas de 10 vueltas de MOTOR con la aceleración configurada.
// Haz una marca en el eje del motor o en el acoplamiento (no en el divisor: la
// holgura del sinfín confundiría la medida). Si al terminar la marca no está
// exactamente donde empezó, el motor ha perdido pasos: baja la aceleración.
// Lo seguro es usar el 50-60 % de la máxima que no pierde pasos.
void pruebaAceleracion() {
  const int  CICLOS = 5;
  const long amplitud = lroundf(10.0f * pasosPorVuelta * microstepping);

  long origen;
  noInterrupts(); origen = pasosPendientes; interrupts();

  tft.fillScreen(TFT_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setCursor(10, 10);  tft.print("PRUEBA DE ACELERACION");
  tft.setCursor(10, 40);  tft.print("Marca el eje del MOTOR antes.");
  char txt[48];
  snprintf(txt, sizeof(txt), "%.0f rev/s2, 10 vueltas x %d", aceleracionMotor, CICLOS);
  tft.setCursor(10, 70);  tft.print(txt);
  tft.setCursor(10, 280); tft.print("Toca la pantalla para parar");
  esperarSoltar();   // el toque que la arranca no debe cancelarla

  bool cancelada = false;
  for (int c = 0; c < 2 * CICLOS && !cancelada; c++) {
    long destino = (c % 2 == 0) ? origen + amplitud : origen;
    noInterrupts(); pasosPendientes = destino; interrupts();
    snprintf(txt, sizeof(txt), "Ciclo %d de %d   ", c / 2 + 1, CICLOS);
    tft.setCursor(10, 130); tft.print(txt);

    // Espera a que llegue y pare (máx. 30 s por movimiento)
    unsigned long t0 = millis();
    while (millis() - t0 < 30000UL) {
      TSPoint p = ts.getPoint();
      pinMode(YP, OUTPUT);
      pinMode(XM, OUTPUT);
      if (p.z > MINPRESSURE && p.z < MAXPRESSURE) { cancelada = true; break; }
      long dados; int32_t v;
      noInterrupts(); dados = pasosDados; v = velFisQ8; interrupts();
      if (dados == destino && v == 0) break;
    }
  }

  // Siempre vuelve al origen
  noInterrupts(); pasosPendientes = origen; interrupts();
  unsigned long t0 = millis();
  while (millis() - t0 < 30000UL) {
    long dados; int32_t v;
    noInterrupts(); dados = pasosDados; v = velFisQ8; interrupts();
    if (dados == origen && v == 0) break;
    delay(5);
  }

  tft.setCursor(10, 160);
  tft.print(cancelada ? "Cancelada. De vuelta al origen." : "Terminada.");
  tft.setCursor(10, 190); tft.print("La marca debe estar EXACTA.");
  tft.setCursor(10, 220); tft.print("Si no: baja la aceleracion.");
  tft.setCursor(10, 280); tft.print("Toca para volver            ");
  esperarSoltar();   // si se canceló tocando, que ese toque no salga también
  while (true) {
    TSPoint p = ts.getPoint();
    pinMode(YP, OUTPUT);
    pinMode(XM, OUTPUT);
    if (p.z > MINPRESSURE && p.z < MAXPRESSURE) break;
  }
  esperarSoltar();
}

// Repitamos en cada iteración una cosa, para no saturar la cpu.
void repintadoLigero(float gradosMostrar, float mmActuales, float velocidadMMmin,
                     int gradosXNum, int gradosY, int mmXNum, int mmY, int velXn, int velYn)
{
  static unsigned long lastTick = 0;
  static uint8_t phase = 0;                 // 0=grados, 1=mm, 2=velocidad
  const uint16_t UI_TICK_MS = 333;          // cambia de campo cada ~333 ms

  unsigned long now = millis();
  if (now - lastTick < UI_TICK_MS) return;  // aún no toca
  lastTick = now;

  // Últimos valores mostrados (para no repintar si no cambian)
  static float shownGrados = -9999.0f;
  static float shownMM     = -9999.0f;
  static float shownVel    = -9999.0f;

  tft.setTextColor(TFT_WHITE, TFT_BLACK);  // texto blanco con fondo negro para borrar

  if (redraw) {
    tft.setTextColor(TFT_WHITE, TFT_BLACK);

    tft.setTextSize(2);
    snprintf(buffer, sizeof(buffer), " %6.2f  ", gradosMostrar);
    tft.setCursor(gradosXNum, gradosY);
    tft.print(buffer);

    snprintf(buffer, sizeof(buffer), " %7.2f  ", mmActuales);
    tft.setCursor(mmXNum, mmY);
    tft.print(buffer);

    tft.setTextSize(3);
    snprintf(buffer, sizeof(buffer), "Vel: %6.1f mm/min", velocidadMMmin);
    tft.setCursor(velX, velY);           // usa tus velX/velY precalculados
    tft.print(buffer);

    redraw  = false;
    return;
  }

  switch (phase) {
    case 0: { // ------- GRADOS -------
      if (fabsf(gradosMostrar - shownGrados) > 0.01f) {     // 1 paso = 0.01°
        tft.setTextSize(2);
        snprintf(buffer, sizeof(buffer), " %6.2f  ", gradosMostrar);
        tft.setCursor(gradosXNum, gradosY);
        tft.print(buffer);
        shownGrados = gradosMostrar;
      }
    } break;

    case 1: { // ------- MM -------
      if (fabsf(mmActuales - shownMM) > 0.01f) {            // 0.01 mm
        tft.setTextSize(2);
        snprintf(buffer, sizeof(buffer), " %7.2f  ", mmActuales);
        tft.setCursor(mmXNum, mmY);
        tft.print(buffer);
        shownMM = mmActuales;
      }
    } break;

    case 2: { // ------- VELOCIDAD -------
      if (fabsf(velocidadMMmin - shownVel) > 0.1f) {        // 0.1 mm/min
        tft.setTextSize(3);
        snprintf(buffer, sizeof(buffer), "Vel: %6.1f mm/min", velocidadMMmin);
        tft.setTextColor(TFT_WHITE, TFT_BLACK);
        tft.setCursor(velXn, velYn);
        tft.print(buffer);
        shownVel = velocidadMMmin;
      }
    } break;
  }

  phase = (phase + 1) % 3;   // siguiente campo para el próximo tick
}

//Botón para la calculadora
void drawCalcGearButton() {
  // Usa tus constantes
  const int x = CALC_BTN_X;
  const int y = CALC_BTN_Y;
  const int w = CALC_BTN_W;   // 100
  const int h = CALC_BTN_H;   // 100

  // Marco
  tft.drawRect(x, y, w, h, TFT_WHITE);

  // --- Icono engranaje (bitmap 32x32 PROGMEM) ---
  const int bw = 32;
  const int bh = 32;

  // lo centramos y lo subimos un poco para dejar sitio al texto
  const int bx = x + (w - bw) / 2;
  const int by = y + (h - bh) / 2 - 10;

  // Dibuja el bitmap en BLANCO
  // (TFT_eSPI / Adafruit_GFX): drawBitmap(x, y, bitmap, w, h, color)
  tft.drawBitmap(bx, by, GEAR_32x32, bw, bh, TFT_WHITE);

  // --- Texto "Calc" en la parte inferior, centrado ---
  tft.setTextSize(2);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  const char* label = "Calc";
  // tamaño aproximado (font por defecto a size 2 ≈ 12 px/char)
  const int textW = 4 * 12;
  const int tx = x + (w - textW) / 2;
  const int ty = y + h - 20;
  tft.setCursor(tx, ty);
  tft.print(label);
}

static inline float deg2rad(float d) { return d * (PI / 180.0f); }

void showHelicoidal()
{
// --- Cálculos ---
  const bool moduloEsNormal = true;        // <- si tu "modulo" ya es transversal, pon false
  const float beta = deg2rad(anguloHelice);
  const float cb = cos(beta);
  const float tb = tan(beta);

  // módulo transversal (m_t)
  const float mt = moduloEsNormal ? (modulo / (cb != 0.0f ? cb : 1.0f)) : modulo;

  // Diámetros
  const float mn          = moduloEsNormal ? modulo : modulo * cb;   // módulo normal
  const float d_primitivo = mt * dientesZ;        // d = m_t * Z
  const float d_exterior  = d_primitivo + 2.0f * mn;   // addendum = m_n

  // Avance de la hélice (β desde el eje): tan β = π·d / L  ->  L = π·d / tan β.
  // β = 0 (recto): avance infinito -> 0 °/mm (el divisor no gira con la mesa).
  const float lead = (fabs(tb) > 1e-6) ? (PI * d_primitivo / tb) : 0.0f;  // mm/vuelta
  gradosPorMM = (lead != 0.0f) ? (360.0f / lead) : 0.0f;      // deg/mm
  gradosPorPulsacion = (dientesZ != 0) ? (360.0f / dientesZ) : 0.0f;

  // Si quieres almacenar:
  // gradosPorMM_global     = gradosPorMM;
  // gradosPorDiente_global = gradosPorDiente;

  // --- Pintado pantalla ---
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextSize(2);

  int x = 10, y = 10, dy = 24;

  tft.setCursor(x, y);           tft.print("Calculadora Engranajes Helicoidales");           y += dy + 6;

  tft.setCursor(x, y);           tft.print("Z (dientes):    ");        tft.print(dientesZ);                y += dy;
  tft.setCursor(x, y);           tft.print("Beta (grados):  ");        tft.print(anguloHelice, 2);         y += dy;
  tft.setCursor(x, y);           tft.print("Modulo:         ");        tft.print(modulo, 3);
  tft.print(moduloEsNormal ? " (normal)" : " (transv.)");                                               y += dy + 6;

  tft.setCursor(x, y);           tft.print("Diametro Primitivo (mm): ");        tft.print(d_primitivo, 3);          y += dy;
  tft.setCursor(x, y);           tft.print("Diametro Exterior  (mm): ");        tft.print(d_exterior, 3);           y += dy;
  tft.setCursor(x, y);           tft.print("Avance x Vuelta (mm/v):  ");
  if (lead != 0.0f) tft.print(lead, 2); else tft.print("infinito (recto)");                                  y += dy + 6;

  tft.setCursor(x, y);           tft.print("grados / mm:         ");        tft.print(gradosPorMM, 6);          y += dy;
  tft.setCursor(x, y);           tft.print("grados / pulsacion:  ");        tft.print(gradosPorPulsacion, 6);      y += dy + 8;

  tft.setTextSize(2);
  tft.setCursor(x, tft.height() - 25);
  tft.print("Toque la pantalla para volver...");

  // --- Esperar toque para salir (usa tu mismo esquema de touch) ---
  // Ajusta 'ts', 'TSPoint', MINPRESSURE, MAXPRESSURE a lo que ya usas en tu código.
  esperarSoltar();
  while (true) {
    TSPoint p = ts.getPoint();

    // 🔧 MUY IMPORTANTE: restaurar pines compartidos con el TFT
    pinMode(YP, OUTPUT);
    pinMode(XM, OUTPUT);
    digitalWrite(YP, HIGH);
    digitalWrite(XM, HIGH);
    // (si usas también YM/XP, restáuralos igual según tu wiring)

    if (p.z > MINPRESSURE && p.z < MAXPRESSURE) {
      // esperar a soltar (antirrebote)
      do {
        p = ts.getPoint();
        // restaurar otra vez tras leer
        pinMode(YP, OUTPUT);
        pinMode(XM, OUTPUT);
        digitalWrite(YP, HIGH);
        digitalWrite(XM, HIGH);
        delay(10);
      } while (p.z > MINPRESSURE && p.z < MAXPRESSURE);
      break;
    }
    delay(10);
  }
}

void drawDerIzqButton() {
  // Fondo según estado
  uint16_t bg = syncDirRight ? TFT_GREEN : TFT_RED;
  tft.fillRect(DER_IZQ_BTN_X, DER_IZQ_Y, DER_IZQ_W, DER_IZQ_H, bg);
  tft.drawRect(DER_IZQ_BTN_X, DER_IZQ_Y, DER_IZQ_W, DER_IZQ_H, TFT_WHITE);

  // Flecha centrada
  int cx = DER_IZQ_BTN_X + DER_IZQ_W/2;
  int cy = DER_IZQ_Y    + DER_IZQ_H/2 - 10;

  if(syncDirRight == true) tft.drawLine(cx-28, cy, cx+28, cy, TFT_BLACK);
  else tft.drawLine(cx-28, cy, cx+28, cy, TFT_WHITE);


  if (syncDirRight) { // →
    tft.drawLine(cx+28, cy, cx+16, cy-10, TFT_BLACK);
    tft.drawLine(cx+28, cy, cx+16, cy+10, TFT_BLACK);
  } else {            // ←
    tft.drawLine(cx-28, cy, cx-16, cy-10, TFT_WHITE);
    tft.drawLine(cx-28, cy, cx-16, cy+10, TFT_WHITE);
  }
    // Etiqueta abajo
  tft.setTextSize(2);
  if(syncDirRight == true) tft.setTextColor(TFT_BLACK, bg);
  else tft.setTextColor(TFT_WHITE, bg);
  tft.setCursor(DER_IZQ_BTN_X + 35, DER_IZQ_Y + DER_IZQ_H - 22);
  tft.print(syncDirRight ? "DER" : "IZQ");
}

void drawIntervalButton() {
  tft.fillRect(INTERVAL_BTN_X, INTERVAL_BTN_Y, INTERVAL_BTN_W, INTERVAL_BTN_H, TFT_DARKGREY);
  tft.drawRect(INTERVAL_BTN_X, INTERVAL_BTN_Y, INTERVAL_BTN_W, INTERVAL_BTN_H, TFT_WHITE);

  tft.setTextSize(2);
  drawBoldTextCentered("INV (mm)", INTERVAL_BTN_X, INTERVAL_BTN_Y, INTERVAL_BTN_W, 24, TFT_WHITE);

  char buf[20];
  if (inversionCadaMM > 0.0f) snprintf(buf, sizeof(buf), "%.2f", inversionCadaMM);
  else snprintf(buf, sizeof(buf), "OFF");

  drawBoldTextCentered(buf, INTERVAL_BTN_X, INTERVAL_BTN_Y+24, INTERVAL_BTN_W, INTERVAL_BTN_H-24, TFT_YELLOW);
}
