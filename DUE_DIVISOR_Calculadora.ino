// === INCLUDES ===
#include <Adafruit_GFX.h>
#include <MCUFRIEND_kbv.h>
#include <TouchScreen.h>
#include <DueFlashStorage.h>
#include <AccelStepper.h>
#include <DueTimer.h>
#include "iconos.h"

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
volatile bool syncActive = false;
float gradosActuales = 0.0;
float mmActuales = 0.0;
long encoderReferencia = 0;
long pasosReferencia = 0;
volatile long encoderCount = 0;

float velocidadMotor = 400.0;  // Valor inicial deseado (ejemplo: 100 rpm)
volatile uint32_t velocidadPeriodoMinima = 375;  // tiempo entre pasos en µs que son unas 400rpms (ENTERO: la ISR lo compara)

// Encoder
#define ENCODER_A 27
#define ENCODER_B 25

// Motor paso a paso
#define STEP_PIN 31
#define DIR_PIN 29

// Ajusta si tu driver considera RIGHT con LOW:
const uint8_t DIR_LEVEL_RIGHT = HIGH;

AccelStepper motor(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);
float microstepping = 2;
const int pasosPorVuelta = 200;
float reduction = 40; //El de Abraham es 40 y el mio es 90
float gradosPorPaso = 360.0 / (pasosPorVuelta * microstepping * reduction);

volatile long pasosPendientes = 0;   // pasos totales a dar
volatile long pasosDados = 0;        // pasos ya dados
volatile bool syncDirection = true;  // true = adelante, false = atrás
volatile long syncOffsetSteps = 0;   // offset interno para SYNC

volatile long pasosFisicosAcum = 0;   // ya lo usas si cambiaste el DRO a “físico”
volatile long pasosRefFisico   = 0;   // CERO del DRO físico

// --- Objetivo SYNC en tiempo real: lo actualiza la ISR de la regla en cada pulso ---
// pasos por pulso = kEnt + kFrac/2^32 (punto fijo). Por pulso: una suma de 32 bits + acarreo.
volatile uint32_t kEnt     = 0;
volatile uint32_t kFrac    = 0;
volatile uint32_t syncFrac = 0x80000000UL;   // fracción acumulada (empieza en 0,5 = redondeo)

// --- Acceso directo a registros PIO (digitalRead/digitalWrite son lentos para una ISR) ---
Pio* stepPort = nullptr;  uint32_t stepMask = 0;
Pio* dirPort  = nullptr;  uint32_t dirMask  = 0;
Pio* encPortA = nullptr;  uint32_t encMaskA = 0;
Pio* encPortB = nullptr;  uint32_t encMaskB = 0;
volatile uint8_t encUltimoEstado = 0;
volatile bool    stepAlto        = false;   // STEP en alto: se baja en el siguiente tick
volatile bool    dirActualHigh   = false;   // nivel actual del pin DIR

constexpr float PULSOS_POR_MM = 200.0f; // Regla 5 µm @ leyendo en cuadratura completa 4x

// =================== Backlash: configuración y estado ===================
// Valor introducido por menú 5 (compensación medida)
float  backlashSteps = 0;      // pasos de backlash

// Estado para detección robusta de inversión en SYNC
int8_t         lastDirSync   = 0;    // -1, 0, +1
unsigned long  lastCompMs    = 0;    // lockout temporal tras compensar

// Umbrales anti-ruido (ajustables)
const long     REV_ARM_STEPS_MIN  = 3;     // mín. error en pasos para armar inversión
const float    VEL_MIN_MM_MIN     = 1.0f;  // mín. velocidad mm/min para considerar movimiento real
const uint16_t COMP_LOCKOUT_MS    = 300;   // ny o re-compensar durante 300 ms
// =======================================================================

// Centrado horizontalmente (ajusta si hace falta según tamaño) Para no tener que recalcularlo siempre
float velocidadMMmin = 0.0;
char buffer[32]; // espacio suficiente para "    0.00  " + '\0'
int velX = 0;
int velY = 0;
bool redraw = true;

// UI
struct MenuItem {
  String label;
  int x, y, w, h;
};

MenuItem menuItems[6] = {
  {"1. Grados por mm",        10,  10, 340, 40},
  {"2. Grados por pulsacion", 10,  60, 340, 40},
  {"3. Velocidad Motor",      10, 110, 340, 40},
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

// Estado del botón de sentido (true=Derecha, false=Izquierda)
volatile bool syncDirRight = true;   // por defecto Derecha (lo lee la ISR)
inline int syncDirSign() { return syncDirRight ? +1 : -1; }

// --- Botón Intervalo(mm) ---
const int INTERVAL_BTN_X = 370;   // abajo a la derecha (hueco libre)
const int INTERVAL_BTN_Y = 210;
const int INTERVAL_BTN_W = 100;
const int INTERVAL_BTN_H = 90;

// Inversión automática por intervalos de mm (0 => desactivado)
float inversionCadaMM = 0.0f;
int   ultimoIndiceInversion = 0;   // floor(|mm|/inversionCadaMM)

// === SETUP ===
void setup() {
  Serial.begin(9600);
  setupPins();
  setupMotor();
  setupEncoder();
  setupUI();
  setupTimers();
  setupVariables();
  prepararKSync();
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

  gradosPorPaso = 360.0f / (pasosPorVuelta * microstepping * reduction);
}

void setupMotor() {
  const float sps = (velocidadMotor * 200.0f * microstepping) / 60.0f;
  motor.setMaxSpeed(sps);
  motor.setSpeed(sps);
  motor.setAcceleration(500);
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

volatile unsigned long velocidadPeriodo = 3000; // microsegundos entre pasos, variable que define la velocidad actual
volatile unsigned long acumuladorMicros = 0;    // acumulador de tiempo en microsegundos
volatile unsigned long tiempoISR = 100;         // periodo fijo del timer (ejemplo 100us)

void setupTimers() {
  Timer3.attachInterrupt(syncStepISR).start(tiempoISR); // cada 100 microsegundos como inicio
  NVIC_SetPriority(TC3_IRQn, 1);   // Timer3 = TC3: justo por debajo de la regla
  // Ya no hace falta Timer2: el pulso STEP se baja en el siguiente tick de Timer3 (100 µs)
}

// Tabla de cuadratura 4x: índice = (anterior << 2) | nuevo  (A = bit1, B = bit0)
// Mismas transiciones que tu switch: +1 / -1 válidas, 0 sin cambio o inválida (glitch)
static const int8_t QDEC[16] = {
   0, +1, -1,  0,
  -1,  0,  0, +1,
  +1,  0,  0, -1,
   0, -1, +1,  0
};

void encoderISR() {
  // Lectura directa del puerto (25 y 27 están los dos en PIOD: una sola lectura)
  uint32_t ra = encPortA->PIO_PDSR;
  uint32_t rb = (encPortB == encPortA) ? ra : encPortB->PIO_PDSR;
  uint8_t  s  = ((ra & encMaskA) ? 2 : 0) | ((rb & encMaskB) ? 1 : 0);
  int8_t paso = QDEC[(encUltimoEstado << 2) | s];
  encUltimoEstado = s;
  if (!paso) return;

  encoderCount += paso;
  if (!syncActive) return;

  // Objetivo SYNC en tiempo real: ± (kEnt + kFrac/2^32) pasos por pulso, con acarreo
  uint32_t f = syncFrac, n;
  if (paso > 0) { n = f + kFrac; pasosPendientes += kEnt + (n < f); }   // acarreo
  else          { n = f - kFrac; pasosPendientes -= kEnt + (n > f); }   // préstamo
  syncFrac = n;
}


void syncStepISR() {
  // Fin del pulso STEP del tick anterior (pulso de 100 µs; DM556S pide ≥2,5 µs)
  if (stepAlto) { stepPort->PIO_CODR = stepMask; stepAlto = false; }

  if (!syncActive) return;

  acumuladorMicros += tiempoISR;
  if (acumuladorMicros < velocidadPeriodo) {
    return; // aún no toca dar paso, esperar acumulación
  }
  acumuladorMicros -= velocidadPeriodo; // conserva el sobrante (antes se perdía con = 0)

  long diferencia = pasosPendientes - pasosDados;

  if (diferencia == 0) {
    // Sin pasos pendientes: decelera al mismo ritmo que acelera, sin volver de golpe a 3000
    if (velocidadPeriodo < 3000) velocidadPeriodo += 20;
    acumuladorMicros = 0;
    return;
  }

  // Control de aceleración suave:
  if (velocidadPeriodo > velocidadPeriodoMinima) {    // límite de velocidad máxima (mínimo período)
    velocidadPeriodo -= 20;                           // acelerar disminuyendo el período (más rápido)
  }

  // Dirección LÓGICA que reduce el error (no se toca)
  bool forward_logic = (diferencia > 0);

  // Dirección FÍSICA (lo que sale por DIR) -> SOLO aquí aplica el botón
  bool forward_phys = syncDirRight ? forward_logic : !forward_logic;

  // DIR solo se escribe si cambia. Si cambia, el paso sale en el siguiente tick
  // (100 µs después): el DM556S necesita ≥5 µs entre DIR y STEP.
  if (forward_phys != dirActualHigh) {
    if (forward_phys) dirPort->PIO_SODR = dirMask; else dirPort->PIO_CODR = dirMask;
    dirActualHigh = forward_phys;
    acumuladorMicros = velocidadPeriodo - tiempoISR;   // dispara en el próximo tick
    return;
  }

  // Pulso STEP por registro (se baja en el siguiente tick)
  stepPort->PIO_SODR = stepMask;
  stepAlto = true;

  // Un paso menos que dar, tenemos en cuenta la dirección lógica, no la física.
  pasosDados += forward_logic ? 1 : -1;

  // >>> DRO: cuenta pasos según la dirección FÍSICA real (HIGH = DIR_LEVEL_RIGHT)
  pasosFisicosAcum += forward_phys ? +1 : -1;
}

// === MANEJADORES MULTITAREA ===
void handleUI() {
  TSPoint p = ts.getPoint();
  pinMode(XM, OUTPUT);
  pinMode(YP, OUTPUT);

  if (p.z > MINPRESSURE && p.z < MAXPRESSURE) {
    int x = map(p.y, TS_TOP, TS_BOT, 0, TFT_WIDTH);
    int y = map(p.x, TS_LEFT, TS_RT, TFT_HEIGHT, 0);

    // --- Toque en Calc. ---
    if (x > CALC_BTN_X && x < (CALC_BTN_X + CALC_BTN_W) &&
        y > CALC_BTN_Y && y < (CALC_BTN_Y + CALC_BTN_H)) {
      showCalculator("Dientes (z)", &dientesZ, FLASH_DIENTES_Z, false);
      showCalculator("Beta", &anguloHelice, FLASH_BETA, false);
      showCalculator("Modulo(normal)", &modulo, FLASH_MODULO, false);
      CalculadoraHelicoidal();
      showHelicoidal();
      prepararKSync();   // gradosPorMM ha cambiado
      delay(200);
      drawMenu();
      return;
    }

    // --- Toque en botón Derecha/Izquierda ---
    if (x > DER_IZQ_BTN_X && x < (DER_IZQ_BTN_X + DER_IZQ_W) &&
        y > DER_IZQ_Y     && y < (DER_IZQ_Y     + DER_IZQ_H)) {
      syncDirRight = !syncDirRight;    // alterna estado
      drawDerIzqButton();              // feedback inmediato
      delay(120);
      return;
    }

        // --- Toque en botón INV (mm) ---
    if (x > INTERVAL_BTN_X && x < (INTERVAL_BTN_X + INTERVAL_BTN_W) &&
        y > INTERVAL_BTN_Y && y < (INTERVAL_BTN_Y + INTERVAL_BTN_H)) {
      showCalculator("Inversion en X(mm)", &inversionCadaMM, FLASH_INVERSION_MM, false);
      int idx = 0;
      if (inversionCadaMM > 0.0f) {
        float mmAbs = fabsf(mmActuales);
        idx = (int)floor((mmAbs + 0.01f) / inversionCadaMM);
      }
      ultimoIndiceInversion = idx;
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
            showCalculator("Grados por mm", &gradosPorMM, FLASH_GRADOS_MM, true);
            /*Necesario para que si cambiamos los grados el motor no se vuelva loco*/
            pasosPendientes = pasosDados;
            prepararKSync();   // nueva relación pasos/pulso para la ISR de la regla
            drawMenu();  // <-- repinta el menú al volver
            break;
          case 1:
            // Configurar grados por pulsacion
            showCalculator("Grados por pulsacion", &gradosPorPulsacion, FLASH_GRADOS_PULS, true);
            drawMenu();  // <-- repinta el menú al volver
            break;
          case 2:
            // Pantalla para configurar aceleracion
            showCalculator("Velocidad Motor", &velocidadMotor, FLASH_VELOCIDAD_MOTOR, false);
            velocidadPeriodoMinima = (unsigned long)(60000000UL / (pasosPorVuelta * microstepping * velocidadMotor));
            Serial.println(velocidadPeriodoMinima);
            setupMotor(); //Podría cambiar los datos de velocidad
            drawMenu();  // <-- repinta el menú al volver
            break;
          case 3:
            // Modo sincronizado
            currentState = SYNC;
            redraw = true; //Para repintar todo
            motor.moveTo(motor.currentPosition());          // target = posición actual
            mostrarPantallaSincronizacion();
            drawMenu();  // <-- repinta el menú al volver
            break;
          case 4:
            // Ajuste de backlash del divisor (en grados)
            showCalculator("Backlash (pasos)", &backlashSteps, FLASH_BACKLASH, false);  // 2 decimales suele bastar
            drawMenu();   // repinta el menú al volver
            break;
          case 5:
            showCalculator("MicroStepping", &microstepping, FLASH_MICROSTEPPING, false);  // Relacionado con el driver
            showCalculator("Reduccion", &reduction, FLASH_REDUCTION, false);  // Relacionado con el divisor
            gradosPorPaso = 360.0 / (pasosPorVuelta * microstepping * reduction); // Recalculamos la relación
            prepararKSync();   // nueva relación pasos/pulso para la ISR de la regla
            setupMotor(); //Podría cambiar los datos de velocidad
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

  // Variables estáticas para recordar valores previos y evitar redibujos innecesarios
  static float lastGrados = -1.0;
  static float lastMM = -1.0;

  drawButtons();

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

  char buffer[32]; // espacio suficiente para "    0.00  " + '\0'

  while (true) {
    TSPoint p = ts.getPoint();
    pinMode(YP, OUTPUT);
    pinMode(XM, OUTPUT);

    static unsigned long lastVelTime = 0;
    static long lastEncoderCount = 0;
    static float lastVelocidad = -1000.0;  // valor inicial muy diferente para forzar primera actualización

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

    // --- Inversión automática por intervalos de mm ---
    if (inversionCadaMM > 0.0f) {
      float mmAbs = fabsf(mmActuales);
      int idx = (int)floor((mmAbs + 0.01f) / inversionCadaMM); // 20.01, 40.01, ...
      if (idx != ultimoIndiceInversion) {
        syncDirRight = !syncDirRight;   // equivale a DER_IZQ_BTN
        drawDerIzqButton();             // feedback inmediato
        ultimoIndiceInversion = idx;
        Serial.println(syncDirRight ? "[AUTO-INV] Derecha" : "[AUTO-INV] Izquierda");
      }
    }

    // --- DRO de grados (SYNC = físico, MANUAL = AccelStepper) ---
    bool s; long pRefLog, pRefFis, pFis;
    noInterrupts();
    s       = syncActive;
    pRefLog = pasosReferencia;     // referencia lógica (manual / control)
    pRefFis = pasosRefFisico;      // referencia física (solo DRO)
    pFis    = pasosFisicosAcum;    // acumulado físico
    interrupts();

    long pasosNow       = s ? pFis : motor.currentPosition();
    long pasosRefUsados = s ? pRefFis : pRefLog;
    // Pasos relativos desde Reset
    long pasosRel       = pasosNow - pasosRefUsados;

    // Si quieres circular 0..360, aplica mod; si prefieres signo real, no lo hagas
    const long PASOS_POR_VUELTA = (long)lroundf(360.0f / gradosPorPaso);
    long resto = pasosRel % PASOS_POR_VUELTA; if (resto < 0) resto += PASOS_POR_VUELTA;
    float gradosMostrar = resto * gradosPorPaso;   // (o: gradosMostrar = pasosRel * gradosPorPaso; con signo)

    // --- Compensación de backlash en SYNC (robusta, anti-ruido) ---
    if (syncActive && backlashSteps > 0) {
      long errSteps;   // error = pasos que faltan por dar
      noInterrupts();
      errSteps = pasosPendientes - pasosDados;   // signo del movimiento pedido
      interrupts();

      // Dirección “deseada” por el control: -1, 0, +1
      int8_t dir = (errSteps > 0) ? +1 : (errSteps < 0) ? -1 : 0;

      // Umbrales anti-ruido
      long  armSteps = (backlashSteps/4 > REV_ARM_STEPS_MIN) ? (backlashSteps/4) : REV_ARM_STEPS_MIN;
      bool  magnitude_ok = (labs(errSteps) >= armSteps);          // no armes con errores pequeñitos
      bool  speed_ok     = (fabsf(velocidadMMmin) >= VEL_MIN_MM_MIN); // evita jitter con mesa parada
      bool  time_ok      = (millis() - lastCompMs) >= COMP_LOCKOUT_MS; // lockout temporal

      // ¿Cambio real de sentido?
      bool reversal = (dir != 0) && (dir != lastDirSync);

      if (reversal && magnitude_ok && speed_ok && time_ok) {
        // 1) Empuja el objetivo 'pasosPendientes' con los pasos de holgura…
        // 2) …y corrige 'pasosReferencia' para que el DRO NO cambie al tomar holgura.
        noInterrupts();
        pasosPendientes += dir * backlashSteps;   // el motor tomará holgura primero
        pasosReferencia += dir * backlashSteps;   // el DRO sigue “quieto” durante esa toma
        pasosRefFisico  += dir * backlashSteps;   // << evita que el DRO cambie por la holgura
        interrupts();

        lastCompMs  = millis();   // arranca lockout
        lastDirSync = dir;        // recuerda el nuevo sentido
      } else if (dir != 0) {
        // Movimiento “normal”: solo actualiza el sentido recordado
        lastDirSync = dir;
      }
    }

    repintadoLigero(gradosMostrar, mmActuales, velocidadMMmin,
                gradosXNum, gradosY, mmXNum, mmY, velX, velY);

    if (p.z > MINPRESSURE && p.z < MAXPRESSURE) {
      int x = map(p.y, TS_TOP, TS_BOT, 0, TFT_WIDTH);
      int y = map(p.x, TS_LEFT, TS_RT, TFT_HEIGHT, 0);

      // BOTON SYNC
      if (x >= btnSyncX && x <= (btnSyncX + btnSyncW) && y >= btnSyncY && y <= (btnSyncY + btnSyncH)) {
        if (!syncActive) {
          // --- ACTIVAR SYNC: no mover nada ni cambiar ceros ---
          motor.stop();  // suelta AccelStepper por si tenía un perfil activo
          prepararKSync();

          // Todo se alinea ANTES de poner syncActive = true, con interrupciones paradas:
          // así ninguna ISR ve un estado a medias. A partir de aquí el objetivo
          // lo mueve la ISR de la regla, pulso a pulso.
          noInterrupts();
          long posManual   = motor.currentPosition();   // pasos ACTUALES del motor (MANUAL)
          pasosDados       = posManual;                 // alinea contador de la ISR
          pasosPendientes  = posManual;                 // sin cola inicial
          syncFrac         = 0x80000000UL;              // redondeo al paso más cercano
          syncOffsetSteps  = 0;
          dirActualHigh    = (dirPort->PIO_ODSR & dirMask) != 0;   // nivel real de DIR
          velocidadPeriodo = 3000;                      // arranque como siempre
          acumuladorMicros = 0;
          syncActive       = true;
          interrupts();
        }
        else {
          // --- DESACTIVAR SYNC: no mover nada ni cambiar ceros ---
          long posISR;
          noInterrupts();
          syncActive      = false;
          posISR          = pasosDados;   // posición real que llevaba la ISR
          pasosPendientes = 0;
          syncOffsetSteps = 0;            // limpiar el offset al salir
          interrupts();
          motor.setCurrentPosition(posISR);  // alinear AccelStepper a la posición real sin salto
        }
        // Feedback visual si quieres:
        drawButtons();
        // Pausa cooperativa breve (no bloquees run en MANUAL)
        unsigned long t0 = millis();
        while (millis() - t0 < 150) { if (!syncActive) motor.run(); delay(1); }
        continue;
      }

      //BOTON IZQQUIERDA
      if (!syncActive && x >= btnLeftX && x <= (btnLeftX + btnLeftW) && y >= btnLeftY && y <= (btnLeftY + btnLeftH)) {
        // Solo se permite si NO estamos en modo sincronizado

        moverMotor(-gradosPorPulsacion); // Movemos el motor los grados por pulsación configurados
        Serial.println(String("Grados Pulsacion: ") + gradosPorPulsacion);
        drawButtons();
        delay(200);
        continue;
      }

      //BOTON DERECHA
      if (!syncActive && x >= btnRightX && x <= (btnRightX + btnRightW) && y >= btnRightY && y <= (btnRightY + btnRightH)) {
        // Solo se permite si NO estamos en modo sincronizado

        moverMotor(gradosPorPulsacion);// Movemos el motor los grados por pulsación configurados
        drawButtons();
        delay(200);
        continue;
      }

      //BOTON RESET
      if (x >= btnResetX && x <= (btnResetX + btnResetW) && y >= btnResetY && y <= (btnResetY + btnResetH)) {
        gradosActuales = 0.0;
        mmActuales = 0.0;
        motor.setCurrentPosition(0);

        noInterrupts();
        encoderReferencia = encoderCount;
        pasosReferencia   = syncActive ? pasosDados         : motor.currentPosition();
        pasosRefFisico    = syncActive ? pasosFisicosAcum   : motor.currentPosition(); // << clave
        syncOffsetSteps   = 0;
        interrupts();

        drawButtons();
        delay(200);
        continue;
      }

      //BOTON SALIR
      if (x >= btnExitX && x <= (btnExitX + btnExitW) && y >= btnExitY && y <= (btnExitY + btnExitH)) {
        delay(200);
        return;
      }
    }

    // En SYNC el objetivo lo actualiza la ISR de la regla en cada pulso (tiempo real):
    // el loop y la pantalla ya no frenan el seguimiento.
    if (!syncActive) motor.run();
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

char inputDigits[6] = {'_', '_', '_', '.', '_', '_'};
int cursorPos = 0;

void showCalculator(const char* title, float* target, int flashAddress, bool grados) {
  int entero = (int)(*target);
  int decimal = (int)((*target - entero) * 100 + 0.5); // redondeo

  inputDigits[0] = '0' + (entero / 100) % 10;
  inputDigits[1] = '0' + (entero / 10) % 10;
  inputDigits[2] = '0' + (entero % 10);
  inputDigits[3] = '.';
  inputDigits[4] = '0' + (decimal / 10);
  inputDigits[5] = '0' + (decimal % 10);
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

  // Mostrar valor inicial
  auto drawValue = [&]() {
    int startX = 40 + (280 - 144) / 2;  // Posición centrada entre flechas
    int startY = 50;
    tft.fillRect(startX, startY, 144, 32, TFT_BLACK);

    tft.setCursor(startX, startY);
    tft.setTextSize(4);
    for (int i = 0; i < 6; i++) {
      tft.setTextColor(i == cursorPos ? TFT_YELLOW : TFT_GREEN);
      tft.print(inputDigits[i]);
    }
  };

  drawValue();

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
        for (int i = 0; i < 6; i++) result += inputDigits[i];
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
        return;
      }

      // EXIT botón táctil
      if (x >= exitX && x <= (exitX + exitW) && y >= exitY && y <= (exitY + exitH)) {
        return;
      }

      // Flecha izquierda dibujada en x ~40, y ~66
      // Amplía zona táctil a un rectángulo de 80x60, centrado aprox en esa área:
      if (x >= 10 && x <= 90 && y >= 40 && y <= 100) {
        if (cursorPos > 0) {
          do { cursorPos--; } while (cursorPos == 3 && cursorPos > 0);
          drawValue();
        }
        delay(200);
        continue;
      }

      // Flecha derecha dibujada en x ~320, y ~66
      // Amplía zona táctil a un rectángulo 80x60, centrado aprox en esa área:
      if (x >= 280 && x <= 360 && y >= 40 && y <= 100) {
        if (cursorPos < 5) {
          do { cursorPos++; } while (cursorPos == 3 && cursorPos < 5);
          drawValue();
        }
        delay(200);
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
          if (c >= '0' && c <= '9' && cursorPos < 6) {
            inputDigits[cursorPos] = c;
            // Avanzar automáticamente
            do {
              cursorPos++;
            } while (cursorPos == 3 && cursorPos < 6);
            drawValue();
          } else if (c == '<') {
            inputDigits[cursorPos] = '_';
            drawValue();
          }
          break;
        }
      }

      delay(200);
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
  for (int i = 0; i < 4; i++) {
    dueFlashStorage.write(dir + i, buf[i]);
  }
  delay(50);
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
    extra = dirReq * backlashSteps;

    // ...y corrige el cero del DRO para que NO cambie durante esa toma
    noInterrupts();
    pasosReferencia += extra;                     // mantiene grados mostrados estables
    interrupts();

    lastDirManual = dirReq;                       // nuevo sentido registrado
  }

  // 4) objetivo final: pasos solicitados + (eventual) compensación
  long objetivo = motor.currentPosition() + pasos + extra;
  motor.moveTo(objetivo);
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
    if (!syncActive) motor.run();

    snprintf(buffer, sizeof(buffer), " %7.2f  ", mmActuales);
    tft.setCursor(mmXNum, mmY);
    tft.print(buffer);
    if (!syncActive) motor.run();

    tft.setTextSize(3);
    snprintf(buffer, sizeof(buffer), "Vel: %6.1f mm/min", velocidadMMmin);
    tft.setCursor(velX, velY);           // usa tus velX/velY precalculados
    tft.print(buffer);
    if (!syncActive) motor.run();

    redraw  = false;
    return;
  }

  switch (phase) {
    case 0: { // ------- GRADOS -------
      if(!syncActive) motor.run();
      if (fabsf(gradosMostrar - shownGrados) > 0.01f) {     // 1 paso = 0.01°
        tft.setTextSize(2);
        snprintf(buffer, sizeof(buffer), " %6.2f  ", gradosMostrar);
        tft.setCursor(gradosXNum, gradosY);
        tft.print(buffer);
        shownGrados = gradosMostrar;
        if(!syncActive) motor.run();
      }
    } break;

    case 1: { // ------- MM -------
      if(!syncActive) motor.run();
      if (fabsf(mmActuales - shownMM) > 0.01f) {            // 0.01 mm
        tft.setTextSize(2);
        snprintf(buffer, sizeof(buffer), " %7.2f  ", mmActuales);
        tft.setCursor(mmXNum, mmY);
        tft.print(buffer);
        shownMM = mmActuales;
        if(!syncActive) motor.run();
      }
    } break;

    case 2: { // ------- VELOCIDAD -------
      if(!syncActive) motor.run();
      if (fabsf(velocidadMMmin - shownVel) > 0.1f) {        // 0.1 mm/min
        tft.setTextSize(3);
        snprintf(buffer, sizeof(buffer), "Vel: %6.1f mm/min", velocidadMMmin);
        tft.setTextColor(TFT_WHITE, TFT_BLACK);
        tft.setCursor(velXn, velYn);
        tft.print(buffer);
        shownVel = velocidadMMmin;
        if(!syncActive) motor.run();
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

void CalculadoraHelicoidal()
{
  // Entrada ya recogida por showCalculator():
  // int   dientesZ;        // Z
  // float anguloHelice;    // β en grados
  // float modulo;          // módulo normal (asumido)

  // Si tu "modulo" ya es transversal, pon esto a false:
  bool moduloEsNormal = true;

  float beta = anguloHelice * (PI / 180.0f);
  float mt   = moduloEsNormal ? (modulo / cos(beta)) : modulo;  // módulo transversal
  float d    = mt * dientesZ;                                   // diámetro primitivo
  float lead = PI * d * tan(beta);                              // avance axial por vuelta

  gradosPorMM       = (lead != 0.0f) ? (360.0f / lead) : 0.0f;
  gradosPorPulsacion   = 360.0f / dientesZ;                  // indexado entre dientes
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
  const float d_primitivo = mt * dientesZ;        // d = m_t * Z
  const float d_exterior  = d_primitivo + 2.0f * mt;   // ~ d + 2 m_t  (aprox. estándar)

  // Lead y derivadas
  const float lead = (fabs(tb) > 1e-9) ? (PI * d_primitivo * tb) : 0.0f;  // mm/vuelta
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
  tft.setCursor(x, y);           tft.print("Avance x Vuelta (mm/v):  ");       tft.print(lead, 4);                 y += dy + 6;

  tft.setCursor(x, y);           tft.print("grados / mm:         ");        tft.print(gradosPorMM, 6);          y += dy;
  tft.setCursor(x, y);           tft.print("grados / pulsacion:  ");        tft.print(gradosPorPulsacion, 6);      y += dy + 8;

  tft.setTextSize(2);
  tft.setCursor(x, tft.height() - 25);
  tft.print("Toque la pantalla para volver...");

  // --- Esperar toque para salir (usa tu mismo esquema de touch) ---
  // Ajusta 'ts', 'TSPoint', MINPRESSURE, MAXPRESSURE a lo que ya usas en tu código.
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
