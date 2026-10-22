// =====================================================================
//  Banco de pruebas del SISTEMA COMPLETO (sketch real en el PC)
//
//  Compila el .ino tal cual contra un Due simulado (stubs/): pantalla, táctil,
//  flash y timers. La "máquina" (mesa, regla, motor) se simula aquí con
//  resolución de 1 µs y los timers del generador y del lazo con la de 42 MHz.
//  Un "operador" pulsa la pantalla y comprueba lo que se ve, lo que queda en la
//  flash y lo que hace el motor.
//
//    ./probar.sh            (compila y ejecuta todos los escenarios)
//    ./sistema <escenario>  (uno solo; sin argumento, lista los escenarios)
//
//  El firmware corre en su propio hilo, a pasos: avanza hasta el instante que
//  le marca el operador y se para; el operador mira, actúa y lo deja seguir.
//  Así las comprobaciones se hacen con todo quieto (sin carreras).
// =====================================================================
#include <Arduino.h>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <vector>
#include <string>
#include <functional>
#include <algorithm>
#include <cstdarg>

// -------- Reloj de la simulación: ticks de 42 MHz (como el TC del Due) --------
static int64_t t = 0;
static const int64_t TICKS_POR_US = 42;
static const int64_t INF = INT64_MAX / 4;
static int64_t tTimer = INF, tControl = INF;
static void avanzarTicks(int64_t dt);

unsigned long millis() { avanzarTicks(TICKS_POR_US); return (unsigned long)(t / 42000); }
unsigned long micros() { avanzarTicks(TICKS_POR_US); return (unsigned long)(t / 42); }
void delay(unsigned long ms) { avanzarTicks((int64_t)ms * 42000); }
void avanzarUs(double us) { avanzarTicks((int64_t)(us * TICKS_POR_US)); }

// -------- Hooks del núcleo (nucleo.h, modo PC) --------
void pinStep(bool alto);
void pinDir(bool alto);
void programarSiguiente(uint32_t ticks) { tTimer = t + ticks; }
static uint8_t encAB = 0;
uint8_t leerEncoderAB() { return encAB; }
uint32_t relojCiclos() { return (uint32_t)(t * 2); }        // CPU a 84 MHz
void iniciarTimerSimulado(int canal);

// -------- El sketch, tal cual --------
#include "prototipos.h"
#include "../../DUE_DIVISOR_Calculadora.ino"

void iniciarTimerSimulado(int canal) {
  if (canal == 0) tTimer = t + REPOSO_TICKS;
  if (canal == 1) tControl = t + CONTROL_TICKS;
}

// =====================================================================
//  Máquina simulada
// =====================================================================
static const double FREQ = 42e6;
static double segundos() { return t / FREQ; }

// Mesa: velocidad pedida (mm/s), la real la sigue con constante TAU (motor DC +
// reductora del avance), con rizado de velocidad.
struct Mesa {
  double consigna = 0, v = 0, x = 0;
  double tau = 0.015, rizado = 0.0, fRizado = 10.0;
} mesa;
static long pulsosRegla = 0;
static const uint8_t GRAY[4] = {0b00, 0b01, 0b11, 0b10};
static double probPerdida = 0;          // probabilidad de "perder" un flanco (ruido)
static unsigned semilla = 1;
static double aleatorio() { semilla = semilla * 1103515245u + 12345u; return (semilla >> 8) / 16777216.0; }

// Medida del seguimiento: ángulo del DRO frente al ideal (grados/mm x regla real)
static double idealDRO = 0, offsetDRO = 0;
static bool   midiendo = false;
static double maxDeltaVelLazo = 0;   // aceleración que manda el lazo (pasos/s²)
static double errMax = 0, errFinal = 0, errSuma = 0, errSuma2 = 0; static long errN = 0;
static double kUsuario() { return (double)gradosPorMM / PULSOS_POR_MM / gradosPorPaso; }
static double drO() { return (double)(pasosFisicosAcum - pasosRefFisico); }
static void alinearMedida() { offsetDRO = drO() - idealDRO; }
static double errorActual() { return drO() - idealDRO - offsetDRO; }

// Pines STEP/DIR: tiempos del DM556S y registro de pasos
static bool   pStep = false, pDir = false;
static int64_t tSubida = -INF, tBajada = -INF, tCambioDir = -INF;
static double minAltoUs = 1e9, minBajoUs = 1e9, minDirUs = 1e9;
static long   pasosPines = 0;
struct Paso { int64_t t; int d; };
static std::vector<Paso> pasosVentana;
void pinStep(bool alto) {
  if (alto && !pStep) {
    minBajoUs = std::min(minBajoUs, (t - tBajada) / 42.0);
    minDirUs  = std::min(minDirUs,  (t - tCambioDir) / 42.0);
    tSubida = t;
    int d = pDir ? 1 : -1;
    pasosPines += d;
    if (midiendo) pasosVentana.push_back({t, d});
  } else if (!alto && pStep) {
    minAltoUs = std::min(minAltoUs, (t - tSubida) / 42.0);
    tBajada = t;
  }
  pStep = alto;
}
static long cambiosDIR = 0;
void pinDir(bool alto) { if (alto != pDir) { tCambioDir = t; cambiosDIR++; } pDir = alto; }

// Un microsegundo de mesa + regla
static void pasoMesa() {
  const double dt = 1e-6;
  mesa.v += (mesa.consigna - mesa.v) * dt / mesa.tau;
  double vr = mesa.v * (1 + mesa.rizado * std::sin(2 * M_PI * mesa.fRizado * segundos()));
  mesa.x += vr * dt;
  // Ideal = grados/mm x posición VERDADERA de la mesa (lo que importa en la pieza)
  if (syncActive) idealDRO += (syncDirRight ? 1 : -1) * kUsuario() * vr * dt * PULSOS_POR_MM;
  long n = (long)std::floor(mesa.x * PULSOS_POR_MM);
  static bool saltar = false;
  while (n != pulsosRegla) {
    int d = (n > pulsosRegla) ? 1 : -1;
    pulsosRegla += d;
    if (!saltar && probPerdida > 0 && aleatorio() < probPerdida) { saltar = true; continue; }
    // (con 'saltar', este flanco llega junto con el anterior: la regla salta
    //  dos estados de golpe, la transición imposible que produce el ruido)
    saltar = false;
    encAB = GRAY[((pulsosRegla % 4) + 4) % 4];
    encoderISR();
  }
  if (midiendo && (t / 42) % 100 == 0) {
    double e = errorActual() * (mesa.v >= 0 ? 1 : -1) * (syncDirRight ? 1 : -1);   // > 0: por delante
    errMax = std::max(errMax, std::fabs(e));
    errSuma += e; errSuma2 += e * e; errN++;
  }
}

static void simularHasta(int64_t fin) {
  while (t < fin) {
    int64_t tUs = (t / TICKS_POR_US + 1) * TICKS_POR_US;
    int64_t tn = std::min(std::min(tTimer, tControl), std::min(tUs, fin));
    t = tn;
    if (t == tUs) pasoMesa();
    if (t == tTimer) syncStepISR();
    if (t == tControl) {
      tControl += CONTROL_TICKS;
      float antes = velFis;
      controlSuave();
      if (midiendo) maxDeltaVelLazo = std::max(maxDeltaVelLazo, (double)std::fabs(velFis - antes) / CONTROL_DT);
      if (getenv("DEPURAR") && std::fabs(velFis - antes) > acelPasosS2 * CONTROL_DT + 0.01)
        printf("DELTA t=%.4f antes=%.2f despues=%.2f dmax=%.2f acel=%.0f modo=%d pend=%ld dados=%ld\n", segundos(), antes, velFis, acelPasosS2 * CONTROL_DT, (double)acelPasosS2, (int)modoSuave, (long)pasosPendientes, (long)pasosDados);
    }
  }
}

// =====================================================================
//  Firmware en su hilo, a pasos marcados por el operador
// =====================================================================
static std::mutex mtx;
static std::condition_variable cv;
static int64_t limite = 0;
static bool firmwareParado = false;

static void avanzarTicks(int64_t dt) {
  int64_t fin = t + dt;
  while (t < fin) {
    if (t >= limite) {
      std::unique_lock<std::mutex> lk(mtx);
      firmwareParado = true;
      cv.notify_all();
      cv.wait(lk, [] { return limite > t; });
      firmwareParado = false;
    }
    simularHasta(std::min(fin, limite));
  }
}

static void hiloFirmware() {
  setup();
  while (true) loop();
}

// =====================================================================
//  Operador
// =====================================================================
static int fallos = 0, comprobaciones = 0;
static void check(bool ok, const std::string& que) {
  comprobaciones++;
  printf("  [%s] %s\n", ok ? " OK " : "FALLO", que.c_str());
  if (!ok) fallos++;
}
static std::string fmt(const char* f, ...) {
  char b[512]; va_list a; va_start(a, f); vsnprintf(b, sizeof(b), f, a); va_end(a); return b;
}

static void esperar(double seg) {
  std::unique_lock<std::mutex> lk(mtx);
  limite = t + (int64_t)(seg * FREQ);
  cv.notify_all();
  cv.wait(lk, [] { return firmwareParado && t >= limite; });
}

// Toque: 80 ms de pulsación en coordenadas de pantalla
struct Toque { int64_t desde, hasta; int x, y; };
static std::vector<Toque> toques;
TSPoint toqueActual() {
  TSPoint p;
  for (auto& q : toques)
    if (t >= q.desde && t < q.hasta) {
      p.y = 894 - q.x * 795 / 480;                 // inversa de map(p.y, TS_TOP, TS_BOT, 0, 480)
      p.x = (int)std::lround(887 - (320 - q.y) * 2.25);   // inversa de map(p.x, TS_LEFT, TS_RT, 320, 0)
      p.z = 500;
    }
  return p;
}
static void tocar(int x, int y, double despues = 0.45, double duracion = 0.08) {
  toques.push_back({t, t + (int64_t)(duracion * FREQ), x, y});
  esperar(std::max(despues, duracion + 0.1));
}

static bool visible(const std::string& s) {
  for (auto& tx : textosPantalla) if (tx.texto.find(s) != std::string::npos) return true;
  return false;
}
static std::string pantalla() {
  std::string r;
  for (auto& tx : textosPantalla) { if (!r.empty()) r += " | "; r += tx.texto; }
  return r;
}

// --- Coordenadas de la interfaz ---
static void menu(int i)      { tocar(180, 30 + 50 * i); }       // 0..5
static void botonCalc()      { tocar(420, 55); }
static void botonDerIzq()    { tocar(420, 155); }
static void botonInv()       { tocar(420, 255); }
static void teclaOK()        { tocar(400, 145); }
static void teclaEXIT()      { tocar(400, 210); }
static void tecla(char c) {
  const char* orden = "789456123.0<";
  int i = (int)(strchr(orden, c) - orden);
  tocar(80 + (i % 3) * 100, 140 + (i / 3) * 45, 0.3);
}
// Teclea todas las cifras (enteros + decimales, sin el punto) y OK
static void teclear(const char* cifras) { for (const char* c = cifras; *c; c++) tecla(*c); teclaOK(); }
static void syncBoton()  { tocar(240, 55); }
static void syncReset()  { tocar(140, 275); }
static void syncSalir()  { tocar(340, 275); }
static void flechaDer()  { tocar(380, 130); }
static void flechaIzq()  { tocar(100, 130); }
static void motorVel()   { tocar(160, 75); }
static void motorAcel()  { tocar(160, 135); }
static void motorModo()  { tocar(160, 195); }
static void motorPrueba(){ tocar(160, 255); }
static void motorSalir() { tocar(400, 255); }

static float flotanteFlash(int dir) { float v; memcpy(&v, flashSimulada + dir, 4); return v; }
static bool cerca(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

// --- Medida en una ventana de tiempo ---
struct Medida { double errMax, rizado, acelMax, errFinal; long pasos; double errMedio, errDesv; };
static void empezarMedida() { maxDeltaVelLazo = 0; midiendo = true; errMax = 0; errSuma = errSuma2 = 0; errN = 0; pasosVentana.clear(); }
static Medida terminarMedida() {
  midiendo = false;
  Medida m{errMax, 0, 0, std::fabs(errorActual()), (long)pasosVentana.size(), 0, 0};
  if (errN) { m.errMedio = errSuma / errN; m.errDesv = std::sqrt(std::max(0.0, errSuma2 / errN - m.errMedio * m.errMedio)); }
  double pasosRev = pasosPorVuelta * microstepping;
  std::vector<double> iv;
  for (size_t i = 1; i < pasosVentana.size(); i++)
    if (pasosVentana[i].d == pasosVentana[i - 1].d) iv.push_back((pasosVentana[i].t - pasosVentana[i - 1].t) / FREQ);
  if (iv.size() > 3) {
    double med = 0, s = 0;
    for (double x : iv) med += x;
    med /= iv.size();
    for (double x : iv) s += (x - med) * (x - med);
    m.rizado = std::sqrt(s / iv.size()) / med;
  }
  // Aceleración: velocidad sobre >= 2 ms de pasos (con sus instantes exactos) y
  // su variación en >= 2 ms. Es lo que "ve" el rotor: entre dos pasos sueltos,
  // 1 µs de diferencia parecería una aceleración enorme.
  {
    const int64_t SPAN = (int64_t)(0.002 * FREQ);
    std::vector<std::pair<int64_t, double>> vel;   // (instante, pasos/s con signo)
    size_t j = 0;
    for (size_t i = 1; i < pasosVentana.size(); i++) {
      if (pasosVentana[i].d != pasosVentana[i - 1].d) { j = i; vel.clear(); continue; }   // inversión: tramo nuevo
      while (j + 1 < i && pasosVentana[i].t - pasosVentana[j + 1].t >= SPAN) j++;
      if (j >= i) continue;
      double v = pasosVentana[i].d * (double)(i - j) / ((pasosVentana[i].t - pasosVentana[j].t) / FREQ);
      vel.push_back({(pasosVentana[i].t + pasosVentana[j].t) / 2, v});   // velocidad media: en el centro de su ventana
      size_t k = vel.size() - 1, q = k;
      while (q > 0 && vel[k].first - vel[q].first < SPAN) q--;
      // (solo con el motor en marcha: si una de las velocidades sale de un intervalo de
      //  más de 20 ms es el arranque desde parado, donde "aceleración" no tiene sentido)
      if (q < k && vel[k].first - vel[q].first >= SPAN && std::fabs(vel[q].second) >= 50 && std::fabs(vel[k].second) >= 50) {
        double a = std::fabs(vel[k].second - vel[q].second) / ((vel[k].first - vel[q].first) / FREQ) / pasosRev;
        if (a > m.acelMax && getenv("DEPURAR"))
          printf("PICO t=%.4f v=%.1f (hace %.2f ms: %.1f) a=%.0f r/s2  pasos en ventana i-j=%zu\n", vel[k].first / FREQ, vel[k].second,
                 (vel[k].first - vel[q].first) / FREQ * 1000, vel[q].second, a, i - j);
        m.acelMax = std::max(m.acelMax, a);
      }
    }
  }
  return m;
}

static void tiemposDriver() {
  check(minAltoUs >= 2.5 && minBajoUs >= 2.5 && minDirUs >= 5.0,
        fmt("tiempos del DM556S (STEP alto %.1f us, bajo %.1f us, DIR->STEP %.1f us)", minAltoUs, minBajoUs, minDirUs));
  check(pasosPines == pasosFisicosAcum,
        fmt("pasos en los pines = contador del firmware (%ld / %ld)", pasosPines, (long)pasosFisicosAcum));
}

// Fija parámetros como lo hace el menú (sin teclear: para barridos)
static void fijar(float gmm, float rpm, float acel, float micro, float red) {
  gradosPorMM = gmm; velocidadMotor = rpm; aceleracionMotor = acel; microstepping = micro; reduction = red;
  gradosPorPaso = 360.0f / (pasosPorVuelta * microstepping * reduction);
  prepararKSync(); recalcularVelocidadMax();
}

// Pasada de avance automático: palanca ON, corte a velocidad constante, palanca OFF
static bool avisoRojoVisto = false;
static long retrocesosParada = 0;     // cambios de sentido del motor al pararse la mesa (no debería haber)
static double recuperacion = 0, recorridoRecup = 0;   // tiempo y mm de mesa hasta ir sincronizado
static Medida pasadaAvance(double mmMin, double tCorte, double rizado = 0.05) {
  mesa.rizado = rizado;
  mesa.consigna = mmMin / 60.0;
  // Arranque en vacío: hasta que el divisor va sincronizado (|error| <= 1 paso +
  // media lectura) de forma estable, como mucho 3 s. Se mide cuánto tarda y
  // cuántos mm recorre la mesa mientras: la distancia en vacío que hace falta.
  double t0 = segundos(), x0 = mesa.x, ultimoMal = t0;
  double tol = 1.0 + kUsuario() / 2;
  while (segundos() - t0 < 3.0) {
    esperar(0.005);
    if (std::fabs(errorActual()) > tol) ultimoMal = segundos();
    if (segundos() - ultimoMal > 0.2 && segundos() - t0 > 0.1) break;
  }
  recuperacion = ultimoMal - t0;
  recorridoRecup = mesa.x - x0 - (segundos() - ultimoMal) * mesa.v;
  empezarMedida();
  avisoRojoVisto = false;
  for (int i = 0; i < (int)(tCorte / 0.05); i++) { esperar(0.05); avisoRojoVisto |= visible("SEGUIMIENTO PERDIDO"); }
  Medida m = terminarMedida();
  long dirAntes = cambiosDIR;
  mesa.consigna = 0;
  // espera a que recupere (como mucho 5 s: si iba saturado puede llevar mucho retraso)
  for (int i = 0; i < 50; i++) { esperar(0.1); if (i >= 3 && std::fabs(errorActual()) <= 1.0 + kUsuario() / 2) break; }
  m.errFinal = std::fabs(errorActual());
  retrocesosParada = cambiosDIR - dirAntes;
  return m;
}

// =====================================================================
//  Escenarios
// =====================================================================
static void arrancar() {
  for (int i = 0; i < 80; i++) g_APinDescription[i] = {&pioD, 1u << (i % 32)};   // tabla de pines del Due
  std::thread(hiloFirmware).detach();
  esperar(1.0);
}

// --- Memoria: primer arranque con flash vacía y configuración desde la pantalla ---
static void e_memoria() {
  memset(flashSimulada, 0xFF, sizeof(flashSimulada));
  arrancar();
  printf("\n== Primer arranque (flash vacía) ==\n");
  check(gradosPorMM == 1.0f && velocidadMotor == 400 && aceleracionMotor == 100 && !modoSuave,
        "valores por defecto: 1 °/mm, 400 rpm, 100 rev/s², modo CLÁSICO");
  check(visible("OFF"), "botón INV en OFF");

  printf("\n== Configurar todo desde la pantalla ==\n");
  menu(0); teclear("0006532");
  check(cerca(gradosPorMM, 0.6532, 1e-6) && cerca(flotanteFlash(FLASH_GRADOS_MM), 0.6532, 1e-6),
        fmt("grados/mm con 4 decimales: %.4f (flash %.4f)", gradosPorMM, flotanteFlash(FLASH_GRADOS_MM)));
  menu(1); teclear("0097297");
  check(cerca(gradosPorPulsacion, 9.7297, 1e-5), fmt("grados/pulsación 360/37 = %.4f", gradosPorPulsacion));

  menu(2);
  if (getenv("DEPURAR")) printf("PANTALLA: %s\n", pantalla().c_str());
  check(visible("MOTOR") && visible("Modo: CLASICO"), "menú Motor: muestra el modo CLÁSICO");
  motorVel(); teclear("30000");
  motorAcel(); teclear("15000");
  motorModo();
  check(modoSuave && visible("Modo: SUAVE"), "cambia a modo SUAVE");
  check(velocidadMotor == 300 && aceleracionMotor == 150 && flotanteFlash(FLASH_MODO) == 1.0f,
        "velocidad 300 rpm, aceleración 150 rev/s² y modo guardados en flash");
  check(cerca(acelPasosS2, 150 * 200 * 2, 1) && cerca(velMaxPasosS, 300 / 60.0 * 400, 2),
        fmt("el núcleo recibe 60000 pasos/s² y 2000 pasos/s (%.0f, %.0f)", (double)acelPasosS2, (double)velMaxPasosS));
  motorSalir();

  menu(4); teclear("01200");
  check(backlashSteps == 12 && backlashPasosSync == 12, "backlash 12 pasos (también en el núcleo)");
  menu(5); teclear("00200"); teclear("09000");
  check(microstepping == 2 && reduction == 90 && cerca(gradosPorPaso, 0.01, 1e-7), "micropaso 2, reducción 90 -> 0,01 °/paso");
  botonInv(); teclear("02550");
  check(cerca(inversionCadaMM, 25.5, 1e-5) && invPulsos == 5100, fmt("INV 25,5 mm = 5100 pulsos (%ld)", (long)invPulsos));
  check(visible("25.50"), "el botón INV muestra 25.50");

  printf("\n== Desgaste de flash ==\n");
  long antes = escriturasFlash;
  menu(0); teclaOK();
  check(escriturasFlash == antes, "OK sin cambiar el valor no escribe la flash");
  menu(0); tecla('9'); teclaEXIT();
  check(escriturasFlash == antes && cerca(gradosPorMM, 0.6532, 1e-6), "EXIT no cambia nada");
  // '<' con el cursor al final del campo (antes escribía fuera del array)
  menu(0); for (const char* c = "0006532"; *c; c++) tecla(*c); tecla('<'); teclaOK();
  check(cerca(gradosPorMM, 0.6532, 1e-6), "'<' al final del campo no corrompe nada");
  menu(0); teclear("4000000");
  check(cerca(gradosPorMM, 0.6532, 1e-6), "grados/mm > 360 se rechaza");
}

// --- Memoria: reinicio con la flash del escenario anterior ---
static void e_reinicio() {
  arrancar();
  printf("\n== Reinicio: todo recuperado de la flash ==\n");
  check(cerca(gradosPorMM, 0.6532, 1e-6) && cerca(gradosPorPulsacion, 9.7297, 1e-5), "grados/mm y grados/pulsación");
  check(velocidadMotor == 300 && aceleracionMotor == 150 && modoSuave, "velocidad, aceleración y modo SUAVE");
  check(backlashPasosSync == 12 && cerca(gradosPorPaso, 0.01, 1e-7), "backlash, micropaso y reducción");
  check(invPulsos == 5100 && visible("25.50"), "INV 25,5 mm (y en pantalla)");
}

// --- Calculadora helicoidal ---
static void e_calculadora() {
  memset(flashSimulada, 0xFF, sizeof(flashSimulada));
  arrancar();
  printf("\n== Calculadora: z30, mn 2, β 20° ==\n");
  botonCalc(); teclear("03000"); teclear("02000"); teclear("00200");
  check(cerca(gradosPorMM, 0.65322, 2e-4), fmt("grados/mm = 0.6532 (π·d/tan β) -> %.5f", gradosPorMM));
  check(cerca(gradosPorPulsacion, 12, 1e-5), "grados/pulsación = 12");
  check(visible("551.") && visible("67.85"), "pantalla: avance 551.1 mm/vuelta, diámetro exterior 67.851");
  tocar(240, 160);
  check(cerca(flotanteFlash(FLASH_GRADOS_MM), gradosPorMM, 1e-7), "resultado guardado en flash");
  printf("\n== Calculadora: dientes rectos (β = 0) ==\n");
  botonCalc(); teclear("02000"); teclear("00000"); teclear("00150");
  check(gradosPorMM == 0.0f && visible("infinito"), "β = 0: avance infinito, 0 °/mm (el divisor no gira)");
  tocar(240, 160);
}

// --- Sincronismo: barrido de velocidades y ángulos, DER e IZQ, en un modo ---
static void barridoSync(bool suave) {
  memset(flashSimulada, 0xFF, sizeof(flashSimulada));
  arrancar();
  if (suave) { menu(2); motorModo(); motorSalir(); }
  check(modoSuave == suave, suave ? "modo SUAVE activo" : "modo CLÁSICO activo");
  fijar(1.0f, 400, 150, 2, 90);
  menu(3);                                  // pantalla SYNC
  printf("\n%-8s %-6s %-4s %13s %10s %9s %8s %12s\n", "°/mm", "mm/min", "sent", "sincroniza en", "err corte", "err final", "rizado", "acel máx");
  double peorCorte = 0, peorFinal = 0, peorAcel = 0, peorRizado = 0;
  int saturados = 0, saturadosConAviso = 0;
  double peorRecup = 0, peorRecorrido = 0;
  int retrocesosEvitables = 0, retrocesosFisicos = 0;
  // Uso real: helicoidales de 0,1 a 6 °/mm (avance de hélice ~60..3500 mm/vuelta)
  // a 50-200 mm/min. Más un caso a propósito por encima de la capacidad del motor
  // (6 °/mm a 400 mm/min > 266 mm/min de avance máximo) para comprobar el aviso.
  struct Caso { float gmm; double v; };
  std::vector<Caso> casos;
  for (float gmm : {0.1f, 0.6532f, 2.0f, 6.0f})
    for (double v : {50.0, 100.0, 150.0, 200.0}) casos.push_back({gmm, v});
  casos.push_back({6.0f, 400.0});
  for (const Caso& c : casos)
      for (int der = 1; der >= 0; der--) {
        const float gmm = c.gmm; const double v = c.v;
        if (syncActive) syncBoton();
        if ((bool)der != syncDirRight) { syncSalir(); botonDerIzq(); menu(3); }
        fijar(gmm, 400, 150, 2, 90);
        syncBoton();                         // SYNC ON
        alinearMedida();
        // ¿Cabe en el motor? pasos/s necesarios a la velocidad máxima de la mesa (con rizado)
        bool satura = v / 60.0 * 1.05 * PULSOS_POR_MM * kUsuario() > velMaxPasosS;
        Medida m = pasadaAvance(v, 3.0);
        double gp = gradosPorPaso, tol = 1.0 + kUsuario() / 2;   // 1 paso + media lectura de regla
        // Si la mesa se para en seco, el motor necesita v²/2a pasos para frenar: si es
        // más de una lectura + medio paso, pasarse y volver es física, no un fallo.
        double vPasos = v / 60.0 * PULSOS_POR_MM * kUsuario();
        bool fisico = vPasos * vPasos / (2 * acelPasosS2) > kUsuario() + 0.5;
        if (!satura) { if (retrocesosParada && !fisico) retrocesosEvitables++; if (retrocesosParada && fisico) retrocesosFisicos++; }
        printf("%-8.4f %-6.0f %-4s %4.0f ms %4.1f mm %9.4f° %8.4f° %7.1f%% %8.0f r/s² %s%s\n", gmm, v, der ? "DER" : "IZQ",
               recuperacion * 1000, recorridoRecup, m.errMax * gp, m.errFinal * gp, m.rizado * 100, m.acelMax,
               retrocesosParada ? (fisico ? "retrocede (frenada > 1 lectura: física)" : "RETROCEDE AL PARAR") : "",
               satura ? "  FUERA DE CAPACIDAD (aviso)" : "");
        if (satura) { saturados++; if (avisoRojoVisto) saturadosConAviso++; }
        else {
          peorRecup = std::max(peorRecup, recuperacion); peorRecorrido = std::max(peorRecorrido, recorridoRecup);
          peorCorte = std::max(peorCorte, m.errMax / tol);
          peorAcel = std::max(peorAcel, m.acelMax);
          peorRizado = std::max(peorRizado, m.rizado);
        }
        // En reposo: la mesa está en algún punto de la última lectura (el firmware no
        // puede saber cuál), el motor se queda donde está si cabe en ese tramo (no
        // retrocede por la holgura) y está el ±0,5 lectura del arranque: 2 lecturas + 1 paso
        peorFinal = std::max(peorFinal, m.errFinal / (1.0 + 2.0 * kUsuario()));
      }
  if (syncActive) syncBoton();
  printf("\n");
  printf("        arranque en vacío: sincroniza en <= %.0f ms, con <= %.1f mm de recorrido de mesa\n", peorRecup * 1000, peorRecorrido);
  if (suave) check(peorRecup <= 0.15, fmt("SUAVE sincroniza en <= 150 ms tras la palanca (peor %.0f ms)", peorRecup * 1000));
  if (suave) check(peorCorte <= 1.0, fmt("error en el corte <= 1 paso + media lectura de regla en todos los casos (peor %.2f de la tolerancia)", peorCorte));
  else printf("        error en el corte (CLÁSICO, informativo): hasta %.2f veces la tolerancia del SUAVE\n", peorCorte);
  if (suave) {
    check(peorAcel <= 150 * 1.1, fmt("nunca pide más de la aceleración configurada (150 rev/s²; peor %.0f)", peorAcel));
    check(peorRizado <= 0.12, fmt("rizado de velocidad <= 12 %% (la mesa tiene ±5 %%; peor %.1f %%)", peorRizado * 100));
  } else {
    printf("        aceleración máx. pedida en CLÁSICO: %.0f rev/s², rizado %.1f %%\n", peorAcel, peorRizado * 100);
  }
  check(saturados > 0 && saturadosConAviso == saturados,
        fmt("fuera de capacidad del motor: aviso rojo en todos (%d de %d)", saturadosConAviso, saturados));
  check(peorFinal <= 1.0, fmt("en reposo, el divisor queda a <= 2 lecturas de regla + 1 paso de la mesa (peor %.2f de esa cota)", peorFinal));
  if (suave) check(retrocesosEvitables == 0, fmt("no retrocede al parar la mesa (salvo frenada física > 1 lectura: %d casos)", retrocesosFisicos));
  tiemposDriver();
}
static void e_sync_suave()   { barridoSync(true); }
static void e_sync_clasico() { barridoSync(false); }

// --- Transiciones: rápido, volante, cambios de velocidad en el corte, carga ---
static void e_transiciones() {
  memset(flashSimulada, 0xFF, sizeof(flashSimulada));
  arrancar();
  menu(2); motorModo(); motorSalir();
  fijar(0.6532f, 400, 150, 2, 90);
  menu(3); syncBoton(); alinearMedida();

  printf("\n== Rápido 1385 mm/min y vuelta ==\n");
  mesa.rizado = 0.03; mesa.consigna = 1385 / 60.0; esperar(0.25);
  empezarMedida(); esperar(1.0); Medida m = terminarMedida();
  check(m.errMax <= 1.5, fmt("en rápido estable sigue a <= 1,5 pasos (%.2f)", m.errMax));
  mesa.consigna = -1385 / 60.0; esperar(1.5); mesa.consigna = 0; esperar(0.5);
  check(std::fabs(errorActual()) <= 1.0 + 2.0 * kUsuario(), fmt("tras ida y vuelta, en reposo a <= 2 lecturas + 1 paso (%.2f pasos)", std::fabs(errorActual())));

  printf("\n== Mando de velocidad girado en pleno corte: 300 -> 600 -> 200 mm/min ==\n");
  mesa.consigna = 300 / 60.0; esperar(0.3);
  empezarMedida();
  esperar(0.8); mesa.consigna = 600 / 60.0;
  esperar(0.8); mesa.consigna = 200 / 60.0;
  esperar(0.8);
  m = terminarMedida();
  check(m.errMax <= 3.0, fmt("cambios de velocidad: error máx. %.2f pasos (%.3f°)", m.errMax, m.errMax * gradosPorPaso));
  check(m.acelMax <= 150 * 1.3, fmt("aceleración pedida %.0f rev/s² (límite 150)", m.acelMax));

  printf("\n== Palanca OFF en mitad de la pasada y ON otra vez (SYNC sigue activo) ==\n");
  for (float gmm : {0.6532f, 2.0f}) {
    fijar(gmm, 400, 150, 2, 90);
    syncBoton(); syncBoton();                  // reengancha con la nueva relación
    alinearMedida();
    mesa.rizado = 0.05; mesa.consigna = 100 / 60.0; esperar(1.0);
    long dirAntes = cambiosDIR;
    mesa.consigna = 0; esperar(1.0);
    long retro = cambiosDIR - dirAntes;
    mesa.consigna = 100 / 60.0; esperar(0.3);
    empezarMedida(); esperar(1.0); m = terminarMedida();
    double tol = 1.0 + kUsuario() / 2;
    check(retro == 0, fmt("%.4f °/mm: el motor no retrocede al parar (%ld cambios de DIR)", gmm, retro));
    check(m.errMax <= tol, fmt("%.4f °/mm: al reanudar, error en el corte %.2f pasos (tolerancia %.2f)", gmm, m.errMax, tol));
    mesa.consigna = 0; esperar(0.5);
  }
  fijar(0.6532f, 400, 150, 2, 90);
  syncBoton(); syncBoton(); alinearMedida();

  printf("\n== Carga del corte: la mesa cae un 15 %% de golpe y se recupera ==\n");
  empezarMedida();
  mesa.consigna = 200 / 60.0 * 0.85; esperar(0.6); mesa.consigna = 200 / 60.0; esperar(0.6);
  m = terminarMedida();
  check(m.errMax <= 1.5, fmt("error máx. %.2f pasos", m.errMax));
  mesa.consigna = 0; esperar(0.5);

  printf("\n== Volante: tirones, paradas e inversiones ==\n");
  mesa.tau = 0.005; mesa.rizado = 0;
  empezarMedida();
  for (int i = 0; i < 16; i++) {
    double v = ((i % 4) + 1) * 0.8 * ((i / 4) % 2 ? -1 : 1);   // 48..192 mm/min, ida y vuelta
    mesa.consigna = v; esperar(0.25);
    mesa.consigna = 0; esperar(0.12);
  }
  esperar(0.4);
  m = terminarMedida();
  check(m.errMax <= 4.0, fmt("volante: error máx. %.2f pasos (%.3f°)", m.errMax, m.errMax * gradosPorPaso));
  check(m.errFinal <= 1.0 + 2.0 * kUsuario(), fmt("volante: al soltar, en reposo a <= 2 lecturas + 1 paso (%.2f pasos)", m.errFinal));
  mesa.tau = 0.015;
  tiemposDriver();
}

// --- Backlash e inversión automática en SUAVE ---
static void e_backlash_inv() {
  memset(flashSimulada, 0xFF, sizeof(flashSimulada));
  arrancar();
  menu(2); motorModo(); motorSalir();
  menu(4); teclear("01200");
  fijar(0.6532f, 400, 150, 2, 90);
  menu(3); syncBoton(); alinearMedida();

  printf("\n== Backlash 12 pasos: ida y vuelta ==\n");
  long fis0 = pasosFisicosAcum, reg0 = pulsosRegla;
  mesa.consigna = 300 / 60.0; esperar(1.0); mesa.consigna = 0; esperar(0.3);
  long ida = pasosFisicosAcum - fis0;
  double idaIdeal = kUsuario() * (pulsosRegla - reg0);
  mesa.consigna = -300 / 60.0; esperar(1.0); mesa.consigna = 0; esperar(0.5);
  long vuelta = pasosFisicosAcum - fis0;
  double vueltaIdeal = kUsuario() * (pulsosRegla - reg0);
  check(std::fabs(ida - idaIdeal - 12) <= 1, fmt("a la ida, 12 pasos extra de holgura (%.1f)", ida - idaIdeal));
  check(std::fabs(vuelta - vueltaIdeal) <= 1, fmt("a la vuelta los recoge al revés: motor en %ld, ideal %.1f", vuelta, vueltaIdeal));
  check(std::fabs(errorActual()) <= 1.0, fmt("el DRO de grados no ve la holgura (%.2f pasos)", errorActual()));

  printf("\n== Inversión automática cada 10 mm, 35 mm a 300 mm/min ==\n");
  syncSalir(); botonInv(); teclear("01000"); menu(3);
  syncReset(); alinearMedida();
  bool sentido = syncDirRight; std::vector<double> en;
  long cero = encoderReferencia;
  mesa.consigna = 300 / 60.0;
  for (int i = 0; i < 1000; i++) {
    esperar(0.01);
    if (syncDirRight != sentido) { en.push_back((encoderCount - cero) / 200.0); sentido = syncDirRight; }
    if ((pulsosRegla - cero) / 200.0 >= 35) break;
  }
  mesa.consigna = 0; esperar(0.5);
  check(en.size() == 3, fmt("3 inversiones (%zu)", en.size()));
  for (double x : en) printf("        inversión en %.3f mm desde el cero\n", x);
  check(std::fabs(errorActual()) <= 1.5, fmt("tras las inversiones, divisor en su sitio (%.2f pasos)", errorActual()));
  check(visible("SUAVE"), "la pantalla SYNC muestra el modo SUAVE");
  tiemposDriver();
}

// --- Manual (flechas) en SUAVE y en CLÁSICO ---
static void e_manual() {
  memset(flashSimulada, 0xFF, sizeof(flashSimulada));
  arrancar();
  fijar(1.0f, 400, 150, 2, 90);
  gradosPorPulsacion = 12;
  for (int suave = 0; suave < 2; suave++) {
    if (suave) { menu(2); motorModo(); motorSalir(); }
    printf("\n== Manual en %s: 5 x (+12°) y 2 x (-12°) ==\n", suave ? "SUAVE" : "CLÁSICO");
    menu(3);
    long p0 = pasosDados;
    empezarMedida();
    for (int i = 0; i < 5; i++) { flechaDer(); esperar(1.0); }
    check(pasosDados - p0 == 6000, fmt("+60° = 6000 pasos (%ld)", pasosDados - p0));
    for (int i = 0; i < 2; i++) { flechaIzq(); esperar(1.0); }
    Medida m = terminarMedida();
    check(pasosDados - p0 == 3600, fmt("+36° netos = 3600 pasos (%ld)", pasosDados - p0));
    if (suave) check(m.acelMax <= 150 * 1.3, fmt("aceleración %.0f rev/s² (límite 150; el lazo manda %.0f)", m.acelMax, maxDeltaVelLazo / (pasosPorVuelta * microstepping)));
    else       printf("        aceleración máx. pedida en CLÁSICO: %.0f rev/s²\n", m.acelMax);
    printf("   pulsación larga (0,6 s) en la flecha:\n");
    long p1 = pasosDados;
    tocar(380, 130, 1.5, 0.6);
    check(pasosDados - p1 == 1200, fmt("una sola división de 12° (%ld pasos)", pasosDados - p1));
    syncSalir();
  }
  printf("\n== Pulsación larga (0,6 s) en DER/IZQ ==\n");
  bool antes = syncDirRight;
  tocar(420, 155, 0.5, 0.6);
  check(syncDirRight != antes, "un solo cambio de sentido");
  tiemposDriver();
}

// --- Bloqueos de seguridad, SYNC apagado en marcha, cambio de ángulo con SYNC ---
static void e_seguridad() {
  memset(flashSimulada, 0xFF, sizeof(flashSimulada));
  arrancar();
  menu(2); motorModo(); motorSalir();
  fijar(0.6532f, 400, 150, 2, 90);
  menu(3); syncBoton(); syncSalir();

  printf("\n== No se puede cambiar de modo con SYNC activo ==\n");
  menu(2); motorModo();
  check(modoSuave && visible("Apaga SYNC"), "rechazado con aviso");
  motorPrueba();
  check(visible("Apaga SYNC para la prueba"), "la prueba de aceleración también se bloquea");
  motorSalir();

  printf("\n== Cambiar grados/mm con SYNC activo y la mesa en marcha ==\n");
  menu(3); alinearMedida();
  mesa.rizado = 0.02; mesa.consigna = 300 / 60.0; esperar(0.5);
  syncSalir();
  empezarMedida();
  menu(0); teclear("0012000");               // 1.2 °/mm mientras la mesa sigue
  menu(3);
  esperar(0.5);
  Medida m = terminarMedida();
  check(cerca(gradosPorMM, 1.2, 1e-6), "nuevo valor aplicado");
  check(m.acelMax <= 150 * 1.3, fmt("sin saltos: aceleración %.0f rev/s² (límite 150)", m.acelMax));
  alinearMedida(); empezarMedida(); esperar(1.0); m = terminarMedida();
  check(m.errMax <= 1.5, fmt("sigue con la nueva relación (error %.2f pasos)", m.errMax));

  printf("\n== Apagar SYNC con la mesa a 600 mm/min ==\n");
  mesa.consigna = 600 / 60.0; esperar(0.6);
  empezarMedida();
  syncBoton();
  esperar(0.6);
  m = terminarMedida();
  check(!syncActive && velFisQ8 == 0, "SYNC apagado y motor parado");
  check(m.acelMax <= 150 * 1.3, fmt("frena con la rampa, sin parar en seco (%.0f rev/s²)", m.acelMax));
  mesa.consigna = 0; esperar(0.3);

  printf("\n== Cambiar de modo con el motor moviéndose ==\n");
  syncSalir();
  gradosPorPulsacion = 100;
  menu(3); flechaDer(); syncSalir();          // movimiento largo en marcha
  menu(2); motorModo();
  check(modoSuave && visible("Espera a que pare"), "rechazado hasta que pare");
  esperar(6.0); motorModo();
  check(!modoSuave, "con el motor parado sí cambia (vuelve a CLÁSICO)");
  motorSalir();
  tiemposDriver();
}

// --- Prueba de aceleración del menú ---
static void e_prueba_acel() {
  memset(flashSimulada, 0xFF, sizeof(flashSimulada));
  arrancar();
  fijar(1.0f, 400, 150, 2, 90);
  menu(2); motorModo();
  long p0 = pasosDados, f0 = pasosFisicosAcum;
  empezarMedida();
  motorPrueba();
  check(visible("PRUEBA DE ACELERACION"), "pantalla de la prueba");
  esperar(40);
  Medida m = terminarMedida();
  check(visible("Terminada"), "la prueba termina");
  check(pasosDados == p0 && pasosFisicosAcum == f0, "vuelve exactamente al origen");
  check(m.acelMax <= 150 * 1.3, fmt("usa la aceleración configurada (%.0f rev/s², límite 150)", m.acelMax));
  check(m.pasos >= 5 * 2 * 4000, fmt("5 idas y vueltas de 10 vueltas de motor (%ld pasos)", m.pasos));
  tocar(240, 160); motorSalir();
  tiemposDriver();
}

// --- Ruido en la regla ---
static void e_ruido() {
  memset(flashSimulada, 0xFF, sizeof(flashSimulada));
  arrancar();
  menu(2); motorModo(); motorSalir();
  fijar(0.6532f, 400, 150, 2, 90);
  menu(3); syncBoton();
  printf("\n== Regla con ruido: se pierden algunos flancos ==\n");
  probPerdida = 0.002;
  mesa.consigna = 300 / 60.0; esperar(2.0); mesa.consigna = 0; esperar(0.5);
  probPerdida = 0;
  check(erroresRegla > 0, fmt("el contador de errores de regla los detecta (%u)", (unsigned)erroresRegla));
  check(visible("ERRORES REGLA"), "y la pantalla lo avisa");
  syncReset(); esperar(0.5);
  check(erroresRegla == 0 && !visible("ERRORES REGLA"), "Reset lo borra");
}

// --- Aviso de seguimiento: arranque brusco (rojo temporal) vs corte estable ---
static void e_avisos() {
  memset(flashSimulada, 0xFF, sizeof(flashSimulada));
  arrancar();
  fijar(0.6532f, 400, 150, 2, 90);
  menu(3); syncBoton();
  printf("\n== CLÁSICO: palanca a 900 mm/min (arranque brusco en vacío) ==\n");
  mesa.consigna = 900 / 60.0;
  bool rojo = false;
  for (int i = 0; i < 40; i++) { esperar(0.01); rojo |= visible("SEGUIMIENTO PERDIDO"); }
  esperar(2.0);
  check(rojo, "aviso rojo durante el arranque");
  check(!visible("SEGUIMIENTO PERDIDO") && !visible("PERDIDA EN CORTE"), "desaparece y no queda aviso de corte");
  mesa.consigna = 0; esperar(0.5);
}

// --- Respuesta al arranque y a la parada de la palanca (uso típico) ---
static void e_respuesta() {
  memset(flashSimulada, 0xFF, sizeof(flashSimulada));
  arrancar();
  menu(2); motorModo(); motorSalir();
  menu(3);
  printf("\nPalanca ON (la mesa llega a la velocidad en ~50 ms) ... 2 s ... palanca OFF (para en ~50 ms)\n");
  printf("%-6s %-6s %-6s | %-28s | %-40s\n", "°/mm", "mm/min", "acel", "ARRANQUE", "PARADA");
  printf("%-6s %-6s %-6s | %9s %9s %8s | %9s %9s %9s %8s\n", "", "", "r/s²", "retraso°", "sincr.ms", "mm mesa", "pasado°", "quieto ms", "reposo°", "retroc.");
  int retrocesos = 0; double peorSincr = 0, peorPasado = 0, peorQuieto = 0;
  for (float gmm : {0.6532f, 2.0f})
    for (double v : {100.0, 200.0})
      for (float acel : {50.0f, 100.0f, 150.0f, 300.0f}) {
        if (syncActive) syncBoton();
        fijar(gmm, 400, acel, 2, 90);
        syncBoton(); alinearMedida();
        double tol = 1.0 + kUsuario() / 2, gp = gradosPorPaso;
        // ARRANQUE
        mesa.rizado = 0.05; mesa.consigna = v / 60.0;
        double t0 = segundos(), x0 = mesa.x, ultimoMal = t0, retraso = 0;
        while (segundos() - t0 < 2.0) {
          esperar(0.001);
          double e = std::fabs(errorActual());
          retraso = std::max(retraso, e);
          if (e > tol) ultimoMal = segundos();
        }
        double sincr = ultimoMal - t0;
        double mmSincr = (ultimoMal - t0 < 0.002) ? 0 : v / 60.0 * std::max(0.0, sincr - 0.03);
        // PARADA
        long dir0 = cambiosDIR, pos0 = pasosFisicosAcum;
        mesa.consigna = 0;
        double t1 = segundos(), pasado = 0, ultMov = t1;
        long ultPos = pasosFisicosAcum;
        while (segundos() - t1 < 1.0) {
          esperar(0.001);
          double e = errorActual() * (syncDirRight ? 1 : -1);    // > 0: el divisor por delante
          pasado = std::max(pasado, e);
          if (pasosFisicosAcum != ultPos) { ultPos = pasosFisicosAcum; ultMov = segundos(); }
        }
        long retro = cambiosDIR - dir0;
        // frenada física del motor (v²/2a) mayor que una lectura + medio paso: pasarse y volver es inevitable
        double vPasos = v / 60.0 * PULSOS_POR_MM * kUsuario();
        bool fisico = vPasos * vPasos / (2 * acelPasosS2) > kUsuario() + 0.5;
        if (retro && !fisico) retrocesos++;
        peorSincr = std::max(peorSincr, sincr); peorPasado = std::max(peorPasado, pasado * gp);
        peorQuieto = std::max(peorQuieto, ultMov - t1);
        printf("%-6.4f %-6.0f %-6.0f | %8.4f° %9.0f %8.2f | %8.4f° %9.0f %8.4f° %8s\n", gmm, v, acel,
               retraso * gp, sincr * 1000, mmSincr, std::max(0.0, pasado) * gp, (ultMov - t1) * 1000,
               std::fabs(errorActual()) * gp, retro ? (fisico ? "sí (física)" : "SI") : "no");
        (void)pos0; (void)x0;
      }
  if (syncActive) syncBoton();
  printf("\n");
  check(retrocesos == 0, fmt("el motor no retrocede al parar salvo frenada física > 1 lectura (%d evitables)", retrocesos));
  check(peorSincr <= 0.15, fmt("sincroniza en <= 150 ms tras la palanca con cualquier aceleración (peor %.0f ms)", peorSincr * 1000));
  printf("        peor adelanto al parar: %.4f°; el motor queda quieto <= %.0f ms después de la mesa\n", peorPasado, peorQuieto * 1000);
  tiemposDriver();
}

struct Escenario { const char* nombre; void (*fn)(); const char* desc; };
static const Escenario ESCENARIOS[] = {
  {"memoria",      e_memoria,      "primer arranque, configurar todo desde la pantalla, desgaste de flash"},
  {"reinicio",     e_reinicio,     "apagar y encender: todo se recupera de la flash"},
  {"calculadora",  e_calculadora,  "calculadora helicoidal corregida y dientes rectos"},
  {"sync_suave",   e_sync_suave,   "SUAVE: 0,1-6 °/mm x 50-200 mm/min x DER/IZQ con avance automático"},
  {"sync_clasico", e_sync_clasico, "CLÁSICO: el mismo barrido (comparación y regresión)"},
  {"transiciones", e_transiciones, "rápido, cambios de velocidad en el corte, carga, volante"},
  {"backlash_inv", e_backlash_inv, "backlash e inversión automática cada X mm"},
  {"manual",       e_manual,       "flechas en SUAVE y en CLÁSICO"},
  {"seguridad",    e_seguridad,    "bloqueos, SYNC apagado en marcha, cambio de grados/mm con SYNC"},
  {"prueba_acel",  e_prueba_acel,  "prueba de aceleración del menú Motor"},
  {"ruido",        e_ruido,        "regla con ruido: contador y aviso"},
  {"avisos",       e_avisos,       "aviso de seguimiento en arranque brusco"},
  {"respuesta",    e_respuesta,    "arranque y parada de la palanca: uso típico con varias aceleraciones"},
};

int main(int argc, char** argv) {
  if (argc < 2) {
    for (auto& e : ESCENARIOS) printf("%-13s %s\n", e.nombre, e.desc);
    return 0;
  }
  const char* flashEntrada = getenv("FLASH_ENTRADA");
  if (flashEntrada) { FILE* f = fopen(flashEntrada, "rb"); if (f) { fread(flashSimulada, 1, sizeof(flashSimulada), f); fclose(f); } }
  else memset(flashSimulada, 0xFF, sizeof(flashSimulada));
  for (auto& e : ESCENARIOS)
    if (!strcmp(argv[1], e.nombre)) {
      printf("### %s: %s\n", e.nombre, e.desc);
      e.fn();
      const char* flashSalida = getenv("FLASH_SALIDA");
      if (flashSalida) { FILE* f = fopen(flashSalida, "wb"); fwrite(flashSimulada, 1, sizeof(flashSimulada), f); fclose(f); }
      printf("--> %s: %d comprobaciones, %d fallos (%.1f s simulados)\n", e.nombre, comprobaciones, fallos, segundos());
      fflush(stdout);
      std::_Exit(fallos ? 1 : 0);
    }
  printf("escenario desconocido: %s\n", argv[1]);
  return 2;
}
