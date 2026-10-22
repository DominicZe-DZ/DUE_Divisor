// Simulador en PC del núcleo de tiempo real (nucleo.h), sin hardware.
//   g++ -std=c++17 -O2 -Wall -o sim test/sim.cpp && ./sim
//   (rampa opcional: añadir -DRAMPA_ACEL_CONSTANTE)
// Simula por eventos (ticks de 42 MHz, como el TC del Due) la regla en cuadratura y el
// generador de pasos, y comprueba temporizaciones del driver, seguimiento, backlash
// e inversión.
// (Arduino no compila esta carpeta: solo la raíz del sketch y src/.)
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <vector>
#include <functional>
#include <algorithm>
#include "../nucleo.h"

// ---------------- Pines y timer simulados (tiempo en ticks de 42 MHz) ----------------
static int64_t  t = 0, tTimer = 0;        // reloj y próxima interrupción del generador
static long     llamadasISR = 0;
static bool     step = false, dir = false;
static int64_t  tStepSubida = -(1LL << 40), tStepBajada = -(1LL << 40), tDir = -(1LL << 40), tUltimoPaso = -(1LL << 40);
static int64_t  minAlto, minBajo, minDirStep, minEntrePasos;
static long     pasosMotor = 0;           // posición física medida en los pines
static uint8_t  encAB = 0;

static void anotarPaso();
void pinStep(bool alto) {
  if (alto && !step) {
    minBajo       = std::min(minBajo, t - tStepBajada);
    minDirStep    = std::min(minDirStep, t - tDir);
    minEntrePasos = std::min(minEntrePasos, t - tUltimoPaso);
    tUltimoPaso = tStepSubida = t;
    anotarPaso();
    pasosMotor += dir ? 1 : -1;
  } else if (!alto && step) {
    minAlto = std::min(minAlto, t - tStepSubida);
    tStepBajada = t;
  }
  step = alto;
}
void pinDir(bool alto) { if (alto != dir) tDir = t; dir = alto; }
void programarSiguiente(uint32_t ticks) { tTimer = t + ticks; }
uint8_t leerEncoderAB() { return encAB; }
uint32_t relojCiclos() { return (uint32_t)(t * 2); }      // CPU a 84 MHz = 2 ticks de 42 MHz
static int64_t tControl = 0;                              // lazo SUAVE (TC4) cada CONTROL_TICKS

// ---------------- Regla simulada ----------------
static const uint8_t GRAY[4] = {0b00, 0b01, 0b11, 0b10};   // sentido + según QDEC
static long   posRegla = 0;                                 // pulsos
static double fase = 0;                                     // fracción hacia el siguiente pulso
static void moverRegla(int d) {
  posRegla += d;
  encAB = GRAY[((posRegla % 4) + 4) % 4];
  encoderISR();
}

// Avanza 'seg' segundos con la regla a 'mmMin' mm/min (simulación por eventos)
static void correr(double seg, double mmMin) {
  const int64_t fin  = t + (int64_t)(seg * F_TIMER);
  const double  rate = std::fabs(mmMin) * 200.0 / 60.0 / F_TIMER;   // pulsos por tick
  const int     d    = mmMin > 0 ? 1 : -1;
  while (t < fin) {
    int64_t tEnc = rate > 0 ? t + (int64_t)std::ceil((1.0 - fase) / rate) : INT64_MAX;
    int64_t tn   = std::min(std::min(std::min(tTimer, tEnc), tControl), fin);
    if (rate > 0) fase += (tn - t) * rate;
    t = tn;
    if (t == tEnc) { moverRegla(d); fase = std::max(0.0, fase - 1.0); }
    if (t == tTimer) { llamadasISR++; syncStepISR(); }
    if (t == tControl) { tControl += CONTROL_TICKS; controlSuave(); }
  }
}
// La mesa acelera/frena de forma lineal de v0 a v1 mm/min en 'seg' segundos
static void rampaMesa(double seg, double v0, double v1) {
  const int N = 100;
  for (int i = 0; i < N; i++) correr(seg / N, v0 + (v1 - v0) * (i + 0.5) / N);
}

// ---------------- Utilidades ----------------
static int fallos = 0;
static void check(bool ok, const char* qué) {
  printf("  [%s] %s\n", ok ? " OK " : "FALLO", qué);
  if (!ok) fallos++;
}
static void reiniciar() {
  t = 0; tTimer = 0; llamadasISR = 0; step = dir = false;
  tStepSubida = tStepBajada = tDir = tUltimoPaso = -(1LL << 40);
  minAlto = minBajo = minDirStep = minEntrePasos = 1LL << 40;
  pasosMotor = 0; posRegla = 0; fase = 0; encAB = 0;
  syncActive = false; syncDirRight = true; encoderCount = encoderReferencia = 0; encUltimoEstado = 0;
  pasosPendientes = pasosDados = pasosFisicosAcum = pasosRefFisico = 0;
  syncFrac = 0x80000000UL; periodoTicks = PERIODO_ARRANQUE_TICKS;
  stepAlto = false; dirActualHigh = false;
  backlashPasosSync = 0; dirRegla = 0; extremoRegla = 0;
  invPulsos = 0; ultimoIndiceInversion = 0; invCambio = false;
  retrasoActual = retrasoMax = 0;
  tControl = 0; modoSuave = false; velFis = 0; velFisQ8 = 0; faseNCO = 0; ultimoIntervalo = 0;
  histTotal = 0; erroresRegla = 0;
  periodoMinTicks = 375 * TICKS_US;    // 400 rpm, micropaso 2
}
static void ponerK(double k) {
  kEnt = (uint32_t)k; kFrac = (uint32_t)((k - kEnt) * 4294967296.0);
}
static void activarSync() { syncFrac = 0x80000000UL; extremoRegla = encoderCount; syncActive = true; }
static double us(int64_t ticks) { return ticks / (double)TICKS_US; }
static void temporizaciones() {
  check(us(minAlto) >= 2.5,    "STEP en alto >= 2,5 us (DM556S)");
  check(us(minBajo) >= 2.5,    "STEP en bajo >= 2,5 us (DM556S)");
  check(us(minDirStep) >= 5.0, "DIR estable >= 5 us antes de STEP (DM556S)");
  check(minEntrePasos >= (int64_t)periodoMinTicks, "nunca más rápido que la velocidad máxima");
  printf("        alto=%.1f us, bajo=%.1f us, DIR->STEP=%.1f us, entre pasos=%.1f us\n",
         us(minAlto), us(minBajo), us(minDirStep), us(minEntrePasos));
}

// Intervalos entre pasos (para medir la regularidad del giro durante el corte)
static std::vector<int64_t> intervalos;
static bool registrar = false;
static int64_t tPasoAnterior = -1;
static void anotarPaso() {
  if (registrar && tPasoAnterior >= 0) intervalos.push_back(t - tPasoAnterior);
  tPasoAnterior = t;
}

int main() {
  // Ejemplo real: micro 2, reducción 90 -> 0,01 °/paso; helicoidal 1,2 °/mm -> k = 0,6 pasos/pulso
  const double k = 1.2 / 200.0 / 0.01;
#ifdef RAMPA_ACEL_CONSTANTE
  printf("Rampa: aceleración constante %u pasos/s²\n", ACEL_PASOS_S2);
#else
  printf("Rampa: original de la máquina (-20 us por paso desde 3000 us)\n");
#endif
  long maxRetraso = 0;
  auto vigilar = [&](double seg, double v) { for (int i = 0; i < 200; i++) { correr(seg / 200, v); maxRetraso = std::max(maxRetraso, labs(pasosPendientes - pasosDados)); } };

  for (double vCorte : {100.0, 300.0, 600.0}) {
    printf("\n1) SYNC, caso real: acelera en vacío (0,3 s) y corta a %.0f mm/min constante, k = %.3f\n", vCorte, k);
    reiniciar(); ponerK(k); activarSync();
    rampaMesa(0.3, 0, vCorte);
    correr(0.2, vCorte);                              // se estabiliza aún en vacío
    long retrasoAceleracion = retrasoMax;
    maxRetraso = 0; intervalos.clear(); registrar = true; tPasoAnterior = -1;
    vigilar(3, vCorte);                               // CORTE
    registrar = false;
    double ideal = 1e6 / (vCorte * 200 / 60 * k);
    int64_t mn = *std::min_element(intervalos.begin(), intervalos.end());
    int64_t mx = *std::max_element(intervalos.begin(), intervalos.end());
    printf("        retraso en la aceleración=%ld pasos, en el corte=%ld pasos\n", retrasoAceleracion, maxRetraso);
    printf("        intervalo entre pasos en el corte: ideal %.0f us, real %.0f..%.0f us\n", ideal, us(mn), us(mx));
    check(maxRetraso <= 1, "durante el corte el motor va a <= 1 paso (0,01°) de la regla");
    rampaMesa(0.3, vCorte, 0); correr(0.5, 0);
    check(labs(pasosDados - lround(k * posRegla)) <= 1, "al parar, posición = k * pulsos");
    check(pasosMotor == pasosFisicosAcum, "pines y contador físico coinciden");
    temporizaciones();
  }

  printf("\n2) SYNC: arranque brusco de la mesa (0 -> 300 mm/min instantáneo): límite mecánico\n");
  reiniciar(); ponerK(k); activarSync(); maxRetraso = 0;
  vigilar(1, 300);
  printf("        retraso máx=%ld pasos, retraso al cabo de 1 s=%u pasos\n", maxRetraso, (unsigned)retrasoActual);
  check(maxRetraso <= 5 || retrasoMax >= (uint32_t)maxRetraso, "si se pierde, la vigilancia lo registra (la pantalla avisa)");
  check(retrasoActual <= 1, "y el seguimiento se recupera solo");

  printf("\n3) SYNC: mesa más rápida que el motor (5000 mm/min) -> retraso, sin violar tiempos\n");
  reiniciar(); ponerK(k); activarSync();
  correr(1, 5000); correr(3, 0);
  check(labs(pasosDados - lround(k * posRegla)) <= 1, "alcanza el objetivo cuando la mesa para");
  temporizaciones();

  printf("\n4) Velocidad máxima del hardware (40.000 pasos/s)\n");
  reiniciar(); periodoMinTicks = PERIODO_MIN_HW_TICKS; pasosPendientes = 50000;
  correr(5, 0);
  check(pasosDados == 50000, "llega a 50000 pasos");
  temporizaciones();

  printf("\n5) MANUAL: 1000 pasos con rampa y frenada (sustituye a AccelStepper)\n");
  reiniciar(); pasosPendientes = 1000;
  uint32_t pMin = PERIODO_ARRANQUE_TICKS; long sobrepaso = 0;
  for (int i = 0; i < 3000; i++) { correr(0.001, 0); pMin = std::min(pMin, (uint32_t)periodoTicks); sobrepaso = std::max(sobrepaso, pasosDados - 1000); }
  check(pasosDados == 1000 && sobrepaso == 0, "llega exacto, sin pasarse");
  check(pMin == periodoMinTicks, "alcanza la velocidad máxima");
  check(periodoTicks >= PERIODO_ARRANQUE_TICKS - RAMPA_TICKS, "llega frenado (velocidad de arranque)");
  printf("        periodo mínimo=%.0f us, periodo al llegar=%.0f us\n", us(pMin), us(periodoTicks));
  temporizaciones();

  printf("\n6) MANUAL: inversión a mitad de un movimiento rápido\n");
  reiniciar(); pasosPendientes = 2000;
  correr(0.3, 0);
  double pAntes = us(periodoTicks);
  pasosPendientes = -500;
  correr(4, 0);
  check(pasosDados == -500, "llega al nuevo objetivo");
  printf("        periodo al invertir=%.0f us (rearranca desde 3000 us)\n", pAntes);
  temporizaciones();

  printf("\n7) Backlash SYNC: 20 pasos, ida 2 mm y vuelta 2 mm\n");
  reiniciar(); ponerK(k); backlashPasosSync = 20; dirRegla = +1; activarSync();
  correr(0.4, 300); correr(0.2, 0);
  long antes = pasosDados;
  correr(0.4, -300); correr(0.5, 0);
  check(pasosDados - lround(k * posRegla) == -20, "tras invertir, el motor lleva 20 pasos extra de holgura");
  check(labs(pasosFisicosAcum - pasosRefFisico) <= 1, "el DRO de grados vuelve a 0 (la holgura no se ve)");
  printf("        motor ida=%ld, vuelta=%ld, DRO=%ld pasos\n", antes, pasosDados, pasosFisicosAcum - pasosRefFisico);

  printf("\n8) Backlash SYNC con sentido IZQ (antes el DRO corría con el signo cambiado)\n");
  reiniciar(); ponerK(k); backlashPasosSync = 20; dirRegla = +1; syncDirRight = false; activarSync();
  correr(0.4, 300); correr(0.4, -300); correr(0.5, 0);
  check(labs(pasosFisicosAcum - pasosRefFisico) <= 1, "el DRO de grados vuelve a 0");
  printf("        DRO=%ld pasos\n", pasosFisicosAcum - pasosRefFisico);

  printf("\n9) Ruido de ±1 pulso con la mesa parada: no debe compensar backlash\n");
  reiniciar(); ponerK(k); backlashPasosSync = 20; dirRegla = +1; activarSync();
  correr(0.2, 300);
  long objetivo = pasosPendientes;
  for (int i = 0; i < 2000; i++) { moverRegla(i % 2 ? +1 : -1); correr(0.0005, 0); }
  check(pasosPendientes - objetivo >= -1 && pasosPendientes - objetivo <= 1, "sin compensaciones espurias");

  printf("\n10) Inversión automática cada 20 mm, recorrido de 50 mm a 600 mm/min\n");
  reiniciar(); ponerK(k); invPulsos = 20 * 200; activarSync();
  std::vector<long> enPulsos;
  bool sentido = syncDirRight;
  for (long i = 0; i < 5000; i++) {
    correr(0.001, 600);
    if (syncDirRight != sentido) { enPulsos.push_back(posRegla); sentido = syncDirRight; }
  }
  check(enPulsos.size() == 2, "2 inversiones");
  for (long p : enPulsos) printf("        inversión en %.3f mm\n", p / 200.0);
  check(enPulsos.size() == 2 && enPulsos[0] == 3998 && enPulsos[1] == 7998, "en 19,99 / 39,99 mm (mismo umbral +0,01 mm que antes)");
  temporizaciones();

  printf("\n11) Carga de CPU del generador\n");
  reiniciar(); correr(1, 0);
  printf("        parado: %ld interrupciones/s (antes 10.000)\n", llamadasISR);
  reiniciar(); ponerK(k); activarSync(); correr(1, 300);
  printf("        SYNC a 300 mm/min: %ld interrupciones/s (antes 10.000)\n", llamadasISR);
  check(llamadasISR < 10000, "menos interrupciones que el tick fijo");

  printf("\n%s (%d fallos)\n", fallos ? "HAY FALLOS" : "TODO OK", fallos);
  return fallos ? 1 : 0;
}
