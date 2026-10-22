// Banco de comparación de algoritmos de seguimiento (estudio, no es firmware).
//   g++ -std=c++17 -O2 -o comparativa test/comparativa.cpp && ./comparativa
//
// Mesa: acelera en vacío 0 -> v en 0,3 s, corta 3 s a v constante, frena.
// Regla 200 pulsos/mm. Motor 200 pasos/vuelta, reducción 90, 1,2 °/mm (helicoidal).
//
// A) ACTUAL (v3): objetivo = k·pulsos; el generador corre hacia el objetivo
//    (todo/nada) con la rampa original (-20 µs por paso desde 3000 µs).
// B) FEEDFORWARD: un lazo de control a 2 kHz estima la velocidad de la regla
//    (tiempo entre pulsos), manda al motor esa velocidad · k y corrige el error
//    de posición con una ganancia proporcional; la velocidad mandada se limita
//    por aceleración (rev/s² del motor, independiente del micropaso).
//
// Métricas en el CORTE (velocidad constante):
//   - error de ángulo frente al ideal continuo (gradosPorMM · x(t)), en grados
//   - rizado de velocidad: desviación típica del intervalo entre pasos / media
//   - aceleración instantánea máxima pedida al motor (rev/s²)
#include <cstdio>
#include <cmath>
#include <vector>
#include <algorithm>

struct Config { int micro; double vCorte; };
struct Resultado { double errMaxCorte, errMaxAcel, rizado, acelMax, intMin, intMax, ideal; };

const double PULSOS_MM = 200, GRADOS_MM = 1.2, REDUCCION = 90, RPM_MAX = 400;
const double T_ACEL = 0.3, T_CORTE = 3.0;
// Mesa no ideal: rizado de velocidad (husillo, servo/variador) y ruido en el
// instante de los pulsos de la regla. 0 = mesa perfecta.
double RIZADO_MESA = 0.0, F_RIZADO = 10.0, RUIDO_PULSO_US = 0.0;

// Posición de la mesa (mm) en el instante t (s)
static double posMesa(double t, double v /*mm/s*/) {
  if (t < 0) return 0;
  if (t < T_ACEL) return 0.5 * (v / T_ACEL) * t * t;
  double x1 = 0.5 * v * T_ACEL;
  if (t < T_ACEL + T_CORTE) {
    double tc = t - T_ACEL;   // rizado ±RIZADO_MESA de la velocidad, a F_RIZADO Hz
    return x1 + v * tc + v * RIZADO_MESA / (2 * M_PI * F_RIZADO) * (1 - std::cos(2 * M_PI * F_RIZADO * tc));
  }
  double x2 = x1 + v * T_CORTE, tt = t - T_ACEL - T_CORTE;
  if (tt < T_ACEL) return x2 + v * tt - 0.5 * (v / T_ACEL) * tt * tt;
  return x2 + 0.5 * v * T_ACEL;
}

// Instante (s) en el que la mesa alcanza x mm (búsqueda binaria; la mesa solo avanza)
static double tiempoDe(double x, double v) {
  double a = 0, b = 2 * T_ACEL + T_CORTE + 1;
  for (int i = 0; i < 60; i++) { double m = (a + b) / 2; (posMesa(m, v) < x ? a : b) = m; }
  return b;
}

static Resultado simular(const Config& c, bool feedforward) {
  const double vmm = c.vCorte / 60.0;
  const double pasosVuelta = 200.0 * c.micro;
  const double gradosPaso = 360.0 / (pasosVuelta * REDUCCION);
  const double k = GRADOS_MM / PULSOS_MM / gradosPaso;          // pasos por pulso
  const double fin = 2 * T_ACEL + T_CORTE + 0.5;
  const double rmax = RPM_MAX / 60.0 * pasosVuelta;              // pasos/s

  // Pulsos de la regla (instantes exactos)
  std::vector<double> tPulsos;
  long nPulsos = (long)std::floor(posMesa(fin, vmm) * PULSOS_MM);
  unsigned semilla = 12345;
  auto ruido = [&]() { semilla = semilla * 1103515245u + 12345u; return ((semilla >> 8) / 16777216.0 - 0.5) * 2; };
  for (long i = 1; i <= nPulsos; i++) tPulsos.push_back(tiempoDe(i / PULSOS_MM, vmm) + ruido() * RUIDO_PULSO_US * 1e-6);
  std::sort(tPulsos.begin(), tPulsos.end());

  std::vector<double> tPasos;                   // instantes de los pasos dados
  long pos = 0;                                 // pasos dados
  size_t ip = 0;                                // siguiente pulso
  long pulsos = 0;
  double t = 0;

  if (!feedforward) {
    // ----- A) algoritmo actual: objetivo por pulso, generador todo/nada -----
    const double P0 = 3000e-6, RAMPA = 20e-6, PMIN = 60.0 / (RPM_MAX * pasosVuelta);
    double periodo = P0, tGen = 0;
    double frac = 0.5;
    long objetivo = 0;
    while (t < fin) {
      double tEnc = ip < tPulsos.size() ? tPulsos[ip] : 1e9;
      if (tEnc <= tGen) {                       // pulso de regla
        t = tEnc; ip++; pulsos++;
        frac += k; long n = (long)std::floor(frac); frac -= n; objetivo += n;
        continue;
      }
      t = tGen;                                  // decisión del generador
      long d = objetivo - pos;
      if (d == 0) {
        if (periodo < P0) { tGen = t + periodo; periodo = std::min(P0, periodo + RAMPA); }
        else tGen = t + 250e-6;
        continue;
      }
      periodo = std::max(PMIN, periodo - RAMPA);
      pos++; tPasos.push_back(t);
      tGen = t + periodo;
    }
  } else {
    // ----- B) feedforward de velocidad + corrección proporcional -----
    const double TC = 500e-6;                   // lazo de control a 2 kHz
    const double ACEL = 50.0 * pasosVuelta;     // 50 rev/s² del motor (≈ rampa original a media velocidad)
    const double KP = 40.0;                     // 1/s: corrige el error en ~25 ms
    const double VENTANA = 0.020;               // estimación de velocidad sobre >= 20 ms ...
    const int    MIN_PULSOS = 4;                // ... o 4 pulsos, lo que sea más largo
    double r = 0;                               // pasos/s mandados
    double tCtrl = 0;
    double frac = 0.5; long objetivo = 0;
    double tUltPulso = -1;
    std::vector<double> histT; std::vector<long> histN;    // pulso -> instante (para la velocidad)
    double acumPaso = 0;                        // fase del generador (fracción de paso)
    double tAnt = 0;
    while (t < fin) {
      double tEnc = ip < tPulsos.size() ? tPulsos[ip] : 1e9;
      double tn = std::min(tEnc, tCtrl);
      // Generador: integra la velocidad mandada y da paso al cruzar cada entero
      // (en el Due: periodo = F / r programado en el timer, como ahora)
      double vr = std::fabs(r);
      while (vr > 0 && acumPaso + vr * (tn - tAnt) >= 1.0) {
        double tStep = tAnt + (1.0 - acumPaso) / vr;
        pos += (r > 0) ? 1 : -1; tPasos.push_back(tStep);
        acumPaso = 0; tAnt = tStep;
      }
      acumPaso += vr * (tn - tAnt); tAnt = tn; t = tn;
      if (tn == tEnc) {                         // ISR de la regla: cuenta + marca de tiempo
        ip++; pulsos++;
        frac += k; long n = (long)std::floor(frac); frac -= n; objetivo += n;
        tUltPulso = t; histT.push_back(t); histN.push_back(pulsos);
        continue;
      }
      // Lazo de control
      tCtrl = t + TC;
      double vp = 0;                            // pulsos/s
      if (histT.size() >= 2) {
        size_t j = histT.size() - 1, i = j;
        while (i > 0 && (histN[j] - histN[i] < MIN_PULSOS || histT[j] - histT[i] < VENTANA)) i--;
        double dt = histT[j] - histT[i];
        if (dt > 0 && t - tUltPulso < 3 * dt / std::max<long>(1, histN[j] - histN[i]) + 0.005)
          vp = (histN[j] - histN[i]) / dt;
      }
      // objetivo extrapolado al instante actual (entre pulsos la mesa sigue avanzando)
      double extra = std::min(1.0, vp * (t - tUltPulso));
      double objetivoAhora = objetivo + frac - 0.5 + k * extra;
      double rDeseada = k * vp + KP * (objetivoAhora - pos);
      rDeseada = std::max(-rmax, std::min(rmax, rDeseada));
      double dmax = ACEL * TC;
      r += std::max(-dmax, std::min(dmax, rDeseada - r));
      if (r < 0) r = 0;                         // estudio: la mesa solo avanza
    }
  }

  // ---- Métricas ----
  Resultado res{};
  const double t0 = T_ACEL + 0.2, t1 = T_ACEL + T_CORTE;      // corte (tras 0,2 s de estabilización)
  // error en cada paso frente al ideal continuo
  for (size_t i = 0; i < tPasos.size(); i++) {
    double ideal = posMesa(tPasos[i], vmm) * GRADOS_MM;          // grados
    double motor = (i + 0.5) * gradosPaso;                       // centro del paso
    double e = std::fabs(motor - ideal);
    if (tPasos[i] >= t0 && tPasos[i] <= t1) res.errMaxCorte = std::max(res.errMaxCorte, e);
    else if (tPasos[i] < T_ACEL + 0.2) res.errMaxAcel = std::max(res.errMaxAcel, e);
  }
  std::vector<double> iv;
  for (size_t i = 1; i < tPasos.size(); i++)
    if (tPasos[i - 1] >= t0 && tPasos[i] <= t1) iv.push_back(tPasos[i] - tPasos[i - 1]);
  double m = 0, s = 0;
  for (double x : iv) m += x;
  m /= iv.size();
  for (double x : iv) s += (x - m) * (x - m);
  s = std::sqrt(s / iv.size());
  res.rizado = s / m;
  res.intMin = *std::min_element(iv.begin(), iv.end()) * 1e6;
  res.intMax = *std::max_element(iv.begin(), iv.end()) * 1e6;
  res.ideal  = 1e6 / (vmm * PULSOS_MM * k);
  for (size_t i = 2; i < tPasos.size(); i++) {               // aceleración instantánea (rev/s²)
    if (tPasos[i] < t0 || tPasos[i] > t1) continue;
    double v1 = 1 / (tPasos[i - 1] - tPasos[i - 2]), v2 = 1 / (tPasos[i] - tPasos[i - 1]);
    double a = std::fabs(v2 - v1) / ((tPasos[i] - tPasos[i - 2]) / 2) / pasosVuelta;
    res.acelMax = std::max(res.acelMax, a);
  }
  return res;
}

static void tabla(const char* titulo) {
  printf("\n== %s ==\n", titulo);
  printf("%-5s %-6s %-12s %11s %11s %9s %16s %10s %13s\n", "micro", "mm/min", "algoritmo",
         "err corte°", "err acel°", "rizado", "intervalo us", "ideal us", "acel máx r/s²");
  for (int micro : {2, 16})
    for (double v : {100.0, 300.0, 600.0})
      for (int ff = 0; ff < 2; ff++) {
        Resultado r = simular({micro, v}, ff);
        printf("%-5d %-6.0f %-12s %11.4f %11.4f %8.0f%% %7.0f..%-7.0f %10.0f %13.0f\n", micro, v,
               ff ? "feedforward" : "actual", r.errMaxCorte, r.errMaxAcel, r.rizado * 100,
               r.intMin, r.intMax, r.ideal, r.acelMax);
      }
}

int main() {
  printf("Error = ángulo del divisor frente al ideal continuo (gradosPorMM · x(t)).\n");
  printf("Resolución: micropaso 2 -> 0,0100°/paso, micropaso 16 -> 0,00125°/paso.\n");
  printf("Rizado = desviación típica del intervalo entre pasos / media (en el corte).\n");
  tabla("Mesa perfecta");
  RIZADO_MESA = 0.05; RUIDO_PULSO_US = 20;
  tabla("Mesa real: velocidad ±5 % a 10 Hz y ruido de ±20 us en los pulsos de la regla");
  return 0;
}
