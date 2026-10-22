// Banco de comparación de algoritmos de seguimiento (estudio, no es firmware).
//   g++ -std=c++17 -O2 -o comparativa test/comparativa.cpp && ./comparativa
//
// La mesa se mueve como en una fresadora real:
//   - avance automático tipo Align AL-310 (motor DC + reductora, lazo abierto):
//     palanca = escalón de velocidad (alcanza la velocidad en ~50 ms), rizado
//     de velocidad y caída con la carga del corte; botón de rápido ~1385 mm/min
//   - volante manual: tirones, paradas e inversiones
// Regla 5 µm (200 pulsos/mm, cuadratura 4x) con ruido en el instante de los flancos.
// Divisor: 200 pasos/vuelta, reducción 90, °/mm de un helicoidal real (z30 mn2 β20°).
//
// Algoritmos:
//   A) ACTUAL (v3): objetivo = k·pulsos, el generador corre al objetivo (todo/nada)
//      con la rampa original (-20 µs por paso desde 3000 µs).
//   B) FEEDFORWARD + corrección lineal: lazo a 2 kHz, velocidad de la regla · k
//      + Kp·error, limitado en aceleración (rev/s² del motor).
//   C) FEEDFORWARD + recuperación de tiempo mínimo: como B, pero la corrección
//      es min(Kp·|e|, sqrt(2·a·|e|)): recupera lo más rápido que permite la
//      aceleración del motor y llega sin pasarse.
//
// Métricas:
//   - retraso máximo (°) y tiempo hasta volver a < 1 paso (recuperación)
//   - sobrepaso (°): cuánto se adelanta el divisor a la regla al recuperar
//   - error a velocidad estable (°) y rizado de velocidad del motor
//   - aceleración máxima pedida al motor (rev/s²) frente a su límite
#include <cstdio>
#include <cmath>
#include <vector>
#include <algorithm>
#include <functional>

// ---------------- Máquina ----------------
const double PULSOS_MM = 200;                  // regla 5 µm
const double REDUCCION = 90;
const double RPM_MAX   = 400;
// Helicoidal z30, mn 2, β 20° (avance correcto pi·d/tan β = 551,1 mm/vuelta)
const double GRADOS_MM = 360.0 / 551.12;       // 0,6532 °/mm
const double DT        = 1e-6;                 // paso de simulación: 1 µs

// ---------------- Escenarios de mesa ----------------
// Velocidad pedida a la mesa (mm/s) en función del tiempo; la mesa real la
// alcanza con una constante de tiempo TAU (motor DC + reductora) y lleva rizado.
struct Escenario {
  const char* nombre;
  double duracion;
  std::function<double(double)> consigna;       // mm/s
  double tau;                                   // s
  double rizado;                                // fracción de la velocidad (husillo / DC)
  double tCorte0, tCorte1;                      // tramo "estable" donde medir el corte
};

static double escalon(double t, double t0, double v) { return t >= t0 ? v : 0; }

static std::vector<Escenario> escenarios() {
  return {
    {"Avance auto 300 mm/min: palanca ON en vacío, corte, palanca OFF", 3.2,
      [](double t) { return escalon(t, 0.1, 5.0) - escalon(t, 2.6, 5.0); }, 0.015, 0.05, 0.8, 2.5},
    {"Avance auto 900 mm/min (máx. trabajo)", 3.2,
      [](double t) { return escalon(t, 0.1, 15.0) - escalon(t, 2.6, 15.0); }, 0.015, 0.05, 0.8, 2.5},
    {"Corte a 300 y el corte frena la mesa un 15 % (carga en lazo abierto)", 3.2,
      [](double t) { return escalon(t, 0.1, 5.0) - escalon(t, 1.2, 0.75) + escalon(t, 1.9, 0.75) - escalon(t, 2.6, 5.0); },
      0.015, 0.05, 0.8, 2.5},
    {"Rápido 1385 mm/min y vuelta (botón)", 3.3,
      [](double t) { return escalon(t, 0.1, 23.08) - escalon(t, 1.3, 23.08) - escalon(t, 1.5, 23.08) + escalon(t, 2.7, 23.08); },
      0.015, 0.03, 0.7, 1.25},
    {"Volante manual: tirones, paradas e inversión", 4.0,
      [](double t) {
        double v = 2.5 * (1 + std::sin(2 * M_PI * 1.3 * t)) * (std::sin(2 * M_PI * 0.25 * t) > 0 ? 1 : -1);
        return (std::fmod(t, 1.0) < 0.15) ? 0.0 : v;   // paradas de 150 ms al cambiar de mano
      }, 0.005, 0.0, 0.0, 0.0},
  };
}

struct Resultado {
  double retrasoMax = 0, recuperacion = 0, sobrepaso = 0, errCorte = 0, rizado = 0, acelMax = 0;
};

static Resultado simular(const Escenario& e, int algoritmo, int micro, double A_MOTOR /*rev/s²*/) {
  const double pasosVuelta = 200.0 * micro;
  const double gradosPaso  = 360.0 / (pasosVuelta * REDUCCION);
  const double k           = GRADOS_MM / PULSOS_MM / gradosPaso;   // pasos por pulso
  const double rmax        = RPM_MAX / 60.0 * pasosVuelta;
  const double amax        = A_MOTOR * pasosVuelta;                // pasos/s²

  unsigned semilla = 777;
  auto ruido = [&]() { semilla = semilla * 1103515245u + 12345u; return ((semilla >> 8) / 16777216.0 - 0.5) * 2; };

  // Mesa y regla
  double vMesa = 0, xMesa = 0;
  long pulsos = 0;
  double tFlancoPendiente = -1; int dirPendiente = 0;   // flanco retrasado por ruido

  // Divisor
  long pos = 0;
  std::vector<double> tPasos; std::vector<int> dPasos;

  // A) actual
  const double P0 = 3000e-6, RAMPA = 20e-6, PMIN = 60.0 / (RPM_MAX * pasosVuelta);
  double periodo = P0, tGen = 0; int dirFis = 0;
  double frac = 0.5; long objetivoPasos = 0;            // ISR de la regla (común)

  // B/C) feedforward
  const double TC = 500e-6, KP = 40.0, A_CORR = 0.8 * amax;
  double r = 0, fase = 0, tCtrl = 0;
  std::vector<double> histT; std::vector<long> histN;
  double tUltPulso = -1;

  Resultado res;
  bool perdido = false; double tPerdido = 0;

  for (double t = 0; t < e.duracion; t += DT) {
    // ---- Mesa: primer orden hacia la consigna, con rizado ----
    double c = e.consigna(t);
    vMesa += (c - vMesa) * DT / e.tau;
    double vReal = vMesa * (1 + e.rizado * std::sin(2 * M_PI * 10 * t));
    xMesa += vReal * DT;

    // ---- Regla: flanco al cruzar cada múltiplo de 5 µm (con hasta 5 µs de ruido) ----
    long n = (long)std::floor(xMesa * PULSOS_MM);
    if (n != pulsos && tFlancoPendiente < 0) {
      tFlancoPendiente = t + std::fabs(ruido()) * 5e-6;
      dirPendiente = (n > pulsos) ? 1 : -1;
    }
    if (tFlancoPendiente >= 0 && t >= tFlancoPendiente) {
      pulsos += dirPendiente; tFlancoPendiente = -1;
      frac += dirPendiente * k; long q = (long)std::floor(frac); frac -= q; objetivoPasos += q;
      tUltPulso = t; histT.push_back(t); histN.push_back(pulsos);
    }

    // ---- Divisor ----
    if (algoritmo == 0) {
      if (t >= tGen) {
        long d = objetivoPasos - pos;
        if (d == 0) {
          if (periodo < P0) { tGen = t + periodo; periodo = std::min(P0, periodo + RAMPA); }
          else tGen = t + 250e-6;
        } else {
          int dir = d > 0 ? 1 : -1;
          if (dir != dirFis) { dirFis = dir; periodo = P0; tGen = t + 20e-6; }
          else {
            periodo = std::max(PMIN, periodo - RAMPA);
            pos += dir; tPasos.push_back(t); dPasos.push_back(dir);
            tGen = t + periodo;
          }
        }
      }
    } else {
      // Generador: integra la velocidad mandada; un paso por cada entero
      fase += r * DT;
      if (fase >= 1)  { fase -= 1; pos++; tPasos.push_back(t); dPasos.push_back(1); }
      if (fase <= -1) { fase += 1; pos--; tPasos.push_back(t); dPasos.push_back(-1); }
      // Lazo de control a 2 kHz
      if (t >= tCtrl) {
        tCtrl = t + TC;
        // Velocidad de la regla: pendiente sobre >= 8 flancos y >= 4 ms (máx. 50 ms)
        double vp = 0;
        if (histT.size() >= 2) {
          size_t j = histT.size() - 1, i = j;
          while (i > 0 && (std::labs(histN[j] - histN[i]) < 8 || histT[j] - histT[i] < 0.004) && histT[j] - histT[i - 1] < 0.05) i--;
          double dt = histT[j] - histT[i];
          if (dt > 0) vp = (histN[j] - histN[i]) / dt;
          // Sin flancos, la velocidad no puede ser mayor que 1 flanco / tiempo sin flancos
          double sinFlancos = t - tUltPulso;
          double cota = 1.0 / std::max(1e-6, sinFlancos);
          if (std::fabs(vp) > cota) vp = (vp > 0 ? cota : -cota);
          // ... y si no llega ninguno en 20 ms (o 3 intervalos), la mesa está parada
          double intervalo = (histN[j] != histN[i]) ? dt / std::labs(histN[j] - histN[i]) : 1;
          if (sinFlancos > std::max(0.020, 3 * intervalo)) vp = 0;
        }
        // Objetivo continuo (con la fracción) extrapolado a ahora, como mucho 1 flanco
        double avance = std::max(-1.0, std::min(1.0, vp * (t - tUltPulso)));
        double objetivo = objetivoPasos + frac - 0.5 + k * avance;
        // En marcha: posición interpolada (paso + fase del generador).
        // Mesa parada: posición FÍSICA (pasos dados), para acabar en el paso correcto.
        double err = (vp != 0) ? objetivo - (pos + fase) : objetivo - pos;
        double corr;
        if (algoritmo == 1) corr = KP * err;
        else {
          double lin = KP * std::fabs(err), raiz = std::sqrt(2 * A_CORR * std::fabs(err));
          corr = (err >= 0 ? 1 : -1) * std::min(lin, raiz);
        }
        double rDes = std::max(-rmax, std::min(rmax, k * vp + corr));
        double dmax = amax * TC;
        r += std::max(-dmax, std::min(dmax, rDes - r));
        // Asentamiento: mesa parada y el divisor en el paso más cercano al objetivo
        // -> parar del todo (sin esto el generador oscila ±1 paso con fracciones)
        double errPaso = objetivo - pos;
        if (vp == 0 && std::fabs(errPaso) <= 0.5 && std::fabs(r) <= dmax) { r = 0; fase = 0; }
      }
    }

    // ---- Métricas (cada 100 µs) ----
    if (std::fmod(t, 1e-4) < DT) {
      double ideal = xMesa * GRADOS_MM;
      double motor = pos * gradosPaso;
      double err = ideal - motor;                       // > 0: el divisor va por detrás
      double sentido = (vMesa >= 0) ? 1 : -1;
      double retraso = err * sentido;
      res.retrasoMax = std::max(res.retrasoMax, std::fabs(err));
      if (-retraso > res.sobrepaso && std::fabs(vMesa) > 0.5) res.sobrepaso = -retraso;
      if (std::fabs(err) > 1.5 * gradosPaso && !perdido) { perdido = true; tPerdido = t; }
      if (std::fabs(err) <= 1.0 * gradosPaso + 1e-9 && perdido) { perdido = false; res.recuperacion = std::max(res.recuperacion, t - tPerdido); }
      if (t >= e.tCorte0 && t <= e.tCorte1) res.errCorte = std::max(res.errCorte, std::fabs(err));
    }
  }
  if (perdido) res.recuperacion = 99;

  // Rizado en el tramo estable
  std::vector<double> iv;
  for (size_t i = 1; i < tPasos.size(); i++) {
    if (tPasos[i - 1] < e.tCorte0 || tPasos[i] > e.tCorte1 || dPasos[i] != dPasos[i - 1]) continue;
    iv.push_back(tPasos[i] - tPasos[i - 1]);
  }
  if (iv.size() > 2) {
    double m = 0, s = 0;
    for (double x : iv) m += x;
    m /= iv.size();
    for (double x : iv) s += (x - m) * (x - m);
    res.rizado = std::sqrt(s / iv.size()) / m;
  }
  // Aceleración instantánea pedida (entre pasos consecutivos del mismo sentido)
  for (size_t i = 2; i < tPasos.size(); i++) {
    if (dPasos[i] != dPasos[i - 1] || dPasos[i - 1] != dPasos[i - 2]) continue;
    double v1 = 1 / (tPasos[i - 1] - tPasos[i - 2]), v2 = 1 / (tPasos[i] - tPasos[i - 1]);
    double a = std::fabs(v2 - v1) / ((tPasos[i] - tPasos[i - 2]) / 2) / pasosVuelta;
    res.acelMax = std::max(res.acelMax, a);
  }
  return res;
}

int main() {
  const int micro = 2;   // el de la máquina (con más micropasos cae el par incremental)
  printf("Divisor: %.4f °/mm (z30 mn2 β20°), reducción %.0f, micropaso %d (1 paso = %.4f°), motor %.0f rpm máx.\n",
         GRADOS_MM, REDUCCION, micro, 360.0 / (200 * micro * REDUCCION), RPM_MAX);
  printf("A = algoritmo actual (pide la aceleración que haga falta).\n");
  printf("C = feedforward + recuperación de tiempo mínimo, limitado a la aceleración indicada.\n");
  printf("sobrep. = cuánto se adelanta el divisor (p. ej. al pararse la mesa de golpe).\n");
  struct Alg { const char* nombre; int alg; double acel; };
  const Alg algs[] = {{"A actual", 0, 0}, {"C  50 r/s²", 2, 50}, {"C 200 r/s²", 2, 200}, {"C 500 r/s²", 2, 500}};
  for (const Escenario& e : escenarios()) {
    printf("\n== %s ==\n", e.nombre);
    printf("%-11s %10s %10s %10s %11s %8s %16s\n", "algoritmo", "retraso°", "recup. ms",
           "sobrep.°", "err corte°", "rizado", "acel pedida r/s²");
    for (const Alg& a : algs) {
      Resultado r = simular(e, a.alg, micro, a.acel);
      char rec[16];
      if (r.recuperacion >= 99) snprintf(rec, sizeof(rec), "no recup.");
      else snprintf(rec, sizeof(rec), "%.0f", r.recuperacion * 1000);
      char corte[16] = "-", riz[16] = "-";
      if (e.tCorte1 > 0) { snprintf(corte, sizeof(corte), "%.4f", r.errCorte); snprintf(riz, sizeof(riz), "%.0f%%", r.rizado * 100); }
      printf("%-11s %10.4f %10s %10.4f %11s %8s %16.0f\n", a.nombre, r.retrasoMax, rec, r.sobrepaso, corte, riz, r.acelMax);
    }
  }
  return 0;
}
