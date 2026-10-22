// Arduino Due simulado en el PC para el banco de pruebas del sistema completo.
// Solo lo que usa el sketch. El tiempo y las interrupciones los lleva el banco
// (sistema.cpp): millis(), delay(), la pantalla y el táctil hacen avanzar el reloj.
#pragma once
#define HOST_ARDUINO_STUB 1
#include <cstdint>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <string>

typedef uint8_t byte;
typedef bool boolean;

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define CHANGE 2
#define A1 55
#define A2 56
#ifndef PI
#define PI 3.14159265358979f
#endif
#define PROGMEM

// --- Tiempo (lo implementa el banco) ---
unsigned long millis();
unsigned long micros();
void delay(unsigned long ms);
void avanzarUs(double us);

inline long map(long x, long in_min, long in_max, long out_min, long out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline int digitalRead(int) { return 0; }
inline void noInterrupts() {}
inline void interrupts() {}
inline int digitalPinToInterrupt(int p) { return p; }
inline void attachInterrupt(int, void (*)(), int) {}

// --- String mínima ---
class String {
 public:
  std::string s;
  String() {}
  String(const char* c) : s(c) {}
  String(const std::string& x) : s(x) {}
  String(float f) { char b[32]; snprintf(b, sizeof(b), "%.2f", f); s = b; }
  String& operator+=(char c) { s += c; return *this; }
  String& operator+=(const char* c) { s += c; return *this; }
  String operator+(float f) const { return String(s + String(f).s); }
  String operator+(const char* c) const { return String(s + c); }
  const char* c_str() const { return s.c_str(); }
  float toFloat() const { return (float)atof(s.c_str()); }
};

// --- Serial ---
struct SerialStub {
  void begin(long) {}
  void setInterruptPriority(int) {}
  template <class T> void print(const T&) {}
  template <class T> void println(const T&) {}
  void println() {}
};
inline SerialStub Serial;

// --- Registros y periféricos del SAM3X (solo lo que toca el sketch) ---
struct Pio { volatile uint32_t PIO_PDSR = 0, PIO_ODSR = 0, PIO_SODR = 0, PIO_CODR = 0; };
inline Pio pioA, pioB, pioC, pioD;
#define PIOA (&pioA)
#define PIOB (&pioB)
#define PIOC (&pioC)
#define PIOD (&pioD)
struct PinDescription { Pio* pPort; uint32_t ulPin; };
inline PinDescription g_APinDescription[80];

enum IRQn_Type { PIOA_IRQn, PIOB_IRQn, PIOC_IRQn, PIOD_IRQn, TC3_IRQn, TC4_IRQn };
inline void NVIC_SetPriority(IRQn_Type, uint32_t) {}
inline void NVIC_ClearPendingIRQ(IRQn_Type) {}
inline void NVIC_EnableIRQ(IRQn_Type) {}

struct TcChannel { volatile uint32_t TC_RC = 0, TC_CV = 0, TC_CCR = 0, TC_IER = 0, TC_IDR = 0, TC_SR = 0; };
struct Tc { TcChannel TC_CHANNEL[3]; };
inline Tc tc1;
#define TC1 (&tc1)
#define TC_CMR_WAVE 0
#define TC_CMR_WAVSEL_UP_RC 0
#define TC_CMR_TCCLKS_TIMER_CLOCK1 0
#define TC_IER_CPCS 1
#define TC_CCR_SWTRG 4
#define ID_TC3 30
#define ID_TC4 31
inline void pmc_set_writeprotect(bool) {}
inline void pmc_enable_periph_clk(int) {}
inline void TC_Configure(Tc*, int, uint32_t) {}
inline void TC_SetRC(Tc*, int, uint32_t) {}
void iniciarTimerSimulado(int canal);   // lo implementa el banco
inline void TC_Start(Tc*, int canal) { iniciarTimerSimulado(canal); }

struct CoreDebugStub { volatile uint32_t DEMCR = 0; };
inline CoreDebugStub coreDebug;
#define CoreDebug (&coreDebug)
#define CoreDebug_DEMCR_TRCENA_Msk (1UL << 24)
inline volatile uint32_t dwtCtrl = 0, dwtCyccnt = 0;
#define REG_DWT_CTRL   dwtCtrl
#define REG_DWT_CYCCNT dwtCyccnt

// Pines del generador y de la regla (en el Due los define nucleo.h)
inline Pio* stepPort = nullptr; inline uint32_t stepMask = 0;
inline Pio* dirPort  = nullptr; inline uint32_t dirMask  = 0;
inline Pio* encPortA = nullptr; inline uint32_t encMaskA = 0;
inline Pio* encPortB = nullptr; inline uint32_t encMaskB = 0;

// Flash simulada (la usa DueFlashStorage y la lectura directa del sketch)
inline uint8_t flashSimulada[4096];
#define IFLASH1_ADDR ((uintptr_t)flashSimulada)
