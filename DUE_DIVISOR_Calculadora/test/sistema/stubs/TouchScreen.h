// Táctil simulado: el banco decide qué punto (en coordenadas crudas) se está
// pulsando. Cada lectura cuesta tiempo, como en el Due (lecturas analógicas).
#pragma once
#include <Arduino.h>

struct TSPoint { int x = 0, y = 0, z = 0; };

TSPoint toqueActual();   // lo implementa el banco

class TouchScreen {
 public:
  TouchScreen(int, int, int, int, int) {}
  TSPoint getPoint() { avanzarUs(300); return toqueActual(); }
};
