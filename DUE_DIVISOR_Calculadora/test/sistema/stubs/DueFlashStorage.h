// Flash simulada: cuenta escrituras (desgaste) y se puede guardar/cargar de un
// fichero para simular apagar y encender.
#pragma once
#include <Arduino.h>

inline long escriturasFlash = 0;

class DueFlashStorage {
 public:
  byte read(uint32_t address) { return flashSimulada[address]; }
  bool write(uint32_t address, byte value) { return write(address, &value, 1); }
  bool write(uint32_t address, byte* data, uint32_t len) {
    if (address % 4) { fprintf(stderr, "FLASH: dirección no alineada %u\n", address); abort(); }
    memcpy(flashSimulada + address, data, len);
    escriturasFlash++;
    return true;
  }
};
