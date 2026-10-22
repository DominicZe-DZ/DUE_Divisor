// Pantalla simulada: guarda el texto escrito desde el último borrado de pantalla
// (para que el banco compruebe lo que se ve) y cuesta tiempo como la real
// (bus paralelo de 8 bits: ~0,1 µs por píxel), que es lo que retrasa el bucle.
#pragma once
#include <Arduino.h>
#include <vector>

#define TFT_BLACK    0x0000
#define TFT_WHITE    0xFFFF
#define TFT_RED      0xF800
#define TFT_GREEN    0x07E0
#define TFT_CYAN     0x07FF
#define TFT_YELLOW   0xFFE0
#define TFT_ORANGE   0xFD20
#define TFT_DARKGREY 0x7BEF

struct TextoPantalla { int x, y, tam; uint16_t color; std::string texto; };
inline std::vector<TextoPantalla> textosPantalla;
inline long borradosPantalla = 0;

class MCUFRIEND_kbv {
  int cx = 0, cy = 0, tam = 1; uint16_t color = TFT_WHITE;
  void coste(double pixeles) { avanzarUs(pixeles * 0.1); }
  // Lo que se pinta encima tapa lo anterior (rectángulo relleno o texto en el mismo sitio)
  void tapa(int x, int y, int w, int h) {
    std::vector<TextoPantalla> quedan;
    for (auto& tx : textosPantalla)
      if (!(tx.x >= x && tx.x < x + w && tx.y >= y && tx.y < y + h)) quedan.push_back(tx);
    textosPantalla.swap(quedan);
  }
  void escribe(const std::string& t) {
    for (size_t i = 0; i < textosPantalla.size(); i++)
      if (textosPantalla[i].x == cx && textosPantalla[i].y == cy && textosPantalla[i].tam == tam &&
          textosPantalla[i].texto.size() <= t.size() && textosPantalla[i].texto != t) {
        textosPantalla.erase(textosPantalla.begin() + i); i--;
      }
    textosPantalla.push_back({cx, cy, tam, color, t});
    coste(t.size() * 6.0 * 8.0 * tam * tam);
    cx += (int)t.size() * 6 * tam;
  }
 public:
  uint16_t readID() { return 0x9486; }
  void begin(uint16_t) {}
  void setRotation(int) {}
  int16_t height() { return 320; }
  void fillScreen(uint16_t) { textosPantalla.clear(); borradosPantalla++; coste(480.0 * 320.0); }
  void setTextSize(int s) { tam = s; }
  void setTextColor(uint16_t c) { color = c; }
  void setTextColor(uint16_t c, uint16_t) { color = c; }
  void setCursor(int x, int y) { cx = x; cy = y; }
  void print(const char* t) { escribe(t); }
  void print(const String& t) { escribe(t.s); }
  void print(char c) { escribe(std::string(1, c)); }
  void print(double v, int dec = 2) { char b[40]; snprintf(b, sizeof(b), "%.*f", dec, v); escribe(b); }
  void drawRect(int, int, int w, int h, uint16_t) { coste(2.0 * (w + h)); }
  void fillRect(int x, int y, int w, int h, uint16_t) { tapa(x, y, w, h); coste((double)w * h); }
  void fillTriangle(int, int, int, int, int, int, uint16_t) { coste(300); }
  void drawLine(int, int, int, int, uint16_t) { coste(60); }
  void drawBitmap(int, int, const uint8_t*, int w, int h, uint16_t) { coste((double)w * h); }
  void getTextBounds(const char* t, int16_t, int16_t, int16_t* x1, int16_t* y1, uint16_t* w, uint16_t* h) {
    *x1 = 0; *y1 = 0; *w = (uint16_t)(strlen(t) * 6 * tam); *h = (uint16_t)(8 * tam);
  }
};
