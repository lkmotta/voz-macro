#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "config.h"
#include "tela.h"

static Adafruit_SSD1306 display(SCR_W, SCR_H, &Wire, -1);
static bool disponivel = false;

void iniciarTela() {
  Wire.begin(OLED_SDA, OLED_SCL);
  disponivel = display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (!disponivel) Serial.println("OLED indisponivel; acompanhe pela serial.");
}

void oled(const char* a, const char* b, const char* c, const char* d) {
  if (!disponivel) return;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextWrap(false);
  display.setTextColor(SSD1306_WHITE);
  const char* linhas[] = {a, b, c, d};
  for (int i = 0; i < 4; ++i) {
    display.setCursor(0, 16 * i);
    display.print(linhas[i]);
  }
  display.display();
}
