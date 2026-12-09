#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <string>
#include <vector>
#include <string.h>
#include "config.h"

enum DisplayScreen : uint8_t { BALANCE_SCREEN = 0, CONTROL_SCREEN = 1, DEBUG_SCREEN = 2 };

/*
 * Display SSD1306 128x32 (4 linhas x 21 colunas, fonte 6x8).
 *
 * update(texts): apaga e redesenha a tela escolhida (setScreen) com ate 4 linhas, em layout fixo:
 *   BALANCE_SCREEN : 4 linhas de texto simples
 *   CONTROL_SCREEN : linha 0 em barra invertida (titulo) + 3 linhas
 *   DEBUG_SCREEN   : 4 linhas + etiqueta "DBG" invertida no canto (linha 0 limitada a 16 colunas)
 * update() so desenha no buffer em RAM (nao usa I2C). O envio ao painel e feito por service(), em
 * pedacos de OLED_CHUNK_BYTES por chamada, pela task rapida do core 1, entre as leituras do MPU
 * (display e MPU dividem o mesmo barramento e o MPU precisa de 1 kHz).
 */
class Display {
 public:
  static Display& instance() { static Display d; return d; }

  bool begin() {
    ok_ = gfx_.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR, true, false);   // false: nao refaz Wire.begin()
    if (ok_) {
      gfx_.setRotation(OLED_ROTATION);
      gfx_.clearDisplay();
      gfx_.setTextSize(1);
      gfx_.setTextColor(SSD1306_WHITE);
      gfx_.setCursor(0, 0);
      gfx_.print("Iniciando...");
      gfx_.display();
    }
    Wire.setClock(I2C_FREQ_HZ);       // a biblioteca restaura o clock apos cada transacao propria
    return ok_;
  }

  void setScreen(uint8_t screen) { if (screen <= DEBUG_SCREEN) screen_ = screen; }
  uint8_t getScreen() const { return screen_; }
  bool isOk() const { return ok_; }

  // Retorna false se o frame anterior ainda esta sendo enviado (tente de novo no proximo ciclo).
  bool update(const std::vector<std::string> &texts) {
    if (!ok_ || frameReady_ || frameBusy_) return false;

    gfx_.clearDisplay();
    gfx_.setTextSize(1);
    gfx_.setTextColor(SSD1306_WHITE);

    const uint8_t scr = screen_;
    for (size_t i = 0; i < 4; ++i) {
      std::string line = (i < texts.size()) ? texts[i] : std::string();
      const size_t maxCols = (scr == DEBUG_SCREEN && i == 0) ? 16 : 21;
      if (line.size() > maxCols) line.resize(maxCols);
      const int y = (int)i * 8;
      if (scr == CONTROL_SCREEN && i == 0) {
        gfx_.fillRect(0, 0, OLED_WIDTH, 8, SSD1306_WHITE);
        gfx_.setTextColor(SSD1306_BLACK);
        gfx_.setCursor(0, y);
        gfx_.print(line.c_str());
        gfx_.setTextColor(SSD1306_WHITE);
      } else {
        gfx_.setCursor(0, y);
        gfx_.print(line.c_str());
      }
    }
    if (scr == DEBUG_SCREEN) {
      gfx_.fillRect(104, 0, 24, 8, SSD1306_WHITE);
      gfx_.setTextColor(SSD1306_BLACK);
      gfx_.setCursor(107, 0);
      gfx_.print("DBG");
      gfx_.setTextColor(SSD1306_WHITE);
    }

    memcpy(txBuf_, gfx_.getBuffer(), sizeof(txBuf_));
    __sync_synchronize();
    frameReady_ = true;
    return true;
  }

  // Chamado pela task rapida do core 1: envia no maximo um pedaco por chamada.
  void service() {
    if (!ok_) return;
    if (frameBusy_) {
      Wire.beginTransmission(OLED_ADDR);
      Wire.write((uint8_t)0x40);
      Wire.write(txBuf_ + off_, OLED_CHUNK_BYTES);
      Wire.endTransmission();
      off_ += OLED_CHUNK_BYTES;
      if (off_ >= sizeof(txBuf_)) { off_ = 0; frameBusy_ = false; }
    } else if (frameReady_) {
      static const uint8_t cmd[] = {0x21, 0, 127, 0x22, 0, 3};    // colunas 0..127, paginas 0..3
      Wire.beginTransmission(OLED_ADDR);
      Wire.write((uint8_t)0x00);
      Wire.write(cmd, sizeof(cmd));
      Wire.endTransmission();
      frameBusy_ = true;       // ordem importa: nunca deixar os dois flags falsos durante a transicao
      frameReady_ = false;
      off_ = 0;
    }
  }

  Display(const Display&) = delete;
  Display& operator=(const Display&) = delete;

 private:
  Display() : gfx_(OLED_WIDTH, OLED_HEIGHT, &Wire, -1, I2C_FREQ_HZ, I2C_FREQ_HZ) {}

  Adafruit_SSD1306 gfx_;
  bool ok_ = false;
  volatile uint8_t screen_ = BALANCE_SCREEN;
  uint8_t txBuf_[OLED_WIDTH * OLED_HEIGHT / 8];
  uint16_t off_ = 0;
  volatile bool frameReady_ = false, frameBusy_ = false;
};
