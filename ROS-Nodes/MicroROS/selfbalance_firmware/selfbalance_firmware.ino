/*
 * Self Balance Motorcycle - firmware (ESP32-S3 SuperMini)
 * Estrutura conforme descricao_firmware.md: o SelfBalanceMotoManager e o unico objeto criado aqui.
 *
 * Dependencias (Library Manager): micro_ros_arduino (branch do seu ROS 2), Adafruit GFX, Adafruit SSD1306.
 * Ajustes (pinos, Wi-Fi, IP do agent, topicos, ganhos iniciais): config.h
 */
#include "SelfBalanceMotoManager.h"

void setup() {
  SelfBalanceMotoManager::instance().Setup();
}

void loop() {
  SelfBalanceMotoManager::instance().Loop1();     // Loop0 roda na task "terminal" (core 0)
}
