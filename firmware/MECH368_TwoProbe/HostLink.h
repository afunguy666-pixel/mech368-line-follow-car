#pragma once
#include <Arduino.h>

extern bool binaryMode;
extern bool telemetryEnabled;

void pollHost();
void reportEvent(uint8_t id, const char* json);
void reportTelemetry(const uint8_t* payload72);
void finishCommand(uint8_t cmd, uint32_t seq, uint8_t code, const char* json = nullptr);
void commandProgress(uint8_t cmd, uint32_t seq, const char* json);

// Implemented by the sketch, called from the main loop.
void controlCommand(uint8_t cmd, uint32_t seq, const uint8_t* data, uint16_t size);
void legacyCommand(char ch);
bool isStopped();
