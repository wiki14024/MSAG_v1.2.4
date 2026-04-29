#pragma once
#include <Arduino.h>

// ====================================================================
// KONFIGURACJA WIFI I CHMURY
// ====================================================================
#define WIFI_SSID "SmartHome"
#define WIFI_PASS "123456789"
#define HOSTNAME "msag" //http://msag.local

const String GOOGLE_SCRIPT_URL = "https://script.google.com/macros/s/AKfycbwhYfMLe6PS3PxiIYSjvXA-fwvaT6TM6Ta97vp9TzwSErPxCwhNvsFWI8d1dCimNf-w/exec";
const String FW_VERSION = "v1.2.4";
// ====================================================================
// Komendy Seriap Port
// HEATER_OFF - Grzałka natychmiast spadnie do 0%, a dioda zacznie mienić się kolorami tęczy.
// HEATER_ON -  System wróci do normalnej pracy (tryb Auto lub Manual
// HEATER_CAL - Wywołanie autokalibracji
// HEATER_CAL_DATA - Charakterystyka układu (PWM, NAPIĘCIE, MOC_W)
// ====================================================================

// ====================================================================
// PINY
// ====================================================================
#define PIN_DIP1 20 
#define PIN_DIP2 21 
#define PIN_DIP3 22 
#define PIN_DIP4 23 
#define PIN_LED1 19
#define PIN_LED2 18
#define PIN_PWM_OUT 14
#define PIN_SSR_SENSE 0
#define PIN_SPI_MOSI 2
#define PIN_SPI_MISO 3
#define PIN_SPI_SCK  4
#define PIN_SPI_CS   5
#define PIN_RGB 8
#define PIN_RST_OUT 6
#define PIN_RST_IN 7

const int pwmFreq = 5000;
const int pwmResolution = 10;
#define NUMPIXELS 1
