#pragma once
#include <stdint.h>

// Funktionsprototypen für die Displayfunktionen

void display_init(void);                          // Display und Backlight initialisieren
void display_fill(uint16_t color);                // Füllt den Bildschirm mit einer Farbe
void display_draw_line(int x, int y, const char *text); // Zeichnet Text auf den Bildschirm
void display_set_brightness(uint8_t value);      // Setzt Helligkeit per Duty Cycle (0-255)
void display_set_brightness_percent(uint8_t percent);  // Setzt Helligkeit als Prozentwert (0-100%)
