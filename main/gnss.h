#pragma once
#include <stdint.h>   // <-- wichtig für uint32_t

typedef struct {
    double lat;
    double lon;
} gnss_fix_t;

// wird gerufen, wenn eine *gueltige* RMC (Status=A) reinkommt
typedef void (*gnss_fix_cb_t)(const gnss_fix_t *fix);

// startet GNSS (Power + UART + Task) und ruft cb bei Fix
void gnss_init(gnss_fix_cb_t cb);

// Zeitpunkt (FreeRTOS-Ticks) des letzten *irgendeinen* NMEA-Empfangs
uint32_t gnss_get_last_nmea_tick(void);
