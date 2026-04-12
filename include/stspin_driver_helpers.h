#ifndef STSPIN_DRIVER_HELPERS_H
#define STSPIN_DRIVER_HELPERS_H

#include "Arduino.h"
#include "drivers/stspin32g4/STSPIN32G4.h"
void set_dead_time_minimum(STSPIN32G4 driver, bool value);
void set_deglitch_time_vds(STSPIN32G4 driver, int value);

#endif // STSPIN_DRIVER_HELPERS_H