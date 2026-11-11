#ifndef END_EFFECTOR_PORT_H
#define END_EFFECTOR_PORT_H

#include <stdbool.h>
#include "main.h"

/* Internal, foreground-only SPI3 transport. Errors latch per driver until init. */
void end_effector_port_init(SPI_HandleTypeDef *spi);
bool end_effector_port_ok(unsigned id);

#endif
