#pragma once

#include "BeaconDirection.h"

namespace beacon {

void begin();
void poll();   // idle returns immediately; one burst capture is bounded by MAX_FRAME_US
void waitForInput();  // yield until a falling edge or one scheduler tick
void clear();  // discard old direction history before enabling follow mode
bool calibrating();
const Reading &reading();

}  // namespace beacon
