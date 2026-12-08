#pragma once

#include <OpenHaldexC6_defs.h>

void setupIO();
void updateTriggers(void *arg);

// Bench self-test: hold the mode button while powering up. No WiFi needed.
bool bootSelfTestCheck(); // call after setupIO(), before setupButtons(): true = button held -> LED colour cycle done
void bootSelfTestStart(); // call after setupTasks(): repeats the CAN loop test, fast green blink = pass, solid red = fail