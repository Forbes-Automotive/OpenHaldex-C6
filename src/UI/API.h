#pragma once

#include "ESP/Defs.h"

void setupAPI();
// Function declarations only (implementations in .cpp)
void setupWebServer();
extern AsyncWebServer webServer;