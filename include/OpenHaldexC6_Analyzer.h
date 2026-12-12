#pragma once

#include <OpenHaldexC6_defs.h>

struct CanFdFrame; // OpenHaldexC6_canfd.h (up to 64 bytes)

void setupAnalyzer();
void setAnalyzerMode(bool enable);
void setAnalyzerSerialMode(bool enable);
void analyzerQueueFrame(const twai_message_t &frame, uint8_t bus);
void analyzerQueueFdFrame(const CanFdFrame &frame, uint8_t bus); // V11.00.19: CAN FD / long frames (FD board)
uint32_t analyzerDroppedFrames();                                // V11.00.19: frames lost to a full queue