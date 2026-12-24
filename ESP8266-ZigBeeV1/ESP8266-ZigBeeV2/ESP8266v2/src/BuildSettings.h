// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Evaluate the actual ESP8266 build flags. Never redefine F_CPU or the MMU.
// The shared second heap has the same sizes but is a different memory layout.
#if !defined(ESP8266)
#error "Radio154 requires an ESP8266. Select Tools > Board > ESP8266 Boards > LOLIN(WEMOS) D1 R2 & mini."
#else
#if !defined(F_CPU) || F_CPU != 160000000L
#error "Radio154 requires Tools > CPU Frequency > 160 MHz."
#endif
#if !defined(MMU_IRAM_SIZE) || MMU_IRAM_SIZE != 0xC000 || \
    !defined(MMU_ICACHE_SIZE) || MMU_ICACHE_SIZE != 0x4000 || \
    defined(MMU_IRAM_HEAP) || defined(MMU_EXTERNAL_HEAP)
#error "Radio154 requires Tools > MMU > 16KB cache + 48KB IRAM (IRAM). Select the option without a 2nd Heap."
#endif
#endif
