// Copyright (C) 2020 Alain Turbide
// Copyright (C) 2025-2026 Tim Pletcher
//
// This file is part of honeywell-ecp-bus, taken from esphome-vistaECP-idf and derived from esphome-vistaECP
// (https://github.com/Dilbert66/esphome-vistaECP).
//
// Licensed under the GNU Lesser General Public License v2.1.
// See COPYING.LESSER in the project root for details.

#pragma once

#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "hal/uart_ll.h"
#include <sys/time.h>
#include <vector>
#include <ctime>
#include "helper_structs.h"
#include "helper_enums.h"

// True if cbuf[start..len) sums to 0 modulo 256, as a frame with its checksum byte does.
bool valid_chksum(const char *cbuf, int start, int len);

// Two's-complement checksum over cbuf[start..start+len): the byte that makes the frame sum to 0.
uint8_t calc_chksum_two(const char *cbuf, int start, int len);

// Validate a frame whose last byte is a two's-complement checksum.
// Sums bytes cbuf[start..len-1) and checks whether ~sum+1 equals cbuf[len-1].
bool valid_chksum_two(const char *cbuf, int start, int len);

// Returns true if string s represents a valid integer in the given base.
// Rejects empty strings and strings with leading whitespace.
bool is_int(const std::string &s, int base);

// BCD to decimal, up to three digits: 0x0123 -> 123.
int to_dec(int n);

// Parse a string as an integer in the given base.
// Returns 0 for empty or whitespace-only strings; otherwise equivalent to strtol().
int to_int(const std::string &s, int base);

// True if the first 'len' bytes of a1 and a2 are identical.
bool are_equal(const char *a1, const char *a2, uint8_t len);
