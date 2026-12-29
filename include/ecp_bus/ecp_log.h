// Copyright (C) 2020 Alain Turbide
// Copyright (C) 2025-2026 Tim Pletcher
//
// This file is part of honeywell-ecp-bus, taken from esphome-vistaECP-idf and derived from esphome-vistaECP
// (https://github.com/Dilbert66/esphome-vistaECP).
//
// Licensed under the GNU Lesser General Public License v2.1.
// See COPYING.LESSER in the project root for details.

#pragma once

#include <cstdarg>

// The bus code logs through a hook, so each app can send it to its own logger.
// ESP-IDF's logger would drop most of it: ESPHome compiles that at ERROR.
enum class EcpLogLevel { ERROR, WARN, INFO, DEBUG };

using EcpLogHook = void (*)(EcpLogLevel level, const char *tag, int line, const char *format, va_list args);

// Set once, before the bus starts.  Until then nothing is logged.
void ecp_set_log_hook(EcpLogHook hook);

void ecp_log(EcpLogLevel level, const char *tag, int line, const char *format, ...)
    __attribute__((format(printf, 4, 5)));

#define ECP_LOGE(tag, ...) ecp_log(EcpLogLevel::ERROR, tag, __LINE__, __VA_ARGS__)
#define ECP_LOGW(tag, ...) ecp_log(EcpLogLevel::WARN, tag, __LINE__, __VA_ARGS__)
#define ECP_LOGI(tag, ...) ecp_log(EcpLogLevel::INFO, tag, __LINE__, __VA_ARGS__)
#define ECP_LOGD(tag, ...) ecp_log(EcpLogLevel::DEBUG, tag, __LINE__, __VA_ARGS__)
