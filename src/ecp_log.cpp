// Copyright (C) 2020 Alain Turbide
// Copyright (C) 2025-2026 Tim Pletcher
//
// This file is part of honeywell-ecp-bus, taken from esphome-vistaECP-idf and derived from esphome-vistaECP
// (https://github.com/Dilbert66/esphome-vistaECP).
//
// Licensed under the GNU Lesser General Public License v2.1.
// See COPYING.LESSER in the project root for details.

#include "ecp_bus/ecp_log.h"

static EcpLogHook log_hook = nullptr;

void ecp_set_log_hook(EcpLogHook hook) { log_hook = hook; }

void ecp_log(EcpLogLevel level, const char *tag, int line, const char *format, ...) {
  if (log_hook == nullptr)
    return;
  va_list args;
  va_start(args, format);
  log_hook(level, tag, line, format, args);
  va_end(args);
}
