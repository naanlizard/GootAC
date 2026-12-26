#pragma once
#include "config.h"

#ifdef FW_VERSION
#error "Delete FW_VERSION from src/config.h: the version is now in src/version.h"
#endif

// Digits and dots only: manage.py compares it as a number and HomeKit shows it.
#define FW_VERSION "1.50"
