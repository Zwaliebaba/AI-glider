#pragma once

#include <windows.h>

#include <cstdio>
#include <stdexcept>

inline void check(HRESULT result, const char *what) {
    if (SUCCEEDED(result)) return;
    char text[160];
    std::snprintf(text, sizeof text, "%s failed with code 0x%08lX", what,
                  static_cast<unsigned long>(result));
    throw std::runtime_error(text);
}
