#pragma once

#ifndef _WIN32

#include <cerrno>
#include <climits>
#include <cstdio>

/*
 * Microsoft uses __declspec(dllexport).
 * GCC uses a visibility attribute instead.
 */
#ifndef __declspec
#define __declspec(x) __attribute__((visibility("default")))
#endif

/*
 * fopen_s is a Microsoft-specific function.
 * Provide a small Linux-compatible implementation.
 */
inline int fopen_s(
    FILE **file,
    const char *filename,
    const char *mode)
{
  if (file == nullptr || filename == nullptr || mode == nullptr) {
    return EINVAL;
  }

  *file = std::fopen(filename, mode);

  if (*file == nullptr) {
    return errno != 0 ? errno : 1;
  }

  return 0;
}

#endif
