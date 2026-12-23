/*
 * memcpy / memset for the freestanding test image (linked with -nostdlib;
 * GCC may emit calls to these for structure copies and initialisers).
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <stddef.h>

void *memcpy(void *dst, const void *src, size_t n)
{
	unsigned char *d = dst;
	const unsigned char *s = src;

	while (n-- != 0U) {
		*d++ = *s++;
	}
	return dst;
}

void *memset(void *dst, int c, size_t n)
{
	unsigned char *d = dst;

	while (n-- != 0U) {
		*d++ = (unsigned char)c;
	}
	return dst;
}
