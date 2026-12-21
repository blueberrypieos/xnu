/*
 * SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026 The Blueberry Pie OS Authors
 */
#ifndef _PIE_TRIAL_BOOT_H_
#define _PIE_TRIAL_BOOT_H_

#include <stddef.h>
#include <stdint.h>

#define PIE_BOOT_ROOT_MAX 255U
#define PIE_BOOT_POOL_MAX 239U

enum { PIE_BOOT_ARG_INVALID = -1, PIE_BOOT_ARG_ABSENT = 0, PIE_BOOT_ARG_PRESENT = 1 };

/* Return one unique key=value token. Reject bare, empty, repeated or truncated values. */
static inline int
pie_boot_arg_value(const char *args, const char *key, char *value, size_t capacity)
{
	size_t keylen = 0;
	int found = PIE_BOOT_ARG_ABSENT;
	if (args == NULL || key == NULL || value == NULL || capacity == 0) return PIE_BOOT_ARG_INVALID;
	value[0] = '\0';
	while (key[keylen] != '\0') keylen++;
	if (keylen == 0) return PIE_BOOT_ARG_INVALID;
	while (*args != '\0') {
		while (*args == ' ' || *args == '\t') args++;
		const char *end = args;
		while (*end != '\0' && *end != ' ' && *end != '\t') end++;
		const char *equal = args;
		while (equal != end && *equal != '=') equal++;
		size_t n = (size_t)(equal - args), i = 0;
		if (n == keylen) {
			while (i < keylen && args[i] == key[i]) i++;
			if (i == keylen) {
				if (found != PIE_BOOT_ARG_ABSENT || equal == end || equal + 1 == end ||
				    (size_t)(end - equal - 1) >= capacity) {
					value[0] = '\0';
					return PIE_BOOT_ARG_INVALID;
				}
				n = (size_t)(end - equal - 1);
				for (i = 0; i < n; i++) value[i] = equal[i + 1];
				value[n] = '\0';
				found = PIE_BOOT_ARG_PRESENT;
			}
		}
		args = end;
	}
	return found;
}

/* Return 0 or 1. Return -1 for an explicit value other than one exact digit. */
static inline int
pie_boot_trial_mode(const char *args)
{
	char value[2];
	int found = pie_boot_arg_value(args, "pie_trial", value, sizeof(value));
	if (found == PIE_BOOT_ARG_ABSENT) return 0;
	if (found != PIE_BOOT_ARG_PRESENT || (value[0] != '0' && value[0] != '1')) return -1;
	return value[0] - '0';
}

static inline int
pie_boot_name_char(char c)
{
	return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
	    (c >= '0' && c <= '9') || c == '_' || c == '-' || c == '.' || c == ':';
}

/* Accept one pool/root/leaf filesystem name. Copy the pool only on success. */
static inline int
pie_boot_root_name(const char *name, char *pool, size_t capacity)
{
	size_t n = 0, p = 0;
	if (name == NULL || pool == NULL || capacity == 0) return 0;
	pool[0] = '\0';
	while (n <= PIE_BOOT_ROOT_MAX && name[n] != '\0') n++;
	if (n > PIE_BOOT_ROOT_MAX || n < 8) return 0;
	if (!((name[0] >= 'a' && name[0] <= 'z') || (name[0] >= 'A' && name[0] <= 'Z'))) return 0;
	while (p < n && name[p] != '/') {
		if (!pie_boot_name_char(name[p])) return 0;
		p++;
	}
	if (p == 0 || p > PIE_BOOT_POOL_MAX || p >= capacity || p + 6 >= n) return 0;
	if (name[p + 1] != 'r' || name[p + 2] != 'o' || name[p + 3] != 'o' ||
	    name[p + 4] != 't' || name[p + 5] != '/') return 0;
	if ((p == 6 && name[0] == 'm' && name[1] == 'i' && name[2] == 'r' && name[3] == 'r' && name[4] == 'o' && name[5] == 'r') ||
	    (p == 5 && name[0] == 'r' && name[1] == 'a' && name[2] == 'i' && name[3] == 'd' && name[4] == 'z') ||
	    (p == 5 && name[0] == 'd' && name[1] == 'r' && name[2] == 'a' && name[3] == 'i' && name[4] == 'd')) return 0;
	const char *leaf = name + p + 6;
	if (leaf[0] == '.' && (leaf[1] == '\0' || (leaf[1] == '.' && leaf[2] == '\0'))) return 0;
	for (size_t i = p + 6; i < n; i++) if (!pie_boot_name_char(name[i])) return 0;
	for (size_t i = 0; i < p; i++) pool[i] = name[i];
	pool[p] = '\0';
	return 1;
}

/* Accept a decimal boot deadline from 60 to 86400 seconds. */
static inline int
pie_boot_trial_seconds(const char *value, uint32_t *seconds)
{
	uint32_t n = 0;
	if (value == NULL || seconds == NULL || value[0] == '\0') return 0;
	for (const char *c = value; *c != '\0'; c++) {
		if (*c < '0' || *c > '9' || n > (86400U - (uint32_t)(*c - '0')) / 10U) return 0;
		n = n * 10U + (uint32_t)(*c - '0');
	}
	if (n < 60U) return 0;
	*seconds = n;
	return 1;
}

/* With pie_trial=1, accept pie_watchdog only as absent or exactly 1. */
static inline int
pie_boot_trial_watchdog(const char *args)
{
	char value[2];
	int found = pie_boot_arg_value(args, "pie_watchdog", value, sizeof(value));
	return found == PIE_BOOT_ARG_ABSENT || (found == PIE_BOOT_ARG_PRESENT && value[0] == '1');
}

#endif
