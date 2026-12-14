/*
 * Host-side helper for tests/dbc/test_dbc.py: runs the firmware's own CAN
 * packing code (lib/motorctl/src/canproto.c) so the DBC file can be checked
 * against it.
 *
 *   canproto_vectors gen <n> <seed>   encode n random messages of each type,
 *                                     one JSON object per line
 *   canproto_vectors decode           read "<id> <16 hex digits>" lines and
 *                                     print the firmware's decode as JSON
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "motorctl/canproto.h"

#define NODE 1U

static uint32_t rng;

static uint32_t next(void)
{
	rng = rng * 1664525U + 1013904223U;
	return rng >> 8;
}

static float uniform(float lo, float hi)
{
	return lo + (hi - lo) * (float)(next() & 0xFFFFU) / 65535.0f;
}

static void print_frame(const struct mc_can_frame *f)
{
	printf("\"id\": %u, \"dlc\": %u, \"data\": \"", (unsigned int)f->id, f->dlc);
	for (int i = 0; i < 8; i++) {
		printf("%02x", f->data[i]);
	}
	printf("\"");
}

static void gen(int n)
{
	static const float lim[] = {0.0f, 200.0f, 1.5f, 0.95f, 0.0f};

	for (int i = 0; i < n; i++) {
		struct mc_can_frame f;
		struct mc_cmd c = {
			.mode = (enum mc_mode)(next() % MC_MODE_COUNT),
			.flags = (uint8_t)(next() & 1U),
			.counter = (uint8_t)next(),
		};

		c.setpoint = uniform(-lim[c.mode], lim[c.mode]);
		mc_can_encode_cmd(NODE, &c, &f);
		printf("{\"msg\": \"cmd\", \"mode\": %d, \"flags\": %u, \"setpoint\": %.9g, "
		       "\"counter\": %u, ", (int)c.mode, c.flags, (double)c.setpoint, c.counter);
		print_frame(&f);
		printf("}\n");

		struct mc_telem t = {
			.speed_rpm = uniform(-250.0f, 250.0f),
			.current_a = uniform(-2.5f, 2.5f),
			.vm_v = uniform(-1.0f, 30.0f), /* negative saturates to 0 */
			.mode = (uint8_t)(next() % MC_MODE_COUNT),
			.faults = (uint8_t)(next() & 0x3FU),
		};

		if (i == 0) { /* saturation corner */
			t.speed_rpm = 4000.0f;
			t.current_a = -40.0f;
			t.vm_v = 70.0f;
		}
		mc_can_encode_telem(NODE, &t, &f);
		printf("{\"msg\": \"telem\", \"speed\": %.9g, \"current\": %.9g, \"vm\": %.9g, "
		       "\"mode\": %u, \"faults\": %u, ", (double)t.speed_rpm, (double)t.current_a,
		       (double)t.vm_v, t.mode, t.faults);
		print_frame(&f);
		printf("}\n");

		struct mc_heartbeat h = {
			.state = (uint8_t)(next() % 4U),
			.faults = (uint8_t)(next() & 0x3FU),
			.uptime_ms = next() * 131U,
			.cmd_count = (uint8_t)next(),
			.counter = (uint8_t)next(),
		};

		mc_can_encode_heartbeat(NODE, &h, &f);
		printf("{\"msg\": \"hb\", \"state\": %u, \"faults\": %u, \"uptime\": %u, "
		       "\"cmd_count\": %u, \"counter\": %u, ", h.state, h.faults,
		       (unsigned int)h.uptime_ms, h.cmd_count, h.counter);
		print_frame(&f);
		printf("}\n");
	}
}

static void decode(void)
{
	const struct mc_can_limits lim = {200.0f, 1.5f, 0.95f};
	char line[128];

	while (fgets(line, sizeof(line), stdin) != NULL) {
		unsigned int id;
		char hex[32];
		struct mc_can_frame f = {.dlc = 8U};

		if (sscanf(line, "%u %16s", &id, hex) != 2) {
			continue;
		}
		f.id = id;
		for (int i = 0; i < 8; i++) {
			unsigned int b;

			sscanf(&hex[2 * i], "%2x", &b);
			f.data[i] = (uint8_t)b;
		}
		if (id == MC_CAN_ID_CMD_BASE + NODE) {
			struct mc_cmd c = {0};
			const int rc = mc_can_decode_cmd(NODE, &f, &lim, &c);

			printf("{\"rc\": %d, \"mode\": %d, \"flags\": %u, \"setpoint\": %.9g, "
			       "\"counter\": %u}\n", rc, (int)c.mode, c.flags, (double)c.setpoint,
			       c.counter);
		} else if (id == MC_CAN_ID_TELEM_BASE + NODE) {
			struct mc_telem t = {0};
			const int rc = mc_can_decode_telem(NODE, &f, &t);

			printf("{\"rc\": %d, \"speed\": %.9g, \"current\": %.9g, \"vm\": %.9g, "
			       "\"mode\": %u, \"faults\": %u}\n", rc, (double)t.speed_rpm,
			       (double)t.current_a, (double)t.vm_v, t.mode, t.faults);
		} else if (id == MC_CAN_ID_HB_BASE + NODE) {
			struct mc_heartbeat h = {0};
			const int rc = mc_can_decode_heartbeat(NODE, &f, &h);

			printf("{\"rc\": %d, \"state\": %u, \"faults\": %u, \"uptime\": %u, "
			       "\"cmd_count\": %u, \"counter\": %u}\n", rc, h.state, h.faults,
			       (unsigned int)h.uptime_ms, h.cmd_count, h.counter);
		}
	}
}

int main(int argc, char **argv)
{
	if (argc >= 2 && strcmp(argv[1], "decode") == 0) {
		decode();
		return 0;
	}
	const int n = (argc >= 3) ? atoi(argv[2]) : 200;

	rng = (argc >= 4) ? (uint32_t)strtoul(argv[3], NULL, 0) : 1U;
	gen(n);
	return 0;
}
