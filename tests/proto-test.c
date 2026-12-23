// SPDX-License-Identifier: GPL-2.0
/* Userspace checks of the packet encoders against captured USB traffic. */
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <linux/input.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef int8_t s8;

static int fixp_sin16(int deg)
{
	return lround(sin(deg * M_PI / 180) * 0x7fff);
}

#include "../t150-proto.h"

#define CHECK(buf, ...) do {						\
	const u8 want[] = { __VA_ARGS__ };				\
	assert(!memcmp(buf, want, sizeof(want)));			\
} while (0)

int main(void)
{
	struct ff_effect e;
	u8 p[16];

	/* captured: Windows driver and real wheel */
	t150_encode_gain(p, 0xbffe);
	CHECK(p, 0x43, 0x60);
	t150_encode_mode(p, T150_MODE_OPEN);
	CHECK(p, 0x42, 0x04);
	t150_encode_setting(p, T150_SET_RANGE, 0xd555);
	CHECK(p, 0x40, 0x11, 0x55, 0xd5);
	t150_encode_play(p, 1, 1);
	CHECK(p, 0x41, 0x01, 0x41, 0x01);

	memset(&e, 0, sizeof(e));
	e.type = FF_PERIODIC;
	e.u.periodic.waveform = FF_SINE;
	e.id = 1;
	e.replay.length = 0x0e74;
	t150_encode_commit(p, &e);
	CHECK(p, 0x01, 0x01, 0x22, 0x40, 0x74, 0x0e, 0, 0, 0, 0x2a, 0, 0x38,
	      0, 0, 0);

	/* limits */
	t150_encode_gain(p, 0);
	CHECK(p, 0x43, 0x00);
	t150_encode_gain(p, 0xffff);
	CHECK(p, 0x43, 0x80);
	t150_encode_play(p, 0, 1000);
	CHECK(p, 0x41, 0x00, 0x41, 0xff);

	/* half a turn of phase is half the byte range */
	e.u.periodic.phase = 0x8000;
	t150_encode_update(p, &e);
	assert(p[5] == 0x80);

	/* fade length is independent of attack length */
	e.u.periodic.envelope.attack_length = 0x0102;
	e.u.periodic.envelope.fade_length = 0x0304;
	t150_encode_first(p, &e);
	CHECK(p, 0x02, 0x38, 0, 0x02, 0x01, 0, 0x04, 0x03, 0, 0x46, 0x54);

	/* constant force follows direction */
	memset(&e, 0, sizeof(e));
	e.type = FF_CONSTANT;
	e.u.constant.level = 0x7fff;
	e.direction = 0x4000;
	t150_encode_update(p, &e);
	assert((s8)p[3] == 64);
	e.direction = 0xc000;
	t150_encode_update(p, &e);
	assert((s8)p[3] == -64);

	/* extreme spring values stay in the documented ranges */
	memset(&e, 0, sizeof(e));
	e.type = FF_SPRING;
	e.u.condition[0].center = 0x7fff;
	e.u.condition[0].deadband = 0xffff;
	e.u.condition[0].right_saturation = 0xffff;
	t150_encode_update(p, &e);
	CHECK(p, 0x05, 0x0e, 0, 0, 0, 0xf4, 0x01, 0xe8, 0x03, 0x54, 0);

	/* a report seen on a real T150RS with both pedals released */
	{
		u8 r[15] = { 0x07, 0x9f, 0x7e, 0xff, 0x03, 0xff, 0x03,
			     0xff, 0x03, 0, 0, 0, 0, 0, 0x0f };

		t150_invert_pedals(r, sizeof(r), 2);
		assert(r[3] == 0xff && r[4] == 0x03);
		assert(r[5] == 0 && r[6] == 0);
		t150_invert_pedals(r, sizeof(r), 2);
		t150_invert_pedals(r, sizeof(r), 7);
		CHECK(r, 0x07, 0x9f, 0x7e, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
		      0x0f);
		t150_invert_pedals(r, sizeof(r), 7);
		assert(r[3] == 0xff && r[4] == 0x03);
	}

	puts("all protocol tests passed");
	return 0;
}
