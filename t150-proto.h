/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Wire format of the Thrustmaster T150 / TMX, as reverse engineered by
 * Dario Pagani (https://github.com/scarburato/t150_driver).
 *
 * Pure encoders with no kernel dependencies beyond struct ff_effect, so they
 * can be tested in userspace. All multi-byte fields are little endian.
 */
#ifndef T150_PROTO_H
#define T150_PROTO_H

#define T150_MAX_EFFECTS	8	/* packet keys are one byte, 0x1c apart */

#define T150_FIRST_LEN		11
#define T150_UPDATE_LEN		11
#define T150_COMMIT_LEN		15
#define T150_PLAY_LEN		4
#define T150_GAIN_LEN		2
#define T150_SETTING_LEN	4
#define T150_MODE_LEN		2

#define T150_SET_AUTOCENTER	0x03
#define T150_SET_USE_AUTOCENTER	0x04
#define T150_SET_RANGE		0x11

#define T150_MODE_CLOSE		0x00
#define T150_MODE_OPEN		0x04
#define T150_MODE_PURGE		0x05

#define T150_GAIN_DEVICE_MAX	0x80

static inline void t150_put16(u8 *p, u16 v)
{
	p[0] = v & 0xff;
	p[1] = v >> 8;
}

static inline int t150_clamp(int v, int lo, int hi)
{
	return v < lo ? lo : v > hi ? hi : v;
}

static inline void t150_encode_mode(u8 *p, u8 mode)
{
	p[0] = 0x42;
	p[1] = mode;
}

static inline void t150_encode_setting(u8 *p, u8 setting, u16 value)
{
	p[0] = 0x40;
	p[1] = setting;
	t150_put16(p + 2, value);
}

/* 0..0xffff from userspace becomes one byte, 0..0x80, on the wire */
static inline void t150_encode_gain(u8 *p, u16 gain)
{
	p[0] = 0x43;
	p[1] = ((u32)gain * T150_GAIN_DEVICE_MAX + 0x7fff) / 0xffff;
}

static inline void t150_encode_play(u8 *p, int id, int times)
{
	p[0] = 0x41;
	p[1] = id;
	p[2] = times ? 0x41 : 0x00;
	p[3] = times ? t150_clamp(times, 1, 0xff) : 1;
}

/*
 * Input report 0x07: steering at byte 1, then three 10 bit pedal axes at
 * bytes 3, 5 and 7, which read 1023 when released. Flip in place those
 * selected by mask: bit 0 is byte 3, bit 1 is byte 5, bit 2 is byte 7.
 */
static inline void t150_invert_pedals(u8 *data, int size, unsigned int mask)
{
	int i, v;

	if (size < 9 || data[0] != 0x07)
		return;

	for (i = 3; i <= 7; i += 2, mask >>= 1) {
		if (!(mask & 1))
			continue;
		v = data[i] | data[i + 1] << 8;
		if (v <= 1023)
			t150_put16(data + i, 1023 - v);
	}
}

/* Envelope packet, sent first */
static inline void t150_encode_first(u8 *p, const struct ff_effect *e)
{
	const struct ff_envelope *env = NULL;

	memset(p, 0, T150_FIRST_LEN);

	switch (e->type) {
	case FF_CONSTANT:
		env = &e->u.constant.envelope;
		p[0] = 0x02;
		break;
	case FF_PERIODIC:
		env = &e->u.periodic.envelope;
		p[0] = 0x02;
		break;
	default:
		p[0] = 0x05;
		break;
	}

	p[1] = e->id * 0x1c + 0x1c;
	if (env) {
		t150_put16(p + 3, env->attack_length);
		p[5] = env->attack_level / 0x1fff;	/* scale unverified */
		t150_put16(p + 6, env->fade_length);
		p[8] = env->fade_level / 0x1fff;	/* scale unverified */
	}
	p[9] = 0x46;
	p[10] = 0x54;
}

/* Effect parameters, zero padded to one length for all types */
static inline void t150_encode_update(u8 *p, const struct ff_effect *e)
{
	const struct ff_condition_effect *c = &e->u.condition[0];
	int level, sat_div;

	memset(p, 0, T150_UPDATE_LEN);
	p[1] = e->id * 0x1c + 0x0e;

	switch (e->type) {
	case FF_CONSTANT:
		/* direction is a full turn in 0x10000 steps */
		level = e->u.constant.level *
			fixp_sin16((u32)e->direction * 360 / 0x10000);
		level >>= 15;
		p[0] = 0x03;
		p[3] = (s8)(level / 0x1ff);
		break;
	case FF_PERIODIC:
		p[0] = 0x04;
		p[3] = (u16)e->u.periodic.magnitude >> 8;
		p[4] = (u16)e->u.periodic.offset >> 8;
		p[5] = e->u.periodic.phase >> 8;
		t150_put16(p + 6, e->u.periodic.period);
		break;
	default:	/* FF_SPRING, FF_DAMPER */
		sat_div = e->type == FF_SPRING ? 0x030c : 0x028f;
		p[0] = 0x05;
		p[3] = (s8)(c->right_coeff / 0x147);
		p[4] = (s8)(c->left_coeff / 0x147);
		t150_put16(p + 5, t150_clamp(c->center / 65, -500, 500));
		t150_put16(p + 7, t150_clamp(c->deadband / 65, 0, 1000));
		p[9] = c->right_saturation / sat_div;
		p[10] = c->left_saturation / sat_div;
		break;
	}
}

/* Commit packet: effect type, duration and delay */
static inline void t150_encode_commit(u8 *p, const struct ff_effect *e)
{
	u16 code = 0x4000;			/* constant */

	if (e->type == FF_SPRING)
		code = 0x4040;
	else if (e->type == FF_DAMPER)
		code = 0x4041;
	else if (e->type == FF_PERIODIC)
		code = e->u.periodic.waveform == FF_SAW_UP ? 0x4023 :
		       e->u.periodic.waveform == FF_SAW_DOWN ? 0x4024 : 0x4022;

	memset(p, 0, T150_COMMIT_LEN);
	p[0] = 0x01;
	p[1] = e->id;
	t150_put16(p + 2, code);
	t150_put16(p + 4, e->replay.length ? e->replay.length : 0xffff);
	p[9] = e->id * 0x1c + 0x0e;
	p[11] = e->id * 0x1c + 0x1c;
	t150_put16(p + 13, e->replay.delay);	/* 16 bit: unverified */
}

#endif
