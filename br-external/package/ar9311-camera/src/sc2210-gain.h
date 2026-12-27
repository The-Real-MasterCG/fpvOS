/* SPDX-License-Identifier: GPL-2.0-only */
/* SC2210 gain register encoding. Indices follow the A1 camera's 365
 * analogue and 160 digital gain steps, recovered from libsns_sc2210.so:
 * the sensor library's own encoder branches (its fn 0x7eec) and the Q10
 * ladders behind its quantisers (fn 0x7c04 analogue, 0x7d78 digital).
 * Analogue index 0 is 1x and 364 is approximately 54.07x; digital index 0
 * is 1x and 159 is 31.5x. These are sensor controls, not ISP gain.
 */
#ifndef SC2210_GAIN_H
#define SC2210_GAIN_H

static inline void sc2210_analogue_gain(unsigned int index,
					unsigned char *coarse, unsigned char *fine)
{
	static const unsigned char starts[] = { 0, 64, 109, 173, 237, 301 };
	static const unsigned char codes[] = { 0x03, 0x07, 0x23, 0x27, 0x2f, 0x3f };
	unsigned int band = 0;

	while (band < 5 && index >= starts[band + 1])
		band++;
	*coarse = codes[band];
	*fine = 0x40 + index - starts[band];
}

static inline void sc2210_digital_gain(unsigned int index,
				       unsigned char *coarse, unsigned char *fine)
{
	*coarse = (1U << (index / 32)) - 1;
	*fine = 0x80 + (index % 32) * 4;
}

#endif