/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The NB-IoT downlink's inner loops on the ESP32-S3's vector unit (contracts: nb_dl.h; in C: host/nb_ref.c, the same words).
 * nb_sum: 17 instructions for 8 values; the table is loaded two vectors ahead of its use. nb_line: 30 for 16 words.
 * Clobber q0 to q7, QACC, SAR. */
	.section .text.nb_pie, "ax"
	.align 4
	.global nb_sum
	.type nb_sum, @function
nb_sum:
	entry	a1, 32
	l32i	a3, a2, 0		/* to */
	l32i	a4, a2, 4		/* f */
	l32i	a5, a2, 8		/* table */
	l32i	a6, a2, 12		/* blocks */
	l32i	a7, a2, 16		/* half */
	movi	a8, 15
	ee.vld.128.ip	q5, a4, 16	/* f[0..7] */
	ee.vld.128.ip	q6, a4, 16	/* f[8..11] */
	ee.vld.128.ip	q7, a7, 0
	ee.vld.128.ip	q0, a5, 16
	ee.vld.128.ip	q1, a5, 16
	loopnez	a6, .Lsum_end
	ee.zero.qacc
	ee.vsmulas.s16.qacc.ld.incp	q2, a5, q0, q5, 0
	ee.vsmulas.s16.qacc.ld.incp	q0, a5, q1, q5, 1
	ee.vsmulas.s16.qacc.ld.incp	q1, a5, q2, q5, 2
	ee.vsmulas.s16.qacc.ld.incp	q2, a5, q0, q5, 3
	ee.vsmulas.s16.qacc.ld.incp	q0, a5, q1, q5, 4
	ee.vsmulas.s16.qacc.ld.incp	q1, a5, q2, q5, 5
	ee.vsmulas.s16.qacc.ld.incp	q2, a5, q0, q5, 6
	ee.vsmulas.s16.qacc.ld.incp	q0, a5, q1, q5, 7
	ee.vsmulas.s16.qacc.ld.incp	q1, a5, q2, q6, 0
	ee.vsmulas.s16.qacc.ld.incp	q2, a5, q0, q6, 1
	ee.vsmulas.s16.qacc.ld.incp	q0, a5, q1, q6, 2
	ee.vsmulas.s16.qacc.ld.incp	q1, a5, q2, q6, 3
	ee.srcmb.s16.qacc	q3, a8, 0
	ee.vadds.s16	q3, q3, q7
	ee.vst.128.ip	q3, a3, 16
.Lsum_end:
	retw.n
	.size nb_sum, . - nb_sum

/* I and Q are DAC steps in 1/64. A word: Q as 10 bits without a sign in the upper half, I in the lower one, all shifted down by 6. */
	.align 4
	.global nb_line
	.type nb_line, @function
nb_line:
	entry	a1, 32
	l32i	a3, a2, 0		/* i */
	l32i	a4, a2, 4		/* q */
	l32i	a5, a2, 8		/* to */
	l32i	a6, a2, 12		/* steps */
	l32i	a7, a2, 16		/* ramp */
	addi	a8, a7, 32
	ee.vld.128.ip	q6, a8, 0	/* ones */
	ssai	6
	ee.vldbc.16.ip	q0, a3, 2
	ee.vldbc.16.ip	q1, a4, 2
	loopnez	a6, .Lline_end
	ee.vldbc.16.ip	q2, a3, 2
	ee.vldbc.16.ip	q3, a4, 2
	ee.vld.128.ip	q7, a7, 16
	ee.vsubs.s16	q2, q2, q0
	ee.vsubs.s16	q3, q3, q1
	ee.vmul.s16	q4, q2, q7
	ee.vmul.s16	q5, q3, q7
	ee.vadds.s16	q4, q4, q0
	ee.vadds.s16	q5, q5, q1
	ee.vmul.u16	q5, q5, q6
	ee.vzip.16	q4, q5
	ee.vsr.32	q4, q4
	ee.vsr.32	q5, q5
	ee.vst.128.ip	q4, a5, 16
	ee.vst.128.ip	q5, a5, 16
	ee.vld.128.ip	q7, a7, -16
	ee.vmul.s16	q4, q2, q7
	ee.vmul.s16	q5, q3, q7
	ee.vadds.s16	q4, q4, q0
	ee.vadds.s16	q5, q5, q1
	ee.vmul.u16	q5, q5, q6
	ee.vzip.16	q4, q5
	ee.vsr.32	q4, q4
	ee.vsr.32	q5, q5
	ee.vst.128.ip	q4, a5, 16
	ee.vst.128.ip	q5, a5, 16
	ee.vadds.s16	q0, q0, q2
	ee.vadds.s16	q1, q1, q3
.Lline_end:
	retw.n
	.size nb_line, . - nb_line
