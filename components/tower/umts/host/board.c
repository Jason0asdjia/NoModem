/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* See board.h.   <app> <the cable: a file that all boards share> <sends: 0 down, 1 up, 2 nothing, 3 both> [<ms>:<a line typed then>] ...
 * Environment: PPM: this board's crystal is so much fast (it moves its clock and its carrier); DRIFT: so many ppm more each second; NOISE: the receiver's, rms of an axis in ADC steps (8);
 * XTAL: the crystal value stored on the board, ppb (0); WARM: a setting of the fast retune fits the chip for so many seconds, then it is searched anew;
 * GAIN: of the cable (0.25); FADE=<ms>:<ms>: nothing comes over it from .. to; RUN_S: the end, seconds (60).
 *
 * Tasks are coroutines on one clock of CPU cycles: a task runs until it waits, and what it computes takes no time. The driver's calls wait for the time
 * their samples take. A board reads the cable only up to where the sender of that wave has fixed it: the processes wait for each other in shared memory. */
#include "board.h"

#include <fcntl.h>
#include <sched.h>
#include <stdarg.h>
#include <sys/mman.h>
#include <ucontext.h>
#include <unistd.h>

enum { RING = 1 << 22, TAPS = 16, PHASES = 64 };        /* 0.1 s; the receiver's low-pass */
static volatile struct cable { uint64_t until[2] /* the waves are fixed up to here */, at[3] /* the boards' time */; uint32_t w[2][RING]; uint32_t in; char wire[1 << 16]; struct crystal { double ppm, drift, corr; } by[2] /* the senders' */; } *cable;
static struct crystal mine;             /* ppm: at the start; drift: more each second; corr: what the driver takes off the carrier */
static int sends, who, boards = 2;
static uint64_t now;                    /* cycles */
static double noise = 8, gain = 0.25, fade[2];

/* The cable */
static double fast(struct crystal c, double cycle) { return (c.ppm + c.drift * cycle / 240e6) * 1e-6; }
static double ahead(struct crystal c, double cycle) { return (c.ppm + c.drift * cycle / 480e6) * 1e-6 * cycle; }	/* so many cycles too many until then */
static double line_at(uint64_t cycle) { return ((double)cycle - ahead(mine, (double)cycle)) / 6.0; }
static uint64_t line_time(uint64_t cycle) { return (uint64_t)line_at(cycle); }
static void room(uint64_t to) { for (int i = 0; i < boards; i++) while (i != who && cable->at[i] + RING / 2 < to) sched_yield(); }       /* never so far ahead that a reader's samples are written over */
void wave_to(int wave, uint64_t to)
{
	uint64_t s = cable->until[wave];
	room(to);
	for (; s < to; s++) cable->w[wave][s % RING] = 0;
	__sync_synchronize();
	cable->until[wave] = s;
}
/* What this board sends is fixed up to here: nothing, where nothing is yet. */
static void quiet(uint64_t to) { for (int i = 0; i < 2; i++) if ((sends == i || sends == 3) && cable->until[i] < to) wave_to(i, to); }
void wave_put(int wave, uint64_t at, const uint32_t *words, uint32_t n)
{
	wave_to(wave, at);
	room(at + n);
	for (uint32_t i = 0; i < n; i++) cable->w[wave][(at + i) % RING] = words[i] & 0xfffff;
	__sync_synchronize();
	cable->until[wave] = at + n;
}

/* Tasks */
static struct task { ucontext_t c; uint64_t wake; int priority; bool over; } tasks[6], *me;
static ucontext_t back;
static int count;
static void until(uint64_t cycle) { me->wake = cycle; swapcontext(&me->c, &back); }
uint64_t wave_begins(int wave)
{
	for (uint64_t s = 0;; until(now + 24000)) for (; s < cable->until[wave]; s++) if (cable->w[wave][s % RING]) return s;
}
uint32_t sdr_cycles32(void) { return (uint32_t)now; }
uint64_t sdr_cycles64(void) { return now; }
int64_t esp_timer_get_time(void) { return (int64_t)(now / 240); }
void sdr_sleep_us(uint32_t us) { until(now + 240ULL * us); }
void vTaskDelay(uint32_t ticks) { until((now / 240000 + (ticks ? ticks : 1)) * 240000); }
void vTaskDelete(TaskHandle_t t) { (void)t; me->over = true; until(now); }
int xTaskCreatePinnedToCore(void (*task)(void *), const char *name, unsigned stack, void *arg, int priority, TaskHandle_t *handle, int core)
{
	struct task *const t = &tasks[count++];
	(void)name, (void)stack, (void)handle;
	getcontext(&t->c);
	t->c.uc_stack.ss_sp = malloc(1 << 20), t->c.uc_stack.ss_size = 1 << 20, t->c.uc_link = &back;
	t->priority = priority + 100 * core, t->wake = now;
	makecontext(&t->c, (void (*)(void))task, 1, arg);
	return pdPASS;
}
struct queue { unsigned length, size, in, out; uint8_t *at; };
QueueHandle_t xQueueCreate(unsigned length, unsigned size) { struct queue *q = calloc(1, sizeof(*q)); q->length = length, q->size = size, q->at = malloc((size_t)length * size); return q; }
unsigned uxQueueMessagesWaiting(QueueHandle_t q) { return q->in - q->out; }
unsigned uxQueueSpacesAvailable(QueueHandle_t q) { return q->length - (q->in - q->out); }
int xQueueSend(QueueHandle_t q, const void *item, int wait) { (void)wait; if (!uxQueueSpacesAvailable(q)) return 0; memcpy(q->at + q->in++ % q->length * q->size, item, q->size); return pdTRUE; }
int xQueueReceive(QueueHandle_t q, void *item, int wait) { const uint64_t end = wait < 0 ? UINT64_MAX : now + 240000ULL * (unsigned)wait; while (q->in == q->out) { if (now >= end) return 0; until(now + 24000); } memcpy(item, q->at + q->out++ % q->length * q->size, q->size); return pdTRUE; }

/* The console */
static struct { int64_t at; const char *text; } typed[8];
static int lines, next_line;
static const char *type;
int sdr_console_getc(void)
{
	static uint32_t out;
	if (boards == 3 && who == 0 && out != cable->in) return cable->wire[out++ % sizeof(cable->wire)];
	if (type && *type) return *type++;
	if (type) return type = NULL, '\n';
	if (next_line < lines && sdr_uptime_ms() >= typed[next_line].at) type = typed[next_line++].text;
	return -1;
}
/* Of three boards the third is the cell's ear: its lines go to the first one's console, as umts_two.py passes them on. */
int sdr_console_write(const char *s, size_t n)
{
	for (size_t i = 0; boards == 3 && who == 2 && strchr("ruvd", s[0]) && s[1] == ' ' && i < n; i++) cable->wire[cable->in % sizeof(cable->wire)] = s[i], cable->in++;
	printf("%.3f ", (double)now / 240e6);
	return (int)fwrite(s, 1, n, stdout);
}
int sdr_console_printf(const char *fmt, ...)
{
	char s[1000];
	va_list a;
	va_start(a, fmt);
	const int n = vsnprintf(s, sizeof(s), fmt, a);
	va_end(a);
	return sdr_console_write(s, (size_t)n);
}

/* The chip */
static void (*steer)(int32_t ppb);
void board_xtal_watch(int32_t ppb, void (*set)(int32_t ppb)) { (void)ppb, steer = set; }
double board_first, board_off;	/* when the first bank was sent: line time; the last stream beside its raster */
static double wander;	/* the banks beside the true time since the first one, at most: us */
static void end(void)
{
	if (steer) printf("board: the banks at most %.1f us beside the true time\n", wander);
	cable->at[who] = 1ULL << 62;
	for (int i = 0; i < 2; i++) if (sends == i || sends == 3) { for (int k = 0; k < RING; k++) cable->w[i][k] = 0; cable->until[i] = 1ULL << 62; }
	fflush(stdout), exit(0);
}
void esp_restart(void) { end(); }
void esp_fill_random(void *to, size_t n) { for (uint8_t *p = to; n--;) *p++ = (uint8_t)(rand() >> 7); }
int board_value_load(const char *key, int32_t *v) { (void)key; *v = 6; return 0; }
int board_value_store(const char *key, int32_t v) { (void)key, (void)v; return 0; }
int board_xtal_load(int32_t *ppb) { const char *e = getenv("XTAL"); return *ppb = e ? atoi(e) : 0, 0; }

/* The driver */
static uint32_t bank[3][16384] __attribute__((aligned(16))), capture[ESP_SDR_RX_SPAN_MAX], tuned = 2140;
static int32_t corr;
static int locked;
static double warm;	/* cycles; 0: never */
static struct { uint32_t mhz; uint64_t at; } known[4];
static int32_t behind(void) { return (int32_t)(1e9 * fast(mine, (double)now)) - corr; }
/* A turn: 0.4 ms, 1.2 more when the driver has to search the setting (a new one, or it no longer fits). The correction follows the crystal. */
static int tune(uint32_t mhz)
{
	int k = 0;
	tuned = mhz;
	if (steer && abs(behind()) >= 100) steer(corr + (behind() > 200 ? 200 : behind() < -200 ? -200 : behind()));
	while (k < 3 && known[k].at && known[k].mhz != mhz) k++;
	const bool search = locked && warm > 0 && (!known[k].at || (double)(now - known[k].at) > warm);
	until(now + (search ? 388000 : 100000));
	if (search) known[k].mhz = mhz, known[k].at = now;
	return 0;
}
void esp_sdr_fastlock_reset(void) { memset(known, 0, sizeof(known)), locked = 0; }
uint32_t esp_sdr_tx_stream_extra;
int esp_sdr_init(void) { return 0; }
int esp_sdr_set_freq(uint32_t mhz) { return warm > 0 ? tune(mhz) : (tuned = mhz, 0); }
uint32_t esp_sdr_get_freq(void) { return tuned; }
int esp_sdr_set_freq_corr_ppb(int32_t ppb) { return mine.corr = 1e-3 * (corr = ppb), 0; }
int32_t esp_sdr_get_freq_corr_ppb(void) { return corr; }
void esp_sdr_follow_ppb(int32_t ppb) { (void)esp_sdr_set_freq_corr_ppb(ppb); }
int32_t esp_sdr_get_lo_residual_hz(void) { return 0; }
int32_t esp_sdr_lo_residual_at_hz(uint32_t mhz) { (void)mhz; return 0; }
int esp_sdr_tx_power(int index) { return 4 * index - 48; }
void esp_sdr_fastlock_enable(int on) { locked = on; }
int esp_sdr_fastlock_is_on(void) { return locked; }
int esp_sdr_rx_set_gain(int index) { (void)index; return 0; }
int esp_sdr_rx_set_lpf(int code) { (void)code; return 0; }
int esp_sdr_rx_stream_sleep(uint32_t lead_us) { (void)lead_us; return 0; }
int esp_sdr_tx_set_gain(int index) { (void)index; return 0; }
int esp_sdr_tx_set_lpf(int a, int b) { (void)a, (void)b; return 0; }
uint32_t *esp_sdr_rx_ring_bank(unsigned int k) { return bank[k]; }
uint32_t *esp_sdr_tx_loop_buf(int b, size_t *words) { return *words = 16384, bank[b]; }
void esp_sdr_tx_cpu_own(void) { }

/* What reaches this receiver beside the cable's wave (big.c). */
__attribute__((weak)) void board_extra(double t, double step, uint32_t n, float (*xy)[2]) { (void)t, (void)step, memset(xy, 0, n * sizeof(*xy)); }

/* n words from cycle t0 on, 15 cycles each: the cable through a low-pass, turned by the carriers' difference, noise, a steady part, 10 bits. */
static void receive(uint64_t t0, uint32_t n, uint32_t *out)
{
	static float tap[PHASES][TAPS], gauss[1 << 14];
	static uint32_t at;
	const int wave = tuned < 2000 ? WAVE_UP : WAVE_DOWN;
	const struct crystal by = cable->by[wave];
	const double at0 = (double)t0, tau = 2 * M_PI * tuned * 1e6;	/* the sender's carrier against ours */
	const double turn = tau * (fast(by, at0) - by.corr * 1e-6 - fast(mine, at0) + mine.corr * 1e-6) / 16e6, step = 2.5 * (1.0 - fast(mine, at0));
	double t = line_at(t0), angle = fmod(tau * ((ahead(by, at0) - ahead(mine, at0) - (by.corr - mine.corr) * 1e-6 * at0) / 240e6), 2 * M_PI);
	if (tap[0][TAPS / 2] == 0) {
		for (int p = 0; p < PHASES; p++) for (int k = 0; k < TAPS; k++) {
			const double x = k - TAPS / 2 + 1 - (double)p / PHASES, y = 2 * M_PI * 5.0 / 40.0 * x;
			tap[p][k] = (float)(gain * 0.25 * (fabs(y) < 1e-9 ? 1 : sin(y) / y) * (0.5 + 0.5 * cos(2 * M_PI * x / TAPS)));
		}
		for (int i = 0; i < 1 << 14; i++) gauss[i] = (float)(noise * sqrt(-2 * log((rand() + 1.0) / (RAND_MAX + 2.0))) * cos(2 * M_PI * rand() / RAND_MAX));
	}
	quiet(line_time(now) + TAPS);		/* or two boards that listen up to the same moment wait for each other */
	while (cable->until[wave] < (uint64_t)(t + step * n) + TAPS) sched_yield();
	static float extra[ESP_SDR_RX_SPAN_MAX][2];
	if (wave == WAVE_UP) board_extra(t, step, n, extra);
	else memset(extra, 0, n * sizeof(*extra));
	const float there = (double)t0 / 240e3 < fade[0] || (double)t0 / 240e3 > fade[1];
	for (uint32_t i = 0; i < n; i++, t += step, angle += turn) {
		const uint64_t whole = (uint64_t)t;
		const float *const h = tap[(int)((t - (double)whole) * PHASES)], c = cosf((float)fmod(angle, 2 * M_PI)), s = sinf((float)fmod(angle, 2 * M_PI));
		float x = 0, y = 0;
		for (int k = 0; k < TAPS; k++) {
			const uint32_t w = cable->w[wave][(whole + (uint64_t)k - TAPS / 2 + 1) % RING];
			x += h[k] * (float)((int32_t)(w << 22) >> 22), y += h[k] * (float)((int32_t)(w << 12) >> 22);
		}
		x = there * (x + (float)gain * extra[i][0]), y = there * (y + (float)gain * extra[i][1]), at = at * 1664525U + 1013904223U;
		const float vi = x * c - y * s + gauss[at >> 18] + 2.0f, vq = x * s + y * c + gauss[at >> 4 & 16383] - 1.0f;
		const int32_t a = vi > 511 ? 511 : vi < -512 ? -512 : (int32_t)lrintf(vi), b = vq > 511 ? 511 : vq < -512 ? -512 : (int32_t)lrintf(vq);
		out[i] = ((uint32_t)a & 0x3ff) << 10 | ((uint32_t)b & 0x3ff);
	}
}

int esp_sdr_rx_capture_at(enum esp_sdr_rate rate, size_t n, struct esp_sdr_rx_burst *burst, uint64_t at, uint32_t wait, uint64_t *t0)
{
	const uint64_t from = at ? at : now;
	(void)rate, (void)wait;
	until(from + 15ULL * n);
	receive(from, (uint32_t)n, capture);
	*burst = (struct esp_sdr_rx_burst){capture, n};
	if (t0) *t0 = from;
	return 0;
}
/* In one piece: the engine is at at[k] when fn hears of it, and what it does takes no time. */
int esp_sdr_rx_capture_ring_at(enum esp_sdr_rate rate, enum esp_sdr_rate then, const uint32_t *at, unsigned int changes, uint32_t slack, uint64_t at_cycle, uint32_t max_wait_us, esp_sdr_rx_ring_fn_t fn,
			       void *user, struct esp_sdr_rx_ring *ring)
{
	(void)rate, (void)then, (void)slack;
	if (at_cycle < now || at_cycle - now > 240ULL * max_wait_us) return -EINVAL;
	*ring = (struct esp_sdr_rx_ring){.bank = {bank[0], bank[1]}, .t0 = at_cycle};
	for (unsigned k = 0; k < changes; k++) {
		until(at_cycle + 15ULL * at[k]);
		receive(at_cycle, at[k], bank[k % 2]);
		if (fn(user, k, (uint32_t)now + 120000)) break;
	}
	return 0;
}
int esp_sdr_rx_capture_span_at(enum esp_sdr_rate rate, size_t n, uint64_t at, uint32_t wait, esp_sdr_rx_span_fn_t fn, void *user, struct esp_sdr_rx_span *span)
{
	struct esp_sdr_rx_burst b;
	(void)fn, (void)user;
	*span = (struct esp_sdr_rx_span){.seg = {{capture, (uint32_t)n}}, .segs = 1, .count = (uint32_t)n};
	return esp_sdr_rx_capture_at(rate, n, &b, at, wait, &span->t0);
}
void esp_sdr_rx_span_copy(const struct esp_sdr_rx_span *span, size_t from, size_t n, uint32_t *out) { (void)span; memcpy(out, capture + from, n * 4); }
uint32_t esp_sdr_rx_stream_run = ESP_SDR_RX_STREAM_RUN;
int esp_sdr_rx_stream(enum esp_sdr_rate rate, uint64_t *t0, esp_sdr_rx_stream_fn_t fn, void *user)
{
	(void)rate;
	*t0 = now;
	for (uint32_t c = 0;; c++) {
		const uint32_t run = esp_sdr_rx_stream_run;
		const uint64_t from = *t0 + 15ULL * c * run;
		until(from + 15U * run);
		receive(from, run, bank[c % 2]);
		if (fn(user, bank[c % 2], run, bank[c % 2], 0, (uint32_t)now + 120000)) return 0;
	}
}

void (*esp_sdr_tx_settle_work)(void);
int esp_sdr_tx_loop_begin_on(enum esp_sdr_rate rate, uint32_t mhz) { (void)rate; if (esp_sdr_tx_settle_work && mhz > 2000) esp_sdr_tx_settle_work(); return tune(mhz); }
void esp_sdr_tx_loop_end(void) { }
int esp_sdr_tx_loop_end_on(uint32_t mhz) { return esp_sdr_tx_loop_begin_on(ESP_SDR_RATE_40MSPS, mhz); }
/* LATE=n: one bank in so many is armed too late; LATE=0: one each 0.4 s, at each of the 200 places of 8 frames in turn. */
static bool late_now(uint64_t t)
{
	static uint64_t first;
	static unsigned place, next = 2500;
	const char *const e = getenv("LATE");
	if (!first) first = t;
	const unsigned k = (unsigned)((t - first + 48000) / 96000);		/* (the crystal's trim moves it by less than a bank in the test's time) */
	if (!e || k < 2500) return false;
	if (atoi(e)) return rand() % atoi(e) == 0;
	if (k > next + 800) place++, next = k;			/* never sent there: a silence */
	if (k < next || k % 200 != place % 200) return false;
	return place++, next = k + 800, true;
}

int esp_sdr_tx_fire_stream(const size_t counts[3], uint32_t target, esp_sdr_tx_slot_fn_t fn, void *user, struct esp_sdr_tx_stream_stats *st)
{
	const int wave = tuned < 2000 ? WAVE_UP : WAVE_DOWN;
	cable->by[wave] = mine;
	uint64_t t = now + (int32_t)(target - (uint32_t)now);
	enum esp_sdr_tx_slot next = ESP_SDR_TX_SLOT_PLAY;
	*st = (struct esp_sdr_tx_stream_stats){0}, esp_sdr_tx_stream_extra = 0;
	if (late_now(t) && rand() & 1) return -ETIME;		/* the whole stream too late: nothing is sent */
	if ((int32_t)(target - (uint32_t)now) <= 0) return -ETIME;
	if (!board_first) board_first = line_at(t);
	board_off = remainder(line_at(t) - board_first, 8000), wander = fmax(wander, fabs(board_off) / 40);	/* streams begin at 0.4 or 1 ms */
	for (uint32_t k = 0;; k++) {
		until(t);
		if (next == ESP_SDR_TX_SLOT_STOP) return 0;
		if (next == ESP_SDR_TX_SLOT_PLAY && late_now(t)) st->late++;		/* silent, and said */
		else if (next == ESP_SDR_TX_SLOT_PLAY) wave_put(wave, line_time(t), bank[k % 3], (uint32_t)counts[k % 3]), st->played++;
		else st->skipped++;
		const uint32_t step = (uint32_t)counts[k % 3] * 6 + ESP_SDR_SEAM_CYCLES;
		next = fn(user, k, (uint32_t)t + step - 7200);
		t += step + esp_sdr_tx_stream_extra;
	}
}

int main(int argc, char **argv)
{
	const char *e;
	if (argc < 3) return 1;
	const int file = open(argv[1], O_RDWR | O_CREAT, 0600);
	if (file < 0 || ftruncate(file, sizeof(*cable)) || (cable = mmap(NULL, sizeof(*cable), PROT_READ | PROT_WRITE, MAP_SHARED, file, 0)) == MAP_FAILED) return perror(argv[1]), 1;
	sends = atoi(argv[2]), who = sends == 1 || sends == 2;
	if ((e = getenv("BOARDS"))) boards = atoi(e), who = sends % 3;
	if ((e = getenv("PPM"))) mine.ppm = atof(e);
	if ((e = getenv("DRIFT"))) mine.drift = atof(e);
	if ((e = getenv("WARM"))) warm = 240e6 * atof(e);
	if ((e = getenv("NOISE"))) noise = atof(e);
	if ((e = getenv("GAIN"))) gain = atof(e);
	if ((e = getenv("FADE"))) (void)sscanf(e, "%lf:%lf", &fade[0], &fade[1]);
	const uint64_t over = ((e = getenv("RUN_S")) ? strtoull(e, NULL, 10) : 60) * 240000000ULL;
	for (int i = 3; i < argc && lines < 8; i++) typed[lines].at = atoi(argv[i]), typed[lines++].text = strchr(argv[i], ':') + 1;
	setvbuf(stdout, NULL, _IOLBF, 0), srand((unsigned)sends + 1);
	now = 12000000;                 /* 50 ms */
	app_main();
	for (;;) {                      /* the task that wakes first; of two the one with the higher priority */
		struct task *t = NULL;
		for (int i = 0; i < count; i++) if (!tasks[i].over && (!t || tasks[i].wake < t->wake || (tasks[i].wake == t->wake && tasks[i].priority > t->priority))) t = &tasks[i];
		if (!t || now > over) end();
		if (t->wake > now) {
			now = t->wake, cable->at[who] = line_time(now);
			quiet(line_time(now));
		}
		me = t;
		swapcontext(&back, &t->c);
	}
}
