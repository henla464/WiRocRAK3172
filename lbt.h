/*
 * lbt.h
 *
 *  Listen before talk, as an instantaneous RSSI check (a CAD would block
 *  inside psend() and blow the host's reply window).
 *
 *  The threshold is measured, not configured per site: at boot the noise floor
 *  is estimated from LBT_NOISE_SAMPLES trimmed RSSI samples and the threshold
 *  starts at noise + LBT_DELTA_START_DB.  A slow controller then moves it
 *  inside [noise + delta_min, LBT_THRESHOLD_MAX_DBM], once per
 *  LBT_ADAPT_WINDOW decisions, from the busy rate and the retransmission rate
 *  (lbt_adapt_threshold()).  ATC+LBT=<dBm> pins the threshold; ATC+LBT=0 and
 *  every ATC+P2P / ATC+P2PM return to adaptive.
 *
 *  The noise floor itself keeps refreshing after boot too, from the same
 *  clear-channel RSSI reads lbt_channel_busy() already takes (see
 *  s_noise_samples in lbt.cpp), so a site that gets quieter or noisier while
 *  the device stays powered is not stuck with its boot-time reading for the
 *  rest of the session.
 */

#ifndef INC_LBT_H_
#define INC_LBT_H_

#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>             /* qsort(), for lbt_trimmed_mean() */

/* --- Tuning ------------------------------------------------------------- *
 * Distinct per deployment, so they are macros rather than persisted config. */
#define LBT_NOISE_SAMPLES        32     /* samples per noise-floor estimate,
                                          * boot and the running refresh alike */
#define LBT_NOISE_TRIM_PCT       25     /* discard the loudest N% of samples  */
/* Spread over ~2 s (not a tight burst) so a single frame's airtime -- which
 * at this datarate can run past 100 ms -- cannot read as "quiet" in every
 * sample taken during it: a tight 5 ms spacing could fit all 32 samples
 * inside one such frame, leaving nothing for the trim step to discard as a
 * minority outlier. */
#define LBT_NOISE_SAMPLE_MS      (2000 / LBT_NOISE_SAMPLES)   /* boot samples only */
#define LBT_NOISE_SETTLE_MS     200     /* RX settle time before boot sampling */

#define LBT_CHECK_SAMPLES         3     /* RSSI reads averaged per decision   */
#define LBT_DELTA_START_DB        8     /* initial margin over the noise      */
#define LBT_DELTA_MIN_DEFAULT_DB  3     /* closest approach to the noise floor;
                                         * runtime-settable, ATC+LBT=<dBm>:<dB> */
#define LBT_DELTA_MAX_DB         40     /* accepted range of that setting     */
#define LBT_THRESHOLD_MAX_DBM  (-70)    /* ... nor higher than this           */

#define LBT_ADAPT_WINDOW         32     /* decisions between adjustment steps */
#define LBT_ADAPT_STEP_DB         1
#define LBT_BUSY_HIGH_PCT        50     /* deferred this often -> raise       */
/* Retried this often -> stop raising, and lower when the link itself is
 * fine.  Note this counts retry *events* per frame sent, not frames that
 * failed: mesh_pending_tick() calls lbt_note_retx() both when it resends and
 * again when it gives up, so a hop that recovers on its retry contributes 1
 * and one that fails outright contributes 2 (at MESH_LINK_RETRIES = 1).  15
 * here therefore corresponds to roughly 7.5-15 % of sent frames having
 * trouble, depending on how many recover -- deliberately a low bar, since a
 * failed hop costs a whole ACK-timeout round trip while a deferral only
 * costs a short wait. */
#define LBT_REXMIT_HIGH_PCT      15
/* retx_pct is retries per frame actually sent, not per decision: a deferred
 * decision never produces a retry, so counting it would dilute retx_pct
 * exactly when busy_pct is high -- the one case the raise rule most needs
 * retx_pct to still mean something.  Below this many sent frames the ratio
 * is too noisy to trust (one stray retry would swing it wildly), so the
 * window holds open past LBT_ADAPT_WINDOW decisions until enough have
 * actually gone out. */
#define LBT_RETX_MIN_SENT         8
#define LBT_LINK_RSSI_MIN_DBM (-105)    /* receive link-quality gate           */
#define LBT_LINK_SNR_MIN_DB      (-6)
#define LBT_NOISE_FALLBACK_DBM (-100)    /* used only if a measurement yields
                                          * no usable sample at all            */

static inline int lbt_cmp_i16(const void *a, const void *b)
{
    return (*(const int16_t *)a > *(const int16_t *)b) -
           (*(const int16_t *)a < *(const int16_t *)b);
}

/* Trimmed mean of the quietest (100 - LBT_NOISE_TRIM_PCT)% of `used` samples
 * (sorted in place). Dropping the loudest samples rejects a transient
 * interferer or an actual packet that slipped into the population; `used`
 * being 0 (nothing usable) falls back to a fixed estimate rather than
 * dividing by zero. Pure, so it can be tested on the host; shared by the
 * one-shot boot measurement and the running refresh in lbt.cpp. */
static inline int16_t lbt_trimmed_mean(int16_t *samples, uint8_t used)
{
    uint8_t keep;
    int32_t sum = 0;

    if (used == 0) {
        return LBT_NOISE_FALLBACK_DBM;
    }
    qsort(samples, used, sizeof(samples[0]), lbt_cmp_i16);
    keep = (uint8_t)(used - (uint16_t)used * LBT_NOISE_TRIM_PCT / 100);
    if (keep == 0) {
        keep = 1;
    }
    for (uint8_t i = 0; i < keep; i++) {
        sum += samples[i];
    }
    return (int16_t)(sum / keep);
}

/* One adaptation step.  Pure, so the controller can be tested on the host.
 * `busy_pct` / `retx_pct` are percentages over the window, `link_good` is the
 * receive link-quality gate.  Returns the next threshold, always clamped. */
static inline int16_t lbt_adapt_threshold(int16_t threshold, int16_t noise_floor,
                                          int16_t delta_min_db,
                                          int busy_pct, int retx_pct, bool link_good)
{
    int16_t lo = (int16_t)(noise_floor + delta_min_db);
    int16_t hi = LBT_THRESHOLD_MAX_DBM;

    if (hi < lo) {
        hi = lo;            /* site louder than the cap: keep the margin */
    }
    if (retx_pct >= LBT_REXMIT_HIGH_PCT && !link_good) {
        /* Retries with a weak receive link point at link margin, not at LBT:
         * moving the threshold either way makes it worse, so freeze. */
    } else if (busy_pct >= LBT_BUSY_HIGH_PCT && retx_pct < LBT_REXMIT_HIGH_PCT) {
        threshold = (int16_t)(threshold + LBT_ADAPT_STEP_DB);   /* fewer deferrals */
    } else if (busy_pct < LBT_BUSY_HIGH_PCT && retx_pct >= LBT_REXMIT_HIGH_PCT) {
        threshold = (int16_t)(threshold - LBT_ADAPT_STEP_DB);   /* defer more */
    }
    if (threshold < lo) {
        threshold = lo;
    }
    if (threshold > hi) {
        threshold = hi;
    }
    return threshold;
}

/* Load the pin, estimate the noise floor, set the starting threshold.
 * The radio must already be in receive mode.  Call once at boot. */
void    lbt_init(void);

/* Pin the threshold in dBm (negative); 0 returns to adaptive.  Persists. */
void    lbt_set_rssi_limit(int16_t limit_dbm);
int16_t lbt_get_rssi_limit(void);       /* the pin; 0 = adaptive  */

int16_t lbt_get_threshold(void);        /* effective threshold, dBm */
int16_t lbt_get_noise_floor(void);      /* current estimate, dBm    */

/* Closest the threshold may come to the noise floor, in dB (default 3). */
void    lbt_set_delta_min(int16_t delta_min_db);   /* persists */
int16_t lbt_get_delta_min(void);

/* True when the sampled RSSI reads above the threshold. */
bool    lbt_channel_busy(void);

/* Current instantaneous RSSI (dBm), for calibrating / diagnostics. */
int8_t  lbt_get_rssi(void);

/* Adaptation input: one call per MAC retransmission / ACK timeout.
 * `have_quality`/`rssi`/`snr` are the smoothed link quality of the specific
 * neighbour that hop was addressed to (mesh.cpp's per-neighbour table),
 * not of whatever frame the radio last happened to overhear -- a timeout is
 * evidence against that one link, so that is the link the quality gate
 * (link_good in lbt_adapt_threshold()) must judge. `have_quality` false means
 * no tracked neighbour was found (e.g. it aged out): the gate then reads as
 * "unknown", the same as "not good". */
void    lbt_note_retx(bool have_quality, int16_t rssi, int8_t snr);

#endif /* INC_LBT_H_ */
