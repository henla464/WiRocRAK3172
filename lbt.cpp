#include <Arduino.h>
#include <stdlib.h>             /* qsort() */
#include "radio_driver.h"       /* SUBGRF_GetRssiInst() */
#include "lbt.h"

/* Own record, next to the mesh config at 0x0100.  The flash driver patches
 * whole pages read-modify-write, so both records can share a page. */
#define LBT_FLASH_OFFSET   0x0110
#define LBT_FLASH_MAGIC    0x5A
#define LBT_FLASH_VERSION  0x02

struct __attribute__((packed)) lbt_flash_config_t {
    uint8_t magic;
    uint8_t version;
    int8_t  limit_dbm;
    uint8_t delta_min_db;       /* added in version 2; v1 records keep default */
};

static int8_t  s_pin;           /* dBm; 0 = adaptive */
static int16_t s_delta_min;     /* dB above the noise floor, at minimum */
static int16_t s_noise;         /* noise-floor estimate, dBm (boot, then refreshed) */
static int16_t s_threshold;     /* adaptive threshold, dBm */

static uint16_t s_decisions;    /* LBT decisions in the current window */
static uint16_t s_busy_count;
static uint16_t s_retx_count;

/* Quality of the neighbour involved in the most recent ACK timeout, for the
 * link_good gate -- not the last frame overheard from anyone, see
 * lbt_note_retx(). */
static int16_t s_retx_rssi;
static int8_t  s_retx_snr;
static bool    s_retx_valid;

/* Running noise-floor refresh.  The boot measurement is a one-off: it never
 * learns that a site has gotten quieter or noisier since, and a reconfig
 * (ATC+P2P, ATC+LBT=0) only re-clamps the existing estimate, it does not
 * re-measure it.  Rather than block the radio for a dedicated re-measurement,
 * every lbt_channel_busy() call that finds the channel clear donates its
 * already-computed RSSI sample here for free; a busy reading is excluded
 * because it is signal/interference, not ambient floor, and folding it in
 * would bias the floor upward exactly when busy_pct is already high. Once
 * LBT_NOISE_SAMPLES clear samples have accumulated, lbt_channel_busy()
 * recomputes the floor the same way boot does and re-clamps (not resets)
 * the current threshold into the refreshed bounds, so whatever the adaptive
 * step has already learned survives the refresh. */
static int16_t s_noise_samples[LBT_NOISE_SAMPLES];
static uint8_t s_noise_sample_count;

/* One-shot measurement at boot: the radio has just gone into RX, so there is
 * no backlog of ambient samples yet and a dedicated blocking pass is the only
 * option. Dropping -128 reads rejects "no measurement" from a radio that was
 * not listening. */
static int16_t lbt_estimate_noise_floor(void)
{
    int16_t samples[LBT_NOISE_SAMPLES];
    uint8_t used = 0;

    delay(LBT_NOISE_SETTLE_MS);

    for (uint8_t i = 0; i < LBT_NOISE_SAMPLES; i++) {
        int8_t rssi = SUBGRF_GetRssiInst();
        if (rssi > INT8_MIN) {
            samples[used++] = rssi;
        }
        delay(LBT_NOISE_SAMPLE_MS);
    }
    return lbt_trimmed_mean(samples, used);
}

static void lbt_reset_window(void)
{
    /* No busy, no retx, so the step function only clamps the start value. */
    s_threshold  = lbt_adapt_threshold((int16_t)(s_noise + LBT_DELTA_START_DB),
                                       s_noise, s_delta_min, 0, 0, true);
    s_decisions  = 0;
    s_busy_count = 0;
    s_retx_count = 0;
}

static void lbt_persist(void)
{
    lbt_flash_config_t cfg;

    cfg.magic        = LBT_FLASH_MAGIC;
    cfg.version      = LBT_FLASH_VERSION;
    cfg.limit_dbm    = s_pin;
    cfg.delta_min_db = (uint8_t)s_delta_min;
    api.system.flash.set(LBT_FLASH_OFFSET, (uint8_t *)&cfg, sizeof(cfg));
}

void lbt_init(void)
{
    lbt_flash_config_t cfg;

    s_pin       = 0;
    s_delta_min = LBT_DELTA_MIN_DEFAULT_DB;
    if (api.system.flash.get(LBT_FLASH_OFFSET, (uint8_t *)&cfg, sizeof(cfg)) &&
        cfg.magic == LBT_FLASH_MAGIC && cfg.limit_dbm <= 0) {
        s_pin = cfg.limit_dbm;
        /* A version 1 record holds the pin only; its trailing byte is still
         * whatever the page held, so only version 2 carries a delta. */
        if (cfg.version == 0x02 &&
            cfg.delta_min_db >= 1 && cfg.delta_min_db <= LBT_DELTA_MAX_DB) {
            s_delta_min = cfg.delta_min_db;
        }
    }

    s_noise = lbt_estimate_noise_floor();
    s_retx_valid = false;
    lbt_reset_window();
}

void lbt_set_rssi_limit(int16_t limit_dbm)
{
    if (limit_dbm > 0 || limit_dbm < INT8_MIN) {
        return;                 /* out of range: leave the threshold unchanged */
    }
    if (s_pin == (int8_t)limit_dbm) {
        return;                 /* already there: keep the window and the flash */
    }
    s_pin = (int8_t)limit_dbm;
    if (s_pin == 0) {
        lbt_reset_window();     /* back to the adaptive threshold */
    }
    lbt_persist();
}

void lbt_set_delta_min(int16_t delta_min_db)
{
    if (delta_min_db < 1 || delta_min_db > LBT_DELTA_MAX_DB) {
        return;
    }
    if (s_delta_min == delta_min_db) {
        return;
    }
    s_delta_min = delta_min_db;
    if (s_pin == 0) {
        lbt_reset_window();     /* re-clamp the adaptive threshold */
    }
    lbt_persist();
}

int16_t lbt_get_rssi_limit(void)
{
    return s_pin;
}

int16_t lbt_get_threshold(void)
{
    return s_pin ? s_pin : s_threshold;
}

int16_t lbt_get_noise_floor(void)
{
    return s_noise;
}

int16_t lbt_get_delta_min(void)
{
    return s_delta_min;
}

/* Average a few back-to-back reads: one instantaneous sample is noisy enough
 * that a single marginal interferer flips the decision. */
static int16_t lbt_sample_rssi(void)
{
    int16_t sum = 0;

    for (uint8_t i = 0; i < LBT_CHECK_SAMPLES; i++) {
        sum = (int16_t)(sum + SUBGRF_GetRssiInst());
    }
    return (int16_t)(sum / LBT_CHECK_SAMPLES);
}

static void lbt_adapt(void)
{
    bool     link_good;
    int      busy_pct;
    int      retx_pct;
    uint16_t sent;

    if (s_decisions < LBT_ADAPT_WINDOW) {
        return;
    }
    /* retx_pct is retries per frame actually SENT, not per decision -- a
     * deferred decision could never have produced a retry, so dividing by
     * s_decisions would dilute it exactly when busy_pct is high (see
     * LBT_RETX_MIN_SENT).  Too few sends yet to trust the ratio: hold the
     * window open past LBT_ADAPT_WINDOW decisions rather than adapt on a
     * noisy sample -- busy_pct keeps accumulating too, which only makes it
     * more stable. */
    sent = (uint16_t)(s_decisions - s_busy_count);
    if (sent < LBT_RETX_MIN_SENT) {
        return;
    }
    busy_pct  = (int)((uint32_t)s_busy_count * 100 / s_decisions);
    retx_pct  = (int)((uint32_t)s_retx_count * 100 / sent);
    link_good = s_retx_valid &&
                s_retx_rssi >= LBT_LINK_RSSI_MIN_DBM &&
                s_retx_snr  >= LBT_LINK_SNR_MIN_DB;

    s_threshold  = lbt_adapt_threshold(s_threshold, s_noise, s_delta_min,
                                       busy_pct, retx_pct, link_good);
    s_decisions  = 0;
    s_busy_count = 0;
    s_retx_count = 0;
}

bool lbt_channel_busy(void)
{
    int16_t rssi = lbt_sample_rssi();
    bool    busy = rssi > lbt_get_threshold();

    if (s_pin == 0) {
        /* A pinned threshold is a calibration, not a control loop: keep the
         * estimator out of it. */
        s_decisions++;
        if (busy) {
            s_busy_count++;
        } else if (s_noise_sample_count < LBT_NOISE_SAMPLES) {
            s_noise_samples[s_noise_sample_count++] = rssi;
            if (s_noise_sample_count == LBT_NOISE_SAMPLES) {
                s_noise = lbt_trimmed_mean(s_noise_samples, LBT_NOISE_SAMPLES);
                /* Re-clamp the threshold the adaptive step has already
                 * converged to, rather than resetting it -- see
                 * lbt_reset_window(), which starts fresh and is not what we
                 * want on a routine refresh. */
                s_threshold = lbt_adapt_threshold(s_threshold, s_noise,
                                                  s_delta_min, 0, 0, true);
                s_noise_sample_count = 0;
            }
        }
        lbt_adapt();
    }
    return busy;
}

void lbt_note_retx(bool have_quality, int16_t rssi, int8_t snr)
{
    s_retx_valid = have_quality;
    s_retx_rssi  = rssi;
    s_retx_snr   = snr;
    if (s_retx_count < 0xFFFF) {
        s_retx_count++;
    }
}

int8_t lbt_get_rssi(void)
{
    return SUBGRF_GetRssiInst();
}
