#include <math.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "asic.h"
#include "autotune_task.h"
#include "global_state.h"
#include "nvs_config.h"
#include "power_management_task.h"
#include "vcore.h"
#include "lottup_alerts.h"
#include "lottup_config.h"
#include "lottup_events.h"
#include "lottup_health.h"
#include "lottup_schedule.h"
#include "lottup_quiet.h"

static const char * TAG = "autotune";

#define VOLTAGE_STEP_MV        25
#define FREQUENCY_STEP_MHZ     25
#define START_FREQ_BELOW_MHZ   50   // first frequency = ASIC default - this
#define START_VOLT_BELOW_MV    50   // first voltage   = ASIC default - this
#define SETTLE_S               90
#define COME_DOWN_S            60   // of the settling: after a step down, readings may still be those of the point before
#define MEASURE_S              240
#define SAMPLE_EVERY_S         5
#define MIN_ERROR_IMPROVEMENT  0.5f // stop raising voltage below this gain
#define MAX_RESULTS            56
#define COARSE_RESULTS         35   // the search stops here: the rest is for fine tuning, confirming and the chips
#define POWER_OVER_S           5    // a power reading over the limit counts after this many seconds in a row
#define CONFIRM_SLACK          0.5f // a confirmation may read this much over the error target
#define CLOSE_CALL             0.005f // a step that wins by less is measured a second time
#define OUTLIER_TRIES          6    // times the search may slow single chips instead of raising the voltage
#define REFINE_STEP_MHZ        6    // the PLL rounds to the nearest reachable step
#define REFINE_STEPS           3
#define REFINE_STEP_MV         12
#define CONFIRM_S              480  // longer measurement of the final point
#define MAX_SAMPLES            (CONFIRM_S / SAMPLE_EVERY_S)

// Keep-tuned settings (Lottup NVS namespace)
#define KT_KEY_ON     "kt_on"
#define KT_KEY_FREQ   "kt_freq"
#define KT_KEY_MV     "kt_mv"
#define KT_KEY_TEMP   "kt_temp"
#define KT_KEY_VR     "kt_vr"
#define KT_KEY_POWER  "kt_power"
#define KT_KEY_ERR    "kt_err"
#define KT_KEY_CHIPS  "kt_chips"   // per-chip steps, like "0,1,-2,0"
#define AT_KEY_TABLE  "at_table"   // the measurements of the last full run
#define KT_KEY_WEEK   "kt_week"    // what Keep tuned did on each of the last 7 days
#define KT_KEY_MV_TOP "kt_mv_top"         // the highest voltage of the run's window, 0 when it had none
#define KT_KEY_CHIPS_TOP "kt_chips_top"   // the steps autotune found: Keep tuned never goes above them

// Per-chip frequency: after the common point is found, each chip moves a few
// small steps up or down on its own.
#define CHIP_STEP_MHZ      6.25f
#define CHIP_MAX_STEPS     4       // at most 25 MHz away from the common frequency
#define KT_CHIP_LOW_STEPS  8       // Keep tuned may take a chip with many errors this far down: 50 MHz
#define CHIP_ROUNDS        6

// Bounds for user-supplied limits. The power management task already throttles
// at 75 °C (ASIC) and 105 °C (VR); the autotune always stays below that.
#define LIMIT_TEMP_MIN     45.0f
#define LIMIT_TEMP_MAX     70.0f
#define LIMIT_VR_TEMP_MIN  50.0f
#define LIMIT_VR_TEMP_MAX  90.0f
#define LIMIT_POWER_MIN    5.0f
#define MIN_INPUT_MV 11400   // 12 V boards: 5% under nominal
#define LIMIT_ERROR_MIN    0.5f
#define LIMIT_ERROR_MAX    10.0f

typedef enum {
    STATE_IDLE = 0,
    STATE_RUNNING,
    STATE_DONE,
    STATE_STOPPED,
    STATE_ABORTED,
} autotune_state_t;

typedef struct {
    uint16_t freq;
    uint16_t mv;
    float hashrate;    // GH/s, average
    float error_pct;   // %, average
    float power;       // W, average
    float temp;        // °C, max
    float vr_temp;     // °C, max
    bool ok;
    char note[48];
} autotune_result_t;

typedef struct {
    autotune_state_t state;
    autotune_params_t params;
    char message[96];

    uint16_t orig_freq;
    uint16_t orig_mv;
    uint16_t cur_freq;
    uint16_t cur_mv;
    const char * phase;     // "settling" | "measuring"
    int64_t phase_end_us;
    int64_t started_us;

    autotune_result_t results[MAX_RESULTS];
    int result_count;
    int best_index;         // applied point, -1 if none
    int8_t orig_chips[AUTOTUNE_MAX_CHIPS];
} autotune_t;

// What each chip did during one measurement
typedef struct {
    double hashrate[AUTOTUNE_MAX_CHIPS];
    double errors[AUTOTUNE_MAX_CHIPS];
} chip_samples_t;

static GlobalState * GLOBAL_STATE;
static TaskHandle_t task_handle;
static SemaphoreHandle_t lock;
static autotune_t at;
static volatile bool stop_requested;
static chip_samples_t * chip_samples;   // set while a measurement also counts per chip

static int8_t chip_steps[AUTOTUNE_MAX_CHIPS];
static uint32_t chip_generation;
static bool chips_loaded;

static int chip_count(void)
{
    int count = GLOBAL_STATE ? GLOBAL_STATE->DEVICE_CONFIG.family.asic_count : 0;
    return count > AUTOTUNE_MAX_CHIPS ? AUTOTUNE_MAX_CHIPS : count;
}

static void load_chips(void)
{
    if (chips_loaded) return;
    chips_loaded = true;
    char saved[80];
    if (!lottup_config_get_str(KT_KEY_CHIPS, saved, sizeof(saved), "")) return;
    const char * p = saved;
    for (int i = 0; i < AUTOTUNE_MAX_CHIPS && *p; i++) {
        long steps = strtol(p, (char **) &p, 10);
        if (steps < -KT_CHIP_LOW_STEPS || steps > CHIP_MAX_STEPS) steps = 0;
        chip_steps[i] = (int8_t) steps;
        if (steps) chip_generation = 1;
        if (*p == ',') p++;
    }
}

// `tuned`: these are the steps autotune decided on, which is also as high as Keep
// tuned may bring a chip back. Keep tuned's own steps leave that ceiling alone.
static void store_chips(const int8_t * steps, bool tuned)
{
    if (!GLOBAL_STATE || !ASIC_has_chip_frequency(GLOBAL_STATE)) return;
    load_chips();
    char saved[80] = "";
    size_t len = 0;
    for (int i = 0; i < AUTOTUNE_MAX_CHIPS; i++) {
        chip_steps[i] = steps ? steps[i] : 0;
        if (i < chip_count()) len += snprintf(saved + len, sizeof(saved) - len, i ? ",%d" : "%d", chip_steps[i]);
    }
    lottup_config_set_str(KT_KEY_CHIPS, saved);
    if (tuned) lottup_config_set_str(KT_KEY_CHIPS_TOP, saved);
    chip_generation++;
}

static void set_chips(const int8_t * steps)
{
    store_chips(steps, true);
}

// The steps autotune found for each chip. Without a saved ceiling, the steps of now.
static void chips_top(int8_t * top)
{
    load_chips();
    memcpy(top, chip_steps, AUTOTUNE_MAX_CHIPS);
    char saved[80];
    if (!lottup_config_get_str(KT_KEY_CHIPS_TOP, saved, sizeof(saved), "")) return;
    const char * p = saved;
    for (int i = 0; i < AUTOTUNE_MAX_CHIPS && *p; i++) {
        long steps = strtol(p, (char **) &p, 10);
        if (steps >= -CHIP_MAX_STEPS && steps <= CHIP_MAX_STEPS) top[i] = (int8_t) steps;
        if (*p == ',') p++;
    }
}

uint32_t AUTOTUNE_chip_offsets(float * mhz, int count)
{
    load_chips();
    for (int i = 0; i < count; i++) {
        mhz[i] = i < AUTOTUNE_MAX_CHIPS ? chip_steps[i] * CHIP_STEP_MHZ : 0;
    }
    return chip_generation;
}

static void sample_chips(chip_samples_t * samples)
{
    HashrateMonitorModule * monitor = &GLOBAL_STATE->HASHRATE_MONITOR_MODULE;
    if (!monitor->is_initialized) return;
    pthread_mutex_lock(&monitor->lock);
    for (int i = 0; i < chip_count(); i++) {
        samples->hashrate[i] += monitor->total_measurement[i].hashrate;
        samples->errors[i] += monitor->error_measurement[i].hashrate;
    }
    pthread_mutex_unlock(&monitor->lock);
}

// A BM13xx has several hashing domains. Pushed too far, one of them stops
// hashing and only comes back when the chip is set up again. A silent domain
// makes no errors either, so the error rate does not show it.
#define MAX_DOMAINS        8
#define SILENT_SHARE       0.15f   // of what a domain should give
#define ASIC_RESTART_S     90

// How many domains are silent now; `silent`, when given, counts it for each one.
static int silent_domains(uint8_t silent[AUTOTUNE_MAX_CHIPS][MAX_DOMAINS])
{
    HashrateMonitorModule * monitor = &GLOBAL_STATE->HASHRATE_MONITOR_MODULE;
    int domains = GLOBAL_STATE->DEVICE_CONFIG.family.asic.hash_domains;
    float expected = GLOBAL_STATE->POWER_MANAGEMENT_MODULE.expected_hashrate;
    if (!monitor->is_initialized || domains < 2 || domains > MAX_DOMAINS || expected <= 0) return 0;
    float floor = expected / chip_count() / domains * SILENT_SHARE;
    int found = 0;
    pthread_mutex_lock(&monitor->lock);
    for (int i = 0; i < chip_count(); i++) {
        for (int j = 0; j < domains; j++) {
            if (monitor->domain_measurements[i][j].hashrate >= floor) continue;
            found++;
            if (silent) silent[i][j]++;
        }
    }
    pthread_mutex_unlock(&monitor->lock);
    return found;
}

static void set_message(const char * msg);

// Powers the chips down and sets them up again at the point just applied.
// False when they did not come back.
static bool restart_asic(void)
{
    set_message("A part of the chip stopped hashing: setting the chip up again");
    POWER_MANAGEMENT_restart_asic();
    for (int s = 0; s < ASIC_RESTART_S; s++) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        if (stop_requested) return true;
        if (!POWER_MANAGEMENT_restart_asic_pending() && GLOBAL_STATE->ASIC_initalized) {
            if (chip_count() > 1) set_chips(chip_steps);   // the chips are back on the common frequency
            return true;
        }
    }
    return false;
}

typedef enum { STEP_OK, STEP_LIMIT, STEP_STOP, STEP_ABORT } step_outcome_t;

static float valid_hashrate(const autotune_result_t * r)
{
    return r->hashrate * (1.0f - r->error_pct / 100.0f);
}

static float joules_per_th(const autotune_result_t * r)
{
    float th = valid_hashrate(r) / 1000.0f;
    return th > 0 ? r->power / th : INFINITY;
}

static void options_range(const uint16_t * options, uint16_t * lo, uint16_t * hi)
{
    *lo = UINT16_MAX;
    *hi = 0;
    for (const uint16_t * p = options; p && *p; p++) {
        if (*p < *lo) *lo = *p;
        if (*p > *hi) *hi = *p;
    }
}

static void set_message(const char * msg)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    strlcpy(at.message, msg, sizeof(at.message));
    xSemaphoreGive(lock);
    ESP_LOGI(TAG, "%s", msg);
}

static void apply_point(uint16_t freq, uint16_t mv)
{
    // The power management task picks these up from NVS on its next loop.
    nvs_config_set_u16(NVS_CONFIG_ASIC_VOLTAGE, mv);
    nvs_config_set_float(NVS_CONFIG_ASIC_FREQUENCY, (float) freq);
}

static bool settings_changed_by_user(uint16_t freq, uint16_t mv)
{
    return nvs_config_get_u16(NVS_CONFIG_ASIC_VOLTAGE) != mv
        || (uint16_t) lroundf(nvs_config_get_float(NVS_CONFIG_ASIC_FREQUENCY)) != freq;
}

// Returns NULL if all limits are respected, otherwise a short reason.
// `coming_down`: the miner has just been set lower, so temperature and power over
// the limit still belong to the previous point and are not counted yet.
// The power limit counts in whole watts: 33 W allows anything under 34 W. The
// readings wobble by a few tenths, and the limit is 80% of the supply's rating.
static bool over_power(float power, float max_power)
{
    return power >= floorf(max_power) + 1.0f;
}

static int power_over_s;   // seconds in a row the power read over the limit
static int current_over_s; // the same for the regulator's output current

#define CURRENT_SHARE   0.9f   // of the regulator's warning level: the search stays under it
#define VR_RISE_LOOK_S  300    // a regulator still heating up is judged by where it will be this much later

static bool has_window(const autotune_params_t * p)
{
    return p->freq_min || p->freq_max || p->mv_min || p->mv_max;
}

// The range a run may use. Without a window it ends at the board's standard
// range; a window can open the rest, never more than the board allows.
static void search_range(const autotune_params_t * p, uint16_t * freq_lo, uint16_t * freq_hi, uint16_t * mv_lo, uint16_t * mv_hi)
{
    const AsicConfig * asic = &GLOBAL_STATE->DEVICE_CONFIG.family.asic;
    uint16_t board_flo, board_fhi, board_vlo, board_vhi;
    options_range(asic->frequency_options, &board_flo, &board_fhi);
    options_range(asic->voltage_options, &board_vlo, &board_vhi);
    *freq_lo = board_flo; *freq_hi = board_fhi; *mv_lo = board_vlo; *mv_hi = board_vhi;
    if (asic->autotune_frequency_max && asic->autotune_frequency_max < *freq_hi && !p->freq_max) *freq_hi = asic->autotune_frequency_max;
    if (asic->autotune_voltage_max && asic->autotune_voltage_max < *mv_hi && !p->mv_max) *mv_hi = asic->autotune_voltage_max;
    if (p->freq_min) *freq_lo = p->freq_min < board_flo ? board_flo : p->freq_min;
    if (p->freq_max) *freq_hi = p->freq_max > board_fhi ? board_fhi : p->freq_max;
    if (p->mv_min) *mv_lo = p->mv_min < board_vlo ? board_vlo : p->mv_min;
    if (p->mv_max) *mv_hi = p->mv_max > board_vhi ? board_vhi : p->mv_max;
}

// A narrow window is searched in smaller steps: about eight across it.
static uint16_t window_step(uint16_t span, uint16_t fine, uint16_t coarse)
{
    uint16_t step = (uint16_t) ((span / 8 / fine) * fine);
    return step < fine ? fine : step > coarse ? coarse : step;
}

static const char * check_limits(char * buf, size_t len, bool coming_down)
{
    PowerManagementModule * pm = &GLOBAL_STATE->POWER_MANAGEMENT_MODULE;
    float temp = fmaxf(pm->chip_temp_avg, pm->chip_temp2_avg);
    // One reading over the limit is not the miner drawing too much: it has to
    // last, or be well over. The average of the measurement is checked as well.
    bool power_over = false;
    if (coming_down || !over_power(pm->power, at.params.max_power)) {
        power_over_s = 0;
    } else {
        power_over = ++power_over_s >= POWER_OVER_S || pm->power > at.params.max_power * 1.05f;
    }

    // The regulator shuts the miner down at its own current limit: stay well under it.
    float current_max = VCORE_get_iout_warn() * CURRENT_SHARE;
    bool current_over = false;
    if (current_max <= 0 || coming_down || pm->current / 1000.0f <= current_max) {
        current_over_s = 0;
    } else {
        current_over = ++current_over_s >= POWER_OVER_S;
    }

    if (pm->chip_temp_avg <= 0) {
        snprintf(buf, len, "invalid ASIC temperature reading");
    } else if (!coming_down && temp > at.params.max_temp) {
        snprintf(buf, len, "ASIC %.1f C > %.0f C", temp, at.params.max_temp);
    } else if (!coming_down && pm->vr_temp > at.params.max_vr_temp) {
        snprintf(buf, len, "VR %.1f C > %.0f C", pm->vr_temp, at.params.max_vr_temp);
    } else if (power_over) {
        snprintf(buf, len, "power %.1f W > %.0f W", pm->power, at.params.max_power);
    } else if (current_over) {
        snprintf(buf, len, "current %.1f A > %.1f A", pm->current / 1000.0f, current_max);
    } else if (GLOBAL_STATE->DEVICE_CONFIG.TPS53667 && pm->power <= 0) {
        snprintf(buf, len, "invalid power reading");
    } else if (GLOBAL_STATE->DEVICE_CONFIG.TPS53667 && pm->voltage < MIN_INPUT_MV) {
        snprintf(buf, len, "input %.1f V, power supply too weak", pm->voltage / 1000.0f);
    } else {
        return NULL;
    }
    return buf;
}

static const char * check_health(void)
{
    SystemModule * sys = &GLOBAL_STATE->SYSTEM_MODULE;
    if (sys->overheat_mode) return "the miner entered overheat mode";
    if (sys->mining_paused) return "mining was paused";
    if (sys->hardware_fault) return "hardware fault";
    if (!GLOBAL_STATE->ASIC_initalized) return "the ASIC stopped";
    return NULL;
}

static step_outcome_t run_point(uint16_t freq, uint16_t mv, int measure_s, autotune_result_t * r)
{
    memset(r, 0, sizeof(*r));
    r->freq = freq;
    r->mv = mv;

    // A step down from what the miner ran at until now: from the settings before the
    // run, or from a higher point of the run.
    uint16_t prev_freq = (uint16_t) lroundf(nvs_config_get_float(NVS_CONFIG_ASIC_FREQUENCY));
    uint16_t prev_mv = nvs_config_get_u16(NVS_CONFIG_ASIC_VOLTAGE);
    bool step_down = freq <= prev_freq && mv <= prev_mv && (freq < prev_freq || mv < prev_mv);

    apply_point(freq, mv);

    xSemaphoreTake(lock, portMAX_DELAY);
    at.cur_freq = freq;
    at.cur_mv = mv;
    xSemaphoreGive(lock);

    // A domain left silent by the point before would spoil this measurement too
    if (silent_domains(NULL) > 0 && !restart_asic()) {
        strlcpy(r->note, "the ASIC did not come back", sizeof(r->note));
        return STEP_ABORT;
    }

    static uint8_t silent[AUTOTUNE_MAX_CHIPS][MAX_DOMAINS];
    memset(silent, 0, sizeof(silent));
    int silent_checks = 0;

    char msg[96];
    snprintf(msg, sizeof(msg), "Testing %u MHz / %u mV", freq, mv);
    set_message(msg);

    float hr_sum[MAX_SAMPLES], err_sum[MAX_SAMPLES], pw_sum[MAX_SAMPLES];
    float vr_first = 0, vr_last = 0;
    if (measure_s > CONFIRM_S) measure_s = CONFIRM_S;
    int samples = 0;
    power_over_s = 0;

    for (int phase = 0; phase < 2; phase++) {
        int duration = phase == 0 ? SETTLE_S : measure_s;

        xSemaphoreTake(lock, portMAX_DELAY);
        at.phase = phase == 0 ? "settling" : "measuring";
        at.phase_end_us = esp_timer_get_time() + (int64_t) duration * 1000000;
        xSemaphoreGive(lock);

        for (int s = 1; s <= duration; s++) {
            vTaskDelay(pdMS_TO_TICKS(1000));

            if (stop_requested) return STEP_STOP;

            const char * health = check_health();
            if (health) {
                strlcpy(r->note, health, sizeof(r->note));
                return STEP_ABORT;
            }
            if (settings_changed_by_user(freq, mv)) {
                strlcpy(r->note, "settings changed by the user", sizeof(r->note));
                return STEP_ABORT;
            }

            char reason[48];
            if (check_limits(reason, sizeof(reason), step_down && phase == 0 && s <= COME_DOWN_S)) {
                strlcpy(r->note, reason, sizeof(r->note));
                return STEP_LIMIT;
            }

            if (phase == 1) {
                PowerManagementModule * pm = &GLOBAL_STATE->POWER_MANAGEMENT_MODULE;
                r->temp = fmaxf(r->temp, fmaxf(pm->chip_temp_avg, pm->chip_temp2_avg));
                r->vr_temp = fmaxf(r->vr_temp, pm->vr_temp);
                if (s == 1) vr_first = pm->vr_temp;
                vr_last = pm->vr_temp;
                if (s % SAMPLE_EVERY_S == 0 && samples < MAX_SAMPLES) {
                    hr_sum[samples] = GLOBAL_STATE->SYSTEM_MODULE.current_hashrate;
                    err_sum[samples] = GLOBAL_STATE->SYSTEM_MODULE.error_percentage;
                    pw_sum[samples] = pm->power;
                    samples++;
                    if (s > measure_s / 2) {
                        silent_domains(silent);
                        silent_checks++;
                    }
                    // The chips over the same part of the window as the averages below
                    if (chip_samples && s > measure_s / 4) sample_chips(chip_samples);
                }
            }
        }
    }

    // Drop the first quarter: the firmware averages are still converging.
    int first = samples / 4;
    int n = samples - first;
    if (n <= 0) {
        strlcpy(r->note, "no samples", sizeof(r->note));
        return STEP_ABORT;
    }
    for (int i = first; i < samples; i++) {
        r->hashrate += hr_sum[i];
        r->error_pct += err_sum[i];
        r->power += pw_sum[i];
    }
    r->hashrate /= n;
    r->error_pct /= n;
    r->power /= n;
    // Domains silent through the second half of the measurement: that share of the
    // chips is not hashing, which counts as errors so the search adds voltage.
    int gone = 0, domains = GLOBAL_STATE->DEVICE_CONFIG.family.asic.hash_domains;
    for (int i = 0; i < chip_count(); i++) {
        for (int j = 0; j < MAX_DOMAINS; j++) {
            if (silent_checks > 0 && silent[i][j] * 2 > silent_checks) gone++;
        }
    }
    if (gone > 0 && domains > 0) {
        r->error_pct = fmaxf(r->error_pct, 100.0f * gone / (chip_count() * domains));
        snprintf(r->note, sizeof(r->note), "%d part%s silent", gone, gone > 1 ? "s" : "");
        ESP_LOGW(TAG, "%u MHz / %u mV: %d hashing domain(s) silent", freq, mv, gone);
    }
    bool all_hashing = gone == 0;
    // A regulator without cooling of its own heats up for many minutes. One that is
    // still climbing is judged by where it is heading, not by where it is now.
    float vr_ahead = vr_last + (vr_last - vr_first) * VR_RISE_LOOK_S / measure_s;
    if (measure_s > 0 && vr_last > vr_first && vr_ahead > at.params.max_vr_temp) {
        snprintf(r->note, sizeof(r->note), "VR rising to %.0f C", vr_ahead);
        return STEP_LIMIT;
    }
    if (over_power(r->power, at.params.max_power)) {
        snprintf(r->note, sizeof(r->note), "power %.1f W > %.0f W", r->power, at.params.max_power);
        return STEP_LIMIT;
    }
    r->ok = all_hashing;   // a point with a silent domain is never settled on

    ESP_LOGI(TAG, "%u MHz / %u mV: %.1f GH/s, error %.2f%%, valid %.1f GH/s, %.1f W, %.2f J/TH, ASIC %.1f C, VR %.1f C",
             freq, mv, r->hashrate, r->error_pct, valid_hashrate(r), r->power, joules_per_th(r), r->temp, r->vr_temp);
    return STEP_OK;
}

// After an abort the old settings come back, except when the owner changed them
// or the firmware's own protection (overheat) has taken over.
static bool restore_after(const char * note)
{
    return strcmp(note, "mining was paused") == 0 || strcmp(note, "no samples") == 0
        || strcmp(note, "hardware fault") == 0 || strcmp(note, "the ASIC stopped") == 0;
}

static autotune_result_t * add_result(void)
{
    if (at.result_count >= MAX_RESULTS) return NULL;
    return &at.results[at.result_count];
}

static void finish(autotune_state_t state, const char * msg, bool restore)
{
    chip_samples = NULL;
    if (restore) {
        apply_point(at.orig_freq, at.orig_mv);
        set_chips(at.orig_chips);
        if (silent_domains(NULL) > 0) restart_asic();
    }
    nvs_config_set_bool(NVS_CONFIG_AUTOTUNE_ACTIVE, false);
    if (state != STATE_STOPPED && lottup_alerts_autotune_enabled()) {
        lottup_alerts_send(state == STATE_DONE ? LOTTUP_ALERT_INFO : LOTTUP_ALERT_HIGH,
                           state == STATE_DONE ? "Autotune finished" : "Autotune aborted", msg);
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    at.state = state;
    at.phase = NULL;
    strlcpy(at.message, msg, sizeof(at.message));
    xSemaphoreGive(lock);
    ESP_LOGI(TAG, "%s", msg);
}

// Runs one extra point (refine or confirm) and records it. Returns false if the
// run has ended (stopped or aborted); *out gets the result index or -1.
static bool extra_point(uint16_t freq, uint16_t mv, int measure_s, const char * label, int * out, step_outcome_t * outcome)
{
    *out = -1;
    autotune_result_t * r = add_result();
    if (!r) {
        *outcome = STEP_LIMIT;
        return true;
    }
    *outcome = run_point(freq, mv, measure_s, r);
    if (!r->note[0] && label) strlcpy(r->note, label, sizeof(r->note));
    xSemaphoreTake(lock, portMAX_DELAY);
    at.result_count++;
    xSemaphoreGive(lock);
    *out = at.result_count - 1;

    if (*outcome == STEP_STOP) {
        finish(STATE_STOPPED, "Stopped. Original settings restored.", true);
        return false;
    }
    if (*outcome == STEP_ABORT) {
        char msg[96];
        snprintf(msg, sizeof(msg), "Aborted: %s", r->note);
        finish(STATE_ABORTED, msg, restore_after(r->note));
        return false;
    }
    return true;
}

// ---------------------------------------------------------------------------
// The measurements of the last full run are kept, so they are still there after
// a restart, and so a changed limit doesn't need the whole search again: the
// best measured point that fits the new limits is known already.
// ---------------------------------------------------------------------------

#define TABLE_LEN   3600   // 48 rows fit; the settings store takes strings up to 4000
#define TABLE_NOTE  20

typedef struct {
    int64_t at;            // seconds since 1970, 0 when the clock wasn't set
    int profile;
    float max_power;
    int best;              // the row that was applied
    int count;
    autotune_result_t rows[MAX_RESULTS];
} saved_table_t;

// "time|profile|max power|best row" and then a row per point:
// "MHz,mV,GH/s,error %,W,ASIC C,VR C,ok,note;"
static void table_write(const autotune_result_t * rows, int count, int best, int64_t when, int profile, float max_power, char * buf, size_t len)
{
    size_t used = snprintf(buf, len, "%lld|%d|%.1f|%d\n", (long long) when, profile, max_power, best);
    for (int i = 0; i < count && used < len; i++) {
        const autotune_result_t * r = &rows[i];
        char note[TABLE_NOTE + 1] = "-";
        if (r->note[0]) {
            snprintf(note, sizeof(note), "%s", r->note);
            for (char * c = note; *c; c++) if (*c == ';' || *c == ',' || *c == '\n') *c = ' ';
        }
        int n = snprintf(buf + used, len - used, "%u,%u,%.0f,%.2f,%.1f,%.1f,%.1f,%d,%s;", r->freq, r->mv, r->hashrate, r->error_pct, r->power,
                         r->temp, r->vr_temp, r->ok ? 1 : 0, note);
        if (n < 0 || (size_t) n >= len - used) {
            buf[used] = '\0';   // no half rows
            break;
        }
        used += n;
    }
}

static bool table_read(const char * text, saved_table_t * table)
{
    memset(table, 0, sizeof(*table));
    long long when;
    int used = 0;
    if (sscanf(text, "%lld|%d|%f|%d\n%n", &when, &table->profile, &table->max_power, &table->best, &used) != 4 || !used) return false;
    table->at = when;
    const char * p = text + used;
    while (*p && table->count < MAX_RESULTS) {
        autotune_result_t * r = &table->rows[table->count];
        unsigned freq, mv;
        int ok;
        char note[TABLE_NOTE + 1];
        used = 0;
        if (sscanf(p, "%u,%u,%f,%f,%f,%f,%f,%d,%20[^;];%n", &freq, &mv, &r->hashrate, &r->error_pct, &r->power, &r->temp, &r->vr_temp, &ok, note, &used) != 9
            || !used) break;
        r->freq = (uint16_t) freq;
        r->mv = (uint16_t) mv;
        r->ok = ok != 0;
        if (strcmp(note, "-")) snprintf(r->note, sizeof(r->note), "%s", note);
        table->count++;
        p += used;
    }
    return table->count > 0;
}

// The best measured point for the profile that stays inside the limits asked
// for now. -1 when the run never measured one.
static int table_pick(const saved_table_t * table, const autotune_params_t * params)
{
    int best = -1;
    for (int i = 0; i < table->count; i++) {
        const autotune_result_t * r = &table->rows[i];
        if (!r->ok || over_power(r->power, params->max_power) || r->temp > params->max_temp || r->vr_temp > params->max_vr_temp
            || r->error_pct > params->error_target) continue;
        if (best < 0) {
            best = i;
            continue;
        }
        const autotune_result_t * b = &table->rows[best];
        bool wins = params->profile == AUTOTUNE_PROFILE_EFFICIENCY ? joules_per_th(r) < joules_per_th(b) : valid_hashrate(r) > valid_hashrate(b);
        if (wins) best = i;
    }
    return best;
}

static saved_table_t * saved_table;   // read once, kept
static bool saved_table_valid;

static const saved_table_t * load_table(void)
{
    if (saved_table) return saved_table_valid ? saved_table : NULL;
    saved_table = calloc(1, sizeof(saved_table_t));
    char * text = malloc(TABLE_LEN);
    if (saved_table && text && lottup_config_get_str(AT_KEY_TABLE, text, TABLE_LEN, "")) {
        saved_table_valid = table_read(text, saved_table);
    }
    free(text);
    if (!saved_table) return NULL;
    return saved_table_valid ? saved_table : NULL;
}

static void save_table(int best)
{
    char * text = malloc(TABLE_LEN);
    if (!text) return;
    time_t now = time(NULL);
    table_write(at.results, at.result_count, best, now > 1600000000 ? (int64_t) now : 0, at.params.profile, at.params.max_power, text, TABLE_LEN);
    lottup_config_set_str(AT_KEY_TABLE, text);
    xSemaphoreTake(lock, portMAX_DELAY);   // the status page reads it
    if (!saved_table) saved_table = calloc(1, sizeof(saved_table_t));
    if (saved_table) saved_table_valid = table_read(text, saved_table);
    xSemaphoreGive(lock);
    free(text);
}

// A point the run may settle on: measured, and inside the error target.
static bool usable(const autotune_result_t * r, float target)
{
    return r->ok && r->error_pct <= target;
}

// The best point for the profile among those inside the error target. When
// nothing got inside it, the point with the fewest errors. -1 for none.
static int pick_best(const autotune_result_t * rows, int count, float target, bool efficiency, const bool * skip)
{
    int best = -1, cleanest = -1;
    for (int i = 0; i < count; i++) {
        const autotune_result_t * r = &rows[i];
        if (!r->ok || (skip && skip[i])) continue;
        if (cleanest < 0 || r->error_pct < rows[cleanest].error_pct) cleanest = i;
        if (!usable(r, target)) continue;
        if (best < 0 || (efficiency ? joules_per_th(r) < joules_per_th(&rows[best]) : valid_hashrate(r) > valid_hashrate(&rows[best]))) best = i;
    }
    return best >= 0 ? best : cleanest;
}

// By how much a beats b for the profile, as a share: 0.01 is one percent better.
static float margin(const autotune_result_t * a, const autotune_result_t * b, bool efficiency)
{
    if (efficiency) {
        float ja = joules_per_th(a), jb = joules_per_th(b);
        if (!isfinite(ja)) return -1;
        return isfinite(jb) && jb > 0 ? (jb - ja) / jb : 1;
    }
    float vb = valid_hashrate(b);
    return vb > 0 ? (valid_hashrate(a) - vb) / vb : 1;
}

// The frequency that draws about the same power at a lower voltage (power goes
// with the voltage squared times the frequency), rounded down to a PLL step.
static uint16_t trade_freq(uint16_t freq, uint16_t mv, uint16_t lower_mv, uint16_t freq_hi)
{
    float ratio = (float) mv / lower_mv;
    int steps = (int) ((freq * ratio * ratio - freq) / REFINE_STEP_MHZ);
    int out = freq + steps * REFINE_STEP_MHZ;
    return (uint16_t) (out > freq_hi ? freq_hi : out);
}

// Errors on a few chips are not the voltage's fault: those chips go a step
// slower, two when they are far over. Returns how many were slowed: 0 when it
// is most of the chips, or when the others aren't inside the target either.
static int slow_outliers(const chip_samples_t * s, int count, float target, int8_t * steps)
{
    int bad = 0, seen = 0, moved = 0;
    double rest_hashrate = 0, rest_errors = 0;
    int8_t down[AUTOTUNE_MAX_CHIPS] = {0};
    for (int i = 0; i < count; i++) {
        if (s->hashrate[i] <= 0) continue;
        seen++;
        float error_pct = (float) (s->errors[i] / s->hashrate[i] * 100.0);
        if (error_pct > target * 2) {
            bad++;
            if (steps[i] - 2 >= -CHIP_MAX_STEPS && error_pct > target * 4) down[i] = 2;
            else if (steps[i] > -CHIP_MAX_STEPS) down[i] = 1;
        } else {
            rest_hashrate += s->hashrate[i];
            rest_errors += s->errors[i];
        }
    }
    if (!bad || bad * 2 > seen || rest_hashrate <= 0 || rest_errors / rest_hashrate * 100.0 > target) return 0;
    for (int i = 0; i < count; i++) {
        if (!down[i]) continue;
        steps[i] -= down[i];
        moved++;
    }
    return moved;
}

static bool extra_point(uint16_t freq, uint16_t mv, int measure_s, const char * label, int * out, step_outcome_t * outcome);

// Whether the point just measured takes the place of the best one. A narrow
// win is measured a second time first: one window can't tell points that close
// apart. 1 = it wins (*idx is then the measurement to go by), 0 = it doesn't,
// -1 = the run has ended.
static int challenger(int * idx, int best, step_outcome_t outcome)
{
    bool efficiency = at.params.profile == AUTOTUNE_PROFILE_EFFICIENCY;
    float target = at.params.error_target;
    if (*idx < 0 || outcome != STEP_OK || !usable(&at.results[*idx], target)) return 0;
    float won = margin(&at.results[*idx], &at.results[best], efficiency);
    if (won <= 0) return 0;
    if (won >= CLOSE_CALL) return 1;
    int again;
    step_outcome_t second;
    if (!extra_point(at.results[*idx].freq, at.results[*idx].mv, MEASURE_S, "measured again", &again, &second)) return -1;
    if (again < 0 || second != STEP_OK || !usable(&at.results[again], target)
        || margin(&at.results[again], &at.results[best], efficiency) <= 0) return 0;
    *idx = again;
    return 1;
}

// Gives each chip its own frequency around the point the run settled on: a chip
// that makes too many errors goes a step down, one with room to spare a step up.
// first holds what the chips did during the confirmation. Only steps that were
// measured, and that didn't cost the miner as a whole, are left in place;
// *final gets what the miner gave with them.
// Returns false if the run has ended (stopped or aborted).
static bool tune_chips(const autotune_result_t * point, uint16_t freq_lo, uint16_t freq_hi, const chip_samples_t * first, autotune_result_t * final)
{
    static chip_samples_t samples;
    bool efficiency = at.params.profile == AUTOTUNE_PROFILE_EFFICIENCY;
    int8_t steps[AUTOTUNE_MAX_CHIPS], kept[AUTOTUNE_MAX_CHIPS];
    bool no_higher[AUTOTUNE_MAX_CHIPS] = {false};
    int count = chip_count();
    load_chips();
    memcpy(steps, chip_steps, sizeof(steps));
    memcpy(kept, steps, sizeof(kept));   // the confirmation ran with these
    autotune_result_t top = *point;      // the best the miner gave so far
    *final = *point;

    for (int round = 0; round < CHIP_ROUNDS; round++) {
        if (round == 0) {
            samples = *first;
        } else {
            memset(&samples, 0, sizeof(samples));
            chip_samples = &samples;
            step_outcome_t outcome;
            int idx;
            bool going = extra_point(point->freq, point->mv, MEASURE_S, "chip tuning", &idx, &outcome);
            chip_samples = NULL;
            if (!going) return false;
            if (outcome != STEP_OK || idx < 0) break;   // a limit, or the table is full
            // Fewer errors on a chip are worth a tie, not a loss for the whole miner
            float won = margin(&at.results[idx], &top, efficiency);
            if (won < -0.005f) {
                ESP_LOGI(TAG, "Chip steps gave %.0f GH/s valid against %.0f GH/s: not kept", valid_hashrate(&at.results[idx]), valid_hashrate(&top));
                break;
            }
            memcpy(kept, steps, sizeof(kept));
            *final = at.results[idx];
            if (won > 0) top = at.results[idx];
        }
        if (round == CHIP_ROUNDS - 1) break;   // another change could not be measured any more

        bool moved = false;
        for (int i = 0; i < count; i++) {
            if (samples.hashrate[i] <= 0) continue;
            float error_pct = (float) (samples.errors[i] / samples.hashrate[i] * 100.0);
            ESP_LOGI(TAG, "Chip %d at %+d steps: error %.2f%%", i, steps[i], error_pct);
            if (error_pct > at.params.error_target) {
                no_higher[i] = true;
                if (steps[i] > -CHIP_MAX_STEPS && point->freq + (steps[i] - 1) * CHIP_STEP_MHZ >= freq_lo) {
                    steps[i]--;
                    moved = true;
                }
            } else if (!no_higher[i] && error_pct < at.params.error_target / 2 && steps[i] < CHIP_MAX_STEPS
                       && point->freq + (steps[i] + 1) * CHIP_STEP_MHZ <= freq_hi) {
                steps[i]++;
                moved = true;
            }
        }
        if (!moved) break;
        set_chips(steps);
    }

    if (memcmp(kept, chip_steps, sizeof(kept))) set_chips(kept);
    return true;
}

static void run(void)
{
    const AsicConfig * asic = &GLOBAL_STATE->DEVICE_CONFIG.family.asic;
    uint16_t freq_lo, freq_hi, mv_lo, mv_hi;
    search_range(&at.params, &freq_lo, &freq_hi, &mv_lo, &mv_hi);

    uint16_t freq = asic->default_frequency_mhz - START_FREQ_BELOW_MHZ;
    if (freq < freq_lo) freq = freq_lo;
    uint16_t mv = asic->default_voltage_mv - START_VOLT_BELOW_MV;
    if (mv < mv_lo) mv = mv_lo;
    uint16_t freq_step = FREQUENCY_STEP_MHZ, mv_step = VOLTAGE_STEP_MV;
    if (has_window(&at.params)) {
        // The search starts at the bottom of the window and takes smaller steps in a narrow one
        if (at.params.freq_min) freq = freq_lo;
        if (at.params.mv_min) mv = mv_lo;
        if (freq > freq_hi) freq = freq_hi;
        if (mv > mv_hi) mv = mv_hi;
        freq_step = window_step(freq_hi - freq, 2 * REFINE_STEP_MHZ, FREQUENCY_STEP_MHZ);
        mv_step = window_step(mv_hi - mv, REFINE_STEP_MV, VOLTAGE_STEP_MV);
    }

    ESP_LOGI(TAG, "Range %u-%u MHz, %u-%u mV, limits ASIC %.0f C, VR %.0f C, %.0f W, error target %.1f%%",
             freq_lo, freq_hi, mv_lo, mv_hi, at.params.max_temp, at.params.max_vr_temp, at.params.max_power, at.params.error_target);

    bool full_search = !at.params.quick && !at.params.from_table;
    bool per_chip = at.params.per_chip && ASIC_has_chip_frequency(GLOBAL_STATE);
    bool efficiency = at.params.profile == AUTOTUNE_PROFILE_EFFICIENCY;
    float target = at.params.error_target;
    static chip_samples_t chips_now;
    static bool rejected[MAX_RESULTS];
    memset(rejected, 0, sizeof(rejected));
    int outlier_tries = OUTLIER_TRIES;
    bool range_end = false;   // the search ran out of frequencies before it met a limit
    bool below = false;       // the search went under the window to find a frequency that holds

    if (at.params.from_table) {
        // The last full run already measured what fits these limits: go there,
        // check that it still holds, then fine-tune and confirm as usual.
        const saved_table_t * table = load_table();
        autotune_params_t fit = at.params;
        bool held = false;
        // A point measured just under a limit can be just over it today: then the
        // next one down, three tries at most.
        for (int i = 0; i < 3 && table && !held; i++) {
            int row = table_pick(table, &fit);
            if (row < 0) break;
            ESP_LOGI(TAG, "From the last run: %u MHz / %u mV", table->rows[row].freq, table->rows[row].mv);
            step_outcome_t outcome;
            int idx;
            if (!extra_point(table->rows[row].freq, table->rows[row].mv, MEASURE_S, "from the last run", &idx, &outcome)) return;
            held = outcome == STEP_OK && idx >= 0 && usable(&at.results[idx], target + CONFIRM_SLACK);
            fit.max_power = floorf(table->rows[row].power) - 1.0f;   // only rows that drew a whole watt less
        }
        if (held) goto pick;
        // Nothing saved that fits, or it no longer holds (a warmer room, say): search.
        ESP_LOGI(TAG, "The last run has no point that fits and holds, running the full search");
        xSemaphoreTake(lock, portMAX_DELAY);
        at.params.from_table = false;
        xSemaphoreGive(lock);
        full_search = true;
        if (ASIC_has_chip_frequency(GLOBAL_STATE)) set_chips(NULL);   // the search measures with all chips on the common frequency
    }

    if (at.params.quick) {
        // Quick re-tune: measure the current point, add a little voltage if the
        // chip is making errors, then fine-tune and confirm as usual.
        uint16_t f = (uint16_t) lroundf(nvs_config_get_float(NVS_CONFIG_ASIC_FREQUENCY));
        uint16_t v = nvs_config_get_u16(NVS_CONFIG_ASIC_VOLTAGE);
        if (f < freq_lo) f = freq_lo;
        if (f > freq_hi) f = freq_hi;
        if (v < mv_lo) v = mv_lo;
        if (v > mv_hi) v = mv_hi;
        ESP_LOGI(TAG, "Quick re-tune from %u MHz / %u mV", f, v);
        step_outcome_t outcome;
        int idx;
        bool raised = false;
        int raises = 0;
        for (int i = 0; i < 3 + OUTLIER_TRIES; i++) {
            memset(&chips_now, 0, sizeof(chips_now));
            chip_samples = per_chip ? &chips_now : NULL;
            bool going = extra_point(f, v, MEASURE_S, raised ? "more voltage" : "starting point", &idx, &outcome);
            chip_samples = NULL;
            if (!going) return;
            if (i == 0 && outcome == STEP_LIMIT && idx >= 0) {
                // The current settings are already over a limit, for instance after
                // the power limit was lowered: search from the bottom instead.
                ESP_LOGI(TAG, "Starting point is over a limit (%s), running the full search", at.results[idx].note);
                xSemaphoreTake(lock, portMAX_DELAY);
                at.params.quick = false;
                xSemaphoreGive(lock);
                full_search = true;
                if (ASIC_has_chip_frequency(GLOBAL_STATE)) set_chips(NULL);
                break;
            }
            if (outcome != STEP_OK || at.results[idx].error_pct <= target) break;
            if (per_chip && outlier_tries > 0) {
                int8_t steps[AUTOTUNE_MAX_CHIPS];
                memcpy(steps, chip_steps, sizeof(steps));
                if (slow_outliers(&chips_now, chip_count(), target, steps)) {
                    outlier_tries--;
                    set_chips(steps);
                    strlcpy(at.results[idx].note, "chips slowed", sizeof(at.results[idx].note));
                    continue;   // the same point again, without those chips' errors
                }
            }
            if (v + REFINE_STEP_MV > mv_hi || raises >= 2) break;
            v += REFINE_STEP_MV;
            raises++;
            raised = true;
        }
        if (at.params.quick) goto pick;
    }

    bool limit_hit = false;
    bool any_inside = false;   // some frequency got inside the error target
    uint16_t board_flo, board_fhi;
    options_range(asic->frequency_options, &board_flo, &board_fhi);

    while (freq <= freq_hi && !limit_hit) {
        int best_here = -1;
        float prev_err = -1;
        int flat = 0;
        bool inside = false;

        while (mv <= mv_hi) {
            // The rows that are left are for fine tuning, confirming and the chips
            autotune_result_t * r = at.result_count < COARSE_RESULTS ? add_result() : NULL;
            if (!r) {
                limit_hit = true;
                break;
            }

            memset(&chips_now, 0, sizeof(chips_now));
            chip_samples = per_chip ? &chips_now : NULL;
            step_outcome_t outcome = run_point(freq, mv, MEASURE_S, r);
            chip_samples = NULL;

            xSemaphoreTake(lock, portMAX_DELAY);
            at.result_count++;
            xSemaphoreGive(lock);

            if (outcome == STEP_STOP) {
                finish(STATE_STOPPED, "Stopped. Original settings restored.", true);
                return;
            }
            if (outcome == STEP_ABORT) {
                char msg[96];
                snprintf(msg, sizeof(msg), "Aborted: %s", r->note);
                finish(STATE_ABORTED, msg, restore_after(r->note));
                return;
            }
            if (outcome == STEP_LIMIT) {
                limit_hit = true;   // more voltage or frequency only runs hotter
                break;
            }

            // A few chips making the errors: slow those, instead of more voltage for all
            if (per_chip && r->error_pct > target && outlier_tries > 0) {
                int8_t steps[AUTOTUNE_MAX_CHIPS];
                memcpy(steps, chip_steps, sizeof(steps));
                if (slow_outliers(&chips_now, chip_count(), target, steps)) {
                    outlier_tries--;
                    set_chips(steps);
                    strlcpy(r->note, "chips slowed", sizeof(r->note));
                    continue;   // the same point again, without those chips' errors
                }
            }

            if (best_here < 0 || valid_hashrate(r) > valid_hashrate(&at.results[best_here])) {
                best_here = at.result_count - 1;
            }
            if (r->error_pct <= target) {
                inside = true;
                break;
            }
            // Twice in a row hardly fewer errors: once can be the noise of the measurement
            if (prev_err >= 0 && prev_err - r->error_pct < MIN_ERROR_IMPROVEMENT) {
                if (++flat >= 2) {
                    strlcpy(r->note, "more voltage stopped helping", sizeof(r->note));
                    break;
                }
            } else {
                flat = 0;
            }
            prev_err = r->error_pct;
            mv += mv_step;
        }

        if (best_here >= 0) mv = at.results[best_here].mv;
        if (mv > mv_hi || limit_hit) break;
        if (inside) {
            any_inside = true;
            if (below) break;   // the first frequency under the window that holds
            freq += freq_step;
            continue;
        }
        // No voltage brought this frequency inside the error target: a higher one won't
        // get there either. When that is the bottom of the window, the window starts
        // too fast for this chip: look under it, where it is only easier on the miner.
        if (any_inside || freq < board_flo + FREQUENCY_STEP_MHZ) break;
        below = true;
        freq -= FREQUENCY_STEP_MHZ;
        if (freq < freq_lo) freq_lo = freq;
    }
    range_end = !limit_hit && freq > freq_hi;

pick:
    // Pick the best point for the chosen profile, among those inside the error target.
    int best = pick_best(at.results, at.result_count, target, efficiency, rejected);
    if (best < 0) {
        finish(STATE_DONE, "No usable point found. Original settings restored.", true);
        return;
    }

    step_outcome_t outcome;
    int idx;

    // Refine: small steps around the best point.
    // (Refining stops by itself at the first limit or error.)
    {
        if (efficiency) {
            // A little less voltage at the same frequency
            for (int i = 1; i <= 2; i++) {
                uint16_t v = at.results[best].mv - REFINE_STEP_MV;
                if (v < mv_lo) break;
                if (!extra_point(at.results[best].freq, v, MEASURE_S, "fine tuning", &idx, &outcome)) return;
                int won = challenger(&idx, best, outcome);
                if (won < 0) return;
                if (!won) break;
                best = idx;
            }
        } else {
            // A little more frequency at the same voltage
            for (int i = 1; i <= REFINE_STEPS; i++) {
                uint16_t f = at.results[best].freq + REFINE_STEP_MHZ;
                if (f > freq_hi) break;
                if (!extra_point(f, at.results[best].mv, MEASURE_S, "fine tuning", &idx, &outcome)) return;
                int won = challenger(&idx, best, outcome);
                if (won < 0) return;
                if (!won) break;
                best = idx;
            }
        }
    }

    // Less voltage for more frequency draws about the same power. The search only
    // ever went up in both, so this is still untried. Worth the time where the power
    // is what stopped the search and the errors leave room: less voltage means more of them.
    if (full_search && !efficiency && at.results[best].power > at.params.max_power * 0.97f
        && at.results[best].error_pct <= target / 2) {
        const uint16_t base_freq = at.results[best].freq, base_mv = at.results[best].mv;
        for (int k = 1; k <= 2; k++) {
            if (base_mv < mv_lo + k * REFINE_STEP_MV) break;
            uint16_t v = base_mv - k * REFINE_STEP_MV;
            uint16_t f = trade_freq(base_freq, base_mv, v, freq_hi);
            int won = 0;
            // The estimate can come out just over the limit: then one step less
            for (int t = 0; t < 2 && f > base_freq && !won; t++, f -= REFINE_STEP_MHZ) {
                if (!extra_point(f, v, MEASURE_S, "less voltage", &idx, &outcome)) return;
                won = challenger(&idx, best, outcome);
                if (won < 0) return;
            }
            if (!won) break;
            best = idx;
        }
    }

    // Confirm the winner with a longer measurement before settling on it. A point
    // that doesn't hold is out, and the next best one gets its turn.
    static chip_samples_t confirmation;
    bool confirmed = false;
    for (int attempt = 0; attempt < 3 && best >= 0; attempt++) {
        memset(&confirmation, 0, sizeof(confirmation));
        set_message("Confirming the best point with a longer measurement");
        chip_samples = per_chip ? &confirmation : NULL;
        bool going = extra_point(at.results[best].freq, at.results[best].mv, CONFIRM_S, "confirmation", &idx, &outcome);
        chip_samples = NULL;
        if (!going) return;
        float most = usable(&at.results[best], target) ? target + CONFIRM_SLACK : at.results[best].error_pct + 1.0f;
        confirmed = idx >= 0 && outcome == STEP_OK && at.results[idx].ok && at.results[idx].error_pct <= most;
        if (confirmed) {
            best = idx;
            break;
        }
        // (a limit leaves its own note; idx is -1 when the result table was already full)
        if (idx >= 0 && outcome == STEP_OK) strlcpy(at.results[idx].note, "not confirmed", sizeof(at.results[idx].note));
        uint16_t f = at.results[best].freq, v = at.results[best].mv;
        for (int i = 0; i < at.result_count; i++) {
            if (at.results[i].freq == f && at.results[i].mv == v) rejected[i] = true;
        }
        best = pick_best(at.results, at.result_count, target, efficiency, rejected);
    }
    if (!confirmed) {
        finish(STATE_DONE, "No point held in the confirmation. Original settings restored.", true);
        return;
    }

    const autotune_result_t * b = &at.results[best];
    autotune_result_t with_chips = *b;   // what the miner gives with the chip steps that are kept
    if (per_chip && !tune_chips(b, freq_lo, freq_hi, &confirmation, &with_chips)) return;
    apply_point(b->freq, b->mv);
    b = &with_chips;

    char msg[96];
    // Limits set higher than the chip's own range can use: say so, or the run
    // looks as if it ignored them.
    range_end = range_end && b->freq + REFINE_STEPS * REFINE_STEP_MHZ > freq_hi;
    snprintf(msg, sizeof(msg), "Done. Applied %u MHz / %u mV (%.0f GH/s valid, %.1f J/TH).%s",
             b->freq, b->mv, valid_hashrate(b), joules_per_th(b),
             below ? " Found below your window." : range_end ? " The chip's range ends here." : "");
    {
        char note[116];
        int len = snprintf(note, sizeof(note), "Autotune: %u MHz / %u mV, %.0f GH/s valid, %.1f J/TH", b->freq, b->mv, valid_hashrate(b), joules_per_th(b));
        lottup_events_note_tuning(note);
        if (per_chip) {
            load_chips();
            len = snprintf(note, sizeof(note), "Autotune, chips in MHz:");
            for (int i = 0; i < chip_count() && len < (int) sizeof(note); i++) {
                len += snprintf(note + len, sizeof(note) - len, " %g", b->freq + chip_steps[i] * CHIP_STEP_MHZ);
            }
            lottup_events_note_tuning(note);
        }
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    at.best_index = best;
    xSemaphoreGive(lock);
    lottup_config_set_u16(KT_KEY_FREQ, b->freq);
    lottup_config_set_u16(KT_KEY_MV, b->mv);
    lottup_config_set_u16(KT_KEY_MV_TOP, at.params.mv_max ? mv_hi : 0);
    lottup_config_set_float(KT_KEY_TEMP, at.params.max_temp);
    lottup_config_set_float(KT_KEY_VR, at.params.max_vr_temp);
    lottup_config_set_float(KT_KEY_POWER, at.params.max_power);
    lottup_config_set_float(KT_KEY_ERR, at.params.error_target);
    if (full_search) save_table(best);   // a short run doesn't replace what the full search measured
    finish(STATE_DONE, msg, false);
}

// ---------------------------------------------------------------------------
// Keep tuned: small corrections between full runs, as the room warms up or
// cools down. Never goes above the point the last autotune run found.
// ---------------------------------------------------------------------------

#define KT_TICK_S          10
#define KT_EVALUATE_S      600     // decide every 10 minutes
#define KT_COOL_EVALS      6       // an hour of headroom before stepping back up
#define KT_EXTRA_MV        50      // never more than this above the tuned voltage

static struct {
    int ticks;
    int samples;
    double temp, vr, power, err, fan;
    int cool_evals;
    int high_err_evals;
    int calm_evals;                // checks in a row with few errors while the voltage is raised
    int volt_block;                // checks to wait before a raised voltage is taken back
    uint16_t last_freq, last_mv;   // what keep-tuned last saw or set
    char last_action[160];
    float current;                             // mA, summed over the window
    chip_samples_t chips;                      // each chip over the window
    uint8_t chip_bad[AUTOTUNE_MAX_CHIPS];      // evaluations in a row with many errors
} kt;

static void kt_reset_window(void)
{
    kt.ticks = kt.samples = 0;
    kt.temp = kt.vr = kt.power = kt.err = kt.fan = kt.current = 0;
    memset(&kt.chips, 0, sizeof(kt.chips));
}

// What Keep tuned did, a line per day for a week: how often it stepped in, and
// how much hashrate that cost against the tuned settings.
typedef struct {
    uint16_t day;        // days since 1970; 0 = empty
    uint16_t hot;        // steps down for heat or power
    uint16_t volt;       // voltage raises for errors
    uint16_t chip;       // single chips stepped down
    uint16_t evals;      // 10-minute checks
    uint32_t lost;       // sum over the checks of the hashrate given up, in 1/1000
} kt_day_t;

static kt_day_t kt_week[7];
static bool kt_week_loaded;

static float power_cap(void);

static void kt_week_load(void)
{
    if (kt_week_loaded) return;
    kt_week_loaded = true;
    char saved[200];
    if (!lottup_config_get_str(KT_KEY_WEEK, saved, sizeof(saved), "")) return;
    const char * p = saved;
    for (int i = 0; i < 7 && *p; i++) {
        unsigned day, hot, volt, chip, evals, lost;
        int used = 0;
        if (sscanf(p, "%u:%u:%u:%u:%u:%u%n", &day, &hot, &volt, &chip, &evals, &lost, &used) != 6) break;
        kt_week[i] = (kt_day_t) { (uint16_t) day, (uint16_t) hot, (uint16_t) volt, (uint16_t) chip, (uint16_t) evals, lost };
        p += used;
        if (*p == ';') p++;
    }
}

static void kt_week_save(void)
{
    char saved[200] = "";
    size_t len = 0;
    for (int i = 0; i < 7; i++) {
        const kt_day_t * d = &kt_week[i];
        len += snprintf(saved + len, sizeof(saved) - len, "%s%u:%u:%u:%u:%u:%u", i ? ";" : "", d->day, d->hot, d->volt, d->chip, d->evals, (unsigned) d->lost);
    }
    lottup_config_set_str(KT_KEY_WEEK, saved);
}

// Today's line, started fresh when it still holds the same weekday of last week.
static kt_day_t * kt_week_today(uint16_t day)
{
    kt_week_load();
    kt_day_t * d = &kt_week[day % 7];
    if (d->day != day) *d = (kt_day_t) { .day = day };
    return d;
}

// The last 7 days together. False when Keep tuned didn't run in them.
static bool kt_week_sum(uint16_t today, kt_day_t * sum)
{
    kt_week_load();
    *sum = (kt_day_t) { 0 };
    for (int i = 0; i < 7; i++) {
        const kt_day_t * d = &kt_week[i];
        if (!d->day || d->day > today || today - d->day >= 7) continue;
        sum->hot += d->hot;
        sum->volt += d->volt;
        sum->chip += d->chip;
        sum->evals += d->evals;
        sum->lost += d->lost;
    }
    return sum->evals > 0;
}

static uint16_t kt_today(void)
{
    time_t t = time(NULL);
    return t > 1600000000 ? (uint16_t) (t / 86400) : 0;
}

// One 10-minute check: what it did and how far below the tuned settings the miner runs.
static void kt_week_note(int hot, int volt, int chip, float lost_fraction)
{
    uint16_t day = kt_today();
    if (!day) return;   // no clock yet
    kt_day_t * d = kt_week_today(day);
    d->hot += hot;
    d->volt += volt;
    d->chip += chip;
    d->evals++;
    if (lost_fraction > 0) d->lost += (uint32_t) lroundf(lost_fraction * 1000);
    // Flash is written when something happened, and otherwise once an hour.
    if (hot || volt || chip || d->evals % 6 == 0) kt_week_save();
}

bool AUTOTUNE_keep_tuned_week(int * steps_down, int * voltage_raises, int * chip_steps, float * lost_percent)
{
    kt_day_t sum;
    uint16_t day = kt_today();
    if (!day || !kt_week_sum(day, &sum)) return false;
    *steps_down = sum.hot;
    *voltage_raises = sum.volt;
    *chip_steps = sum.chip;
    *lost_percent = sum.lost / 10.0f / sum.evals;
    return true;
}

// ---------------------------------------------------------------------------
// Boards with a frequency per chip. Two things happen here.
//
// 1. A chip far over the error target (twice it, for two checks) goes a step
//    down at once.
// 2. Otherwise Keep tuned tries: the chip with the most errors over the target
//    a step down, and, with the power that frees, the cleanest chip a step up.
//    It then measures, and keeps the change only when the chips together make
//    more valid hashes than before. A refused change is not tried again for
//    half a day. This is what finds each chip's own best frequency over time.
//
// A step is 6.25 MHz, about 0.9% of a chip's hashrate, so a step down pays
// when it takes more than that off the chip's errors.
// ---------------------------------------------------------------------------

#define KT_TRIAL_BEFORE   3        // checks of history before a trial: half an hour
#define KT_TRIAL_SETTLE   1        // checks to let the temperature settle after the change
#define KT_TRIAL_MEASURE  3        // checks to measure the result
#define KT_TRIAL_GAIN     0.003f   // kept when it adds this share of a chip's valid hashrate
#define KT_TRIAL_BLOCK    72       // checks (12 hours) before a refused direction is tried again
#define KT_TRIAL_CLEAN    3.0f     // clean enough to try faster: under the target divided by this
#define KT_POWER_ROOM_W   1.5f     // a step up on its own needs this much room under the power limit

static struct {
    chip_samples_t before[KT_TRIAL_BEFORE];   // the last checks, newest overwrites oldest
    int before_count;
    bool active;
    int8_t down, up;                 // the chips on trial, -1 for none
    uint8_t evals;
    chip_samples_t after;
    float error_down, error_up;      // error share before the trial
    uint32_t generation;             // of the chip steps, to notice somebody else changing them
    uint8_t block_down[AUTOTUNE_MAX_CHIPS];
    uint8_t block_up[AUTOTUNE_MAX_CHIPS];
} kc;

static float chip_error(const chip_samples_t * s, int chip)
{
    return s->hashrate[chip] > 0 ? (float) (s->errors[chip] / s->hashrate[chip]) : 0;
}

static float chip_error_before(int chip)
{
    chip_samples_t sum = { 0 };
    for (int i = 0; i < KT_TRIAL_BEFORE; i++) {
        sum.hashrate[chip] += kc.before[i].hashrate[chip];
        sum.errors[chip] += kc.before[i].errors[chip];
    }
    return chip_error(&sum, chip);
}

// Ends a trial without a verdict (a pause, new settings, the miner running
// hot): the steps go back to what they were, unless somebody else set them.
static void kt_chips_forget(void)
{
    if (kc.active && kc.generation == chip_generation) {
        int8_t steps[AUTOTUNE_MAX_CHIPS];
        load_chips();
        memcpy(steps, chip_steps, sizeof(steps));
        if (kc.down >= 0) steps[kc.down]++;
        if (kc.up >= 0) steps[kc.up]--;
        store_chips(steps, false);
    }
    kc.active = false;
    kc.before_count = 0;
}

static void kt_chips_say(const char * text, bool alert, bool diary)
{
    if (diary) lottup_events_note_tuning(text);
    snprintf(kt.last_action, sizeof(kt.last_action), "%s", text);
    ESP_LOGI(TAG, "Keep tuned: %s", kt.last_action);
    if (alert && lottup_alerts_autotune_enabled()) lottup_alerts_send(LOTTUP_ALERT_INFO, "Keep tuned", kt.last_action);
}

// The share of one chip's valid hashrate a trial won (or lost, when negative).
// A chip's hashrate follows its frequency; what counts is what is left after errors.
static float kt_trial_gain(float freq_mhz, const int8_t * steps, int down, int up, float before_down, float after_down, float before_up, float after_up)
{
    float gain = 0;
    if (down >= 0) {
        float now = freq_mhz + steps[down] * CHIP_STEP_MHZ, was = now + CHIP_STEP_MHZ;
        gain += (now * (1 - after_down) - was * (1 - before_down)) / was;
    }
    if (up >= 0) {
        float now = freq_mhz + steps[up] * CHIP_STEP_MHZ, was = now - CHIP_STEP_MHZ;
        gain += (now * (1 - after_up) - was * (1 - before_up)) / was;
    }
    return gain;
}

// Whether the power limit leaves room for a step up in voltage: power goes
// with the voltage squared, so on a large board a step costs several watts.
static bool kt_volt_room(float power, float max_power, uint16_t mv)
{
    return mv > 0 && power + power * 2.0f * VOLTAGE_STEP_MV / mv + 1.0f <= max_power;
}

// Returns true when single chips are the problem, so the common voltage is left alone.
static bool kt_tune_chips(const chip_samples_t * window, float target, bool headroom, float power_room, uint16_t freq, int * stepped_down)
{
    int count = chip_count();
    int8_t steps[AUTOTUNE_MAX_CHIPS];
    float error_pct[AUTOTUNE_MAX_CHIPS];
    char what[160] = "";
    size_t len = 0;
    load_chips();
    memcpy(steps, chip_steps, sizeof(steps));

    int bad = 0;
    for (int i = 0; i < count; i++) {
        error_pct[i] = chip_error(window, i) * 100;
        if (error_pct[i] > target * 2) bad++;
        if (kc.block_down[i]) kc.block_down[i]--;
        if (kc.block_up[i]) kc.block_up[i]--;
    }
    // More than half of the chips: that is the voltage or the heat, not the chips.
    bool single_chips = bad > 0 && bad * 2 <= count;

    // 1. Far over the target: down, without a trial
    bool stuck = false;
    for (int i = 0; i < count; i++) {
        if (single_chips && error_pct[i] > target * 2) {
            if (kt.chip_bad[i] < 200) kt.chip_bad[i]++;
            if (steps[i] <= -KT_CHIP_LOW_STEPS) {
                // At its lowest step and still many errors: this cannot be solved per chip
                stuck = true;
                if (kt.chip_bad[i] == 2) {
                    char text[160];
                    snprintf(text, sizeof(text), "Chip %d: %.1f%% errors at its lowest step (%g MHz). Run autotune again", i + 1, error_pct[i], freq + steps[i] * CHIP_STEP_MHZ);
                    kt_chips_say(text, true, true);
                }
            } else if (kt.chip_bad[i] >= 2) {
                kt.chip_bad[i] = 0;
                steps[i]--;
                (*stepped_down)++;
                if (len < sizeof(what)) len += snprintf(what + len, sizeof(what) - len, "%schip %d down to %g MHz (%.1f%% errors)", len ? ", " : "", i + 1, freq + steps[i] * CHIP_STEP_MHZ, error_pct[i]);
            }
        } else {
            kt.chip_bad[i] = 0;
        }
    }
    if (stuck) single_chips = false;   // the common voltage may act
    if (what[0]) {
        kc.active = false;       // whatever was on trial stays as it is
        kc.before_count = 0;
        store_chips(steps, false);
        what[0] = (char) toupper((unsigned char) what[0]);
        kt_chips_say(what, true, true);
        return single_chips;
    }

    // 2. A trial is running: wait, measure, judge
    if (kc.active) {
        if (kc.generation != chip_generation) {   // an autotune run or the owner set the chips
            kc.active = false;
            kc.before_count = 0;
            return single_chips;
        }
        if (++kc.evals > KT_TRIAL_SETTLE) {
            for (int i = 0; i < count; i++) {
                kc.after.hashrate[i] += window->hashrate[i];
                kc.after.errors[i] += window->errors[i];
            }
        }
        if (kc.evals < KT_TRIAL_SETTLE + KT_TRIAL_MEASURE) return single_chips;

        float after_down = kc.down >= 0 ? chip_error(&kc.after, kc.down) : 0, after_up = kc.up >= 0 ? chip_error(&kc.after, kc.up) : 0;
        float gain = kt_trial_gain(freq, steps, kc.down, kc.up, kc.error_down, after_down, kc.error_up, after_up);
        // A chip that reported nothing has no errors either: that is no result
        bool silent = (kc.down >= 0 && kc.after.hashrate[kc.down] <= 0) || (kc.up >= 0 && kc.after.hashrate[kc.up] <= 0);
        bool keep = !silent && gain >= KT_TRIAL_GAIN;
        char text[160] = "";
        len = 0;
        if (kc.down >= 0) {
            len += snprintf(text, sizeof(text), "Chip %d down to %g MHz (errors %.1f%% to %.1f%%)", kc.down + 1, freq + steps[kc.down] * CHIP_STEP_MHZ,
                            kc.error_down * 100, after_down * 100);
        }
        if (kc.up >= 0 && len < sizeof(text)) {
            len += snprintf(text + len, sizeof(text) - len, "%s %d up to %g MHz (errors %.1f%% to %.1f%%)", len ? ", chip" : "Chip", kc.up + 1,
                            freq + steps[kc.up] * CHIP_STEP_MHZ, kc.error_up * 100, after_up * 100);
        }
        if (len < sizeof(text)) snprintf(text + len, sizeof(text) - len, keep ? ": kept" : ": undone");
        if (keep) {
            store_chips(steps, true);   // from here on this is the tuned setting of the chips
        } else {
            if (kc.down >= 0) {
                steps[kc.down]++;
                kc.block_down[kc.down] = KT_TRIAL_BLOCK;
            }
            if (kc.up >= 0) {
                steps[kc.up]--;
                kc.block_up[kc.up] = KT_TRIAL_BLOCK;
            }
            store_chips(steps, false);
        }
        kt_chips_say(text, keep, true);
        kc.active = false;
        kc.before_count = 0;
        return single_chips;
    }

    // 3. Half an hour of history first
    kc.before[kc.before_count % KT_TRIAL_BEFORE] = *window;
    if (++kc.before_count < KT_TRIAL_BEFORE) return single_chips;

    // 4. Pick what to try: the worst chip over the target down, the cleanest chip up
    int down = -1, up = -1;
    float worst = target / 100, cleanest = target / 100 / KT_TRIAL_CLEAN;
    for (int i = 0; i < count; i++) {
        if (window->hashrate[i] <= 0) continue;
        float e = chip_error_before(i);
        if (e > worst && steps[i] > -CHIP_MAX_STEPS && !kc.block_down[i]) {
            worst = e;
            down = i;
        }
        if (e < cleanest && steps[i] < CHIP_MAX_STEPS && !kc.block_up[i] && headroom) {
            cleanest = e;
            up = i;
        }
    }
    // A step up alone needs power to spare; next to a step down it uses what that frees.
    if (down < 0 && power_room < KT_POWER_ROOM_W) up = -1;
    if (down < 0 && up < 0) return single_chips;

    kc.error_down = down >= 0 ? chip_error_before(down) : 0;
    kc.error_up = up >= 0 ? chip_error_before(up) : 0;
    if (down >= 0) steps[down]--;
    if (up >= 0) steps[up]++;
    store_chips(steps, false);
    kc.active = true;
    kc.down = (int8_t) down;
    kc.up = (int8_t) up;
    kc.evals = 0;
    memset(&kc.after, 0, sizeof(kc.after));
    kc.generation = chip_generation;

    char text[160];
    float f_down = down >= 0 ? freq + steps[down] * CHIP_STEP_MHZ : 0, f_up = up >= 0 ? freq + steps[up] * CHIP_STEP_MHZ : 0;
    if (down >= 0 && up >= 0) snprintf(text, sizeof(text), "Trying chip %d down to %g MHz and chip %d up to %g MHz", down + 1, f_down, up + 1, f_up);
    else if (down >= 0) snprintf(text, sizeof(text), "Trying chip %d down to %g MHz", down + 1, f_down);
    else snprintf(text, sizeof(text), "Trying chip %d up to %g MHz", up + 1, f_up);
    kt_chips_say(text, false, false);
    return single_chips;
}

static void kt_set(uint16_t freq, uint16_t mv, const char * why)
{
    apply_point(freq, mv);
    kt.last_freq = freq;
    kt.last_mv = mv;
    snprintf(kt.last_action, sizeof(kt.last_action), "%s: now %u MHz / %u mV", why, freq, mv);
    lottup_events_note_tuning(kt.last_action);
    ESP_LOGI(TAG, "Keep tuned: %s", kt.last_action);
    if (lottup_alerts_autotune_enabled()) lottup_alerts_send(LOTTUP_ALERT_INFO, "Keep tuned", kt.last_action);
}

static void keep_tuned_tick(void)
{
    if (!lottup_config_get_bool(KT_KEY_ON, false) || lottup_schedule_enabled() || lottup_quiet_active() || check_health()) {
        kt_chips_forget();
        kt_reset_window();
        kt.last_freq = 0;
        return;
    }

    uint16_t cur_freq = (uint16_t) lroundf(nvs_config_get_float(NVS_CONFIG_ASIC_FREQUENCY));
    uint16_t cur_mv = nvs_config_get_u16(NVS_CONFIG_ASIC_VOLTAGE);

    // A manual change becomes the new tuned point.
    if (kt.last_freq && (cur_freq != kt.last_freq || cur_mv != kt.last_mv)) {
        lottup_config_set_u16(KT_KEY_FREQ, cur_freq);
        lottup_config_set_u16(KT_KEY_MV, cur_mv);
        snprintf(kt.last_action, sizeof(kt.last_action), "Settings changed by hand, now keeping %u MHz / %u mV", cur_freq, cur_mv);
        kt_chips_forget();
        kt_reset_window();
    }
    kt.last_freq = cur_freq;
    kt.last_mv = cur_mv;

    PowerManagementModule * pm = &GLOBAL_STATE->POWER_MANAGEMENT_MODULE;
    kt.temp += fmaxf(pm->chip_temp_avg, pm->chip_temp2_avg);
    kt.vr += pm->vr_temp;
    kt.power += pm->power;
    kt.err += GLOBAL_STATE->SYSTEM_MODULE.error_percentage;
    kt.fan += pm->fan_perc;
    kt.current += pm->current;
    kt.samples++;
    bool per_chip = ASIC_has_chip_frequency(GLOBAL_STATE);
    if (per_chip) sample_chips(&kt.chips);
    if (++kt.ticks * KT_TICK_S < KT_EVALUATE_S) return;

    float temp = kt.temp / kt.samples, vr = kt.vr / kt.samples, power = kt.power / kt.samples, err = kt.err / kt.samples;
    float fan = kt.fan / kt.samples;
    float amps = kt.current / kt.samples / 1000.0f;
    chip_samples_t chips = kt.chips;
    kt_reset_window();

    float max_temp = lottup_config_get_float(KT_KEY_TEMP, 68);
    float max_vr = lottup_config_get_float(KT_KEY_VR, 80);
    // Without an autotune run there is no limit saved yet: use the board's default
    float max_power = fminf(lottup_config_get_float(KT_KEY_POWER, AUTOTUNE_default_max_power()), power_cap());
    float target = lottup_config_get_float(KT_KEY_ERR, 3);
    uint16_t tuned_freq = lottup_config_get_u16(KT_KEY_FREQ, cur_freq);
    uint16_t tuned_mv = lottup_config_get_u16(KT_KEY_MV, cur_mv);

    const AsicConfig * asic = &GLOBAL_STATE->DEVICE_CONFIG.family.asic;
    uint16_t freq_lo, freq_hi, mv_lo, mv_hi;
    options_range(asic->frequency_options, &freq_lo, &freq_hi);
    options_range(asic->voltage_options, &mv_lo, &mv_hi);
    // Keep tuned stays under the highest voltage of the run's window. Without a
    // window that is the standard range, or what was tuned beyond it.
    uint16_t top = lottup_config_get_u16(KT_KEY_MV_TOP, 0);
    if (!top) top = asic->autotune_voltage_max;
    if (top && top < mv_hi) mv_hi = top < tuned_mv ? tuned_mv : top;

    // The fan holds the ASIC near its target temperature, so temperature alone
    // says little: it's only "hot" past the limit, or near it with the fan
    // nearly flat out.
    char why[64];
    // How much hashrate the miner gives up right now against the tuned settings
    float lost = cur_freq < tuned_freq && tuned_freq ? 1.0f - (float) cur_freq / tuned_freq : 0;
    if (per_chip && cur_freq) {
        int8_t top[AUTOTUNE_MAX_CHIPS];
        chips_top(top);
        float below = 0;
        for (int i = 0; i < chip_count(); i++) below += top[i] > chip_steps[i] ? (top[i] - chip_steps[i]) * CHIP_STEP_MHZ : 0;
        if (chip_count()) lost += below / chip_count() / cur_freq;
    }
    // The regulator's current counts like heat: over the share the autotune keeps to, a step down
    float current_max = VCORE_get_iout_warn() * CURRENT_SHARE;
    bool much_current = current_max > 0 && amps > current_max;
    bool hot = temp > max_temp || vr > max_vr - 2 || over_power(power, max_power) || (temp > max_temp - 1 && fan > 95) || much_current;
    if (hot) {
        kt.cool_evals = 0;
        if (kc.active) {
            // A trial may be what tipped it over: undo that first, and look again in ten minutes
            kt_chips_forget();
            kt_week_note(0, 0, 0, lost);
            return;
        }
        kc.before_count = 0;
        if (cur_freq - FREQUENCY_STEP_MHZ >= freq_lo) {
            snprintf(why, sizeof(why), "Running hot (ASIC %.0f C, VR %.0f C, fan %.0f%%, %.1f W)", temp, vr, fan, power);
            kt_set(cur_freq - FREQUENCY_STEP_MHZ, cur_mv, why);
            kt_week_note(1, 0, 0, lost);
        } else {
            kt_week_note(0, 0, 0, lost);
        }
        return;
    }

    bool headroom = temp < max_temp - 1 && vr < max_vr - 8 && fan < 80 && power < max_power - 1
                    && (current_max <= 0 || amps < current_max * 0.95f);
    int chips_down = 0, volts_up = 0;
    bool single_chips = per_chip && kt_tune_chips(&chips, target, headroom, max_power - power, cur_freq, &chips_down);

    if (err > target * 2 && !single_chips) {
        if (++kt.high_err_evals >= 2 && cur_mv + VOLTAGE_STEP_MV <= mv_hi && cur_mv + VOLTAGE_STEP_MV <= tuned_mv + KT_EXTRA_MV
            && kt_volt_room(power, max_power, cur_mv)) {
            kt.high_err_evals = 0;
            kt.volt_block = KT_TRIAL_BLOCK;
            snprintf(why, sizeof(why), "ASIC errors up to %.1f%%", err);
            kt_set(cur_freq, cur_mv + VOLTAGE_STEP_MV, why);
            volts_up = 1;
        }
    } else {
        kt.high_err_evals = 0;
    }
    kt_week_note(0, volts_up, chips_down, lost);
    if (volts_up) {   // one change at a time
        kt.cool_evals = kt.calm_evals = 0;
        return;
    }

    // A raised voltage is taken back once the errors have been low for an hour,
    // and not within half a day of the raise: otherwise it would stay for good.
    if (kt.volt_block) kt.volt_block--;
    if (cur_mv > tuned_mv && err < target / 2 && !kt.volt_block && !kc.active) {
        if (++kt.calm_evals >= KT_COOL_EVALS) {
            kt.calm_evals = 0;
            uint16_t v = cur_mv - VOLTAGE_STEP_MV < tuned_mv ? tuned_mv : cur_mv - VOLTAGE_STEP_MV;
            kt_set(cur_freq, v, "Few errors again");
            return;
        }
    } else {
        kt.calm_evals = 0;
    }

    if (cur_freq < tuned_freq && headroom) {
        if (++kt.cool_evals >= KT_COOL_EVALS) {
            kt.cool_evals = 0;
            uint16_t f = cur_freq + FREQUENCY_STEP_MHZ;
            if (f > tuned_freq) f = tuned_freq;
            kt_set(f, cur_mv, "Cooler again");
        }
    } else {
        kt.cool_evals = 0;
    }
}

void AUTOTUNE_set_keep_tuned(bool enabled)
{
    if (enabled && !lottup_config_get_u16(KT_KEY_FREQ, 0)) {
        // No autotune run yet: keep the current settings as the tuned point.
        lottup_config_set_u16(KT_KEY_FREQ, (uint16_t) lroundf(nvs_config_get_float(NVS_CONFIG_ASIC_FREQUENCY)));
        lottup_config_set_u16(KT_KEY_MV, nvs_config_get_u16(NVS_CONFIG_ASIC_VOLTAGE));
    }
    lottup_config_set_bool(KT_KEY_ON, enabled);
    kt_reset_window();
    kt.last_freq = 0;
    snprintf(kt.last_action, sizeof(kt.last_action), enabled ? "Watching" : "Off");
}

static void keep_tuned_json(cJSON * root)
{
    cJSON * k = cJSON_AddObjectToObject(root, "keepTuned");
    cJSON_AddBoolToObject(k, "enabled", lottup_config_get_bool(KT_KEY_ON, false));
    cJSON_AddBoolToObject(k, "pausedBySchedule", lottup_schedule_enabled());
    cJSON_AddBoolToObject(k, "pausedByQuiet", lottup_quiet_active());
    cJSON_AddNumberToObject(k, "tunedFrequency", lottup_config_get_u16(KT_KEY_FREQ, 0));
    cJSON_AddNumberToObject(k, "tunedVoltage", lottup_config_get_u16(KT_KEY_MV, 0));
    cJSON_AddStringToObject(k, "lastAction", kt.last_action);
    cJSON_AddNumberToObject(k, "errorTarget", lottup_config_get_float(KT_KEY_ERR, 3));
    int hot, volt, chip;
    float lost;
    if (AUTOTUNE_keep_tuned_week(&hot, &volt, &chip, &lost)) {
        cJSON * w = cJSON_AddObjectToObject(k, "week");
        cJSON_AddNumberToObject(w, "stepsDown", hot);
        cJSON_AddNumberToObject(w, "voltageRaises", volt);
        cJSON_AddNumberToObject(w, "chipSteps", chip);
        cJSON_AddNumberToObject(w, "lostPercent", lost);
    }
}

void AUTOTUNE_task(void * pvParameters)
{
    if (!lock) lock = xSemaphoreCreateMutex();
    GLOBAL_STATE = (GlobalState *) pvParameters;
    task_handle = xTaskGetCurrentTaskHandle();

    while (1) {
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(KT_TICK_S * 1000))) {
            stop_requested = false;
            run();
            kt_reset_window();
            kt.last_freq = 0;
            kc.active = false;      // the run set the chips itself
            kc.before_count = 0;
        } else {
            keep_tuned_tick();
        }
    }
}

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

// The most the board may draw: what the board allows, and less when the owner
// entered a power supply that can't give that much.
static float power_cap(void)
{
    float cap = GLOBAL_STATE ? GLOBAL_STATE->DEVICE_CONFIG.family.max_power : 0;
    float supply = lottup_health_power_cap();
    if (supply > 0 && supply < cap) cap = supply;
    return fmaxf(cap, LIMIT_POWER_MIN);
}

esp_err_t AUTOTUNE_start(const autotune_params_t * params)
{
    if (!lock) lock = xSemaphoreCreateMutex();
    if (!task_handle || !GLOBAL_STATE) return ESP_ERR_INVALID_STATE;
    if (AUTOTUNE_is_running()) return ESP_ERR_INVALID_STATE;
    if (check_health()) return ESP_ERR_INVALID_STATE;
    if (GLOBAL_STATE->SELF_TEST_MODULE.is_active) return ESP_ERR_INVALID_STATE;

    float board_power = GLOBAL_STATE->DEVICE_CONFIG.family.max_power;
    if (params->max_temp < LIMIT_TEMP_MIN || params->max_temp > LIMIT_TEMP_MAX
        || params->max_vr_temp < LIMIT_VR_TEMP_MIN || params->max_vr_temp > LIMIT_VR_TEMP_MAX
        || params->max_power < LIMIT_POWER_MIN || params->max_power > board_power
        || params->error_target < LIMIT_ERROR_MIN || params->error_target > LIMIT_ERROR_MAX) {
        return ESP_ERR_INVALID_ARG;
    }
    if (has_window(params)) {
        // A window outside what the board allows, or upside down, is refused, not bent into shape
        uint16_t flo, fhi, vlo, vhi, wflo, wfhi, wvlo, wvhi;
        options_range(GLOBAL_STATE->DEVICE_CONFIG.family.asic.frequency_options, &flo, &fhi);
        options_range(GLOBAL_STATE->DEVICE_CONFIG.family.asic.voltage_options, &vlo, &vhi);
        search_range(params, &wflo, &wfhi, &wvlo, &wvhi);
        if ((params->freq_min && (params->freq_min < flo || params->freq_min > fhi))
            || (params->freq_max && (params->freq_max < flo || params->freq_max > fhi))
            || (params->mv_min && (params->mv_min < vlo || params->mv_min > vhi))
            || (params->mv_max && (params->mv_max < vlo || params->mv_max > vhi))
            || wflo > wfhi || wvlo > wvhi) {
            return ESP_ERR_INVALID_ARG;
        }
    }

    xSemaphoreTake(lock, portMAX_DELAY);
    memset(&at, 0, sizeof(at));
    at.params = *params;
    at.params.max_power = clampf(params->max_power, LIMIT_POWER_MIN, power_cap());
    at.orig_freq = (uint16_t) lroundf(nvs_config_get_float(NVS_CONFIG_ASIC_FREQUENCY));
    at.orig_mv = nvs_config_get_u16(NVS_CONFIG_ASIC_VOLTAGE);
    at.best_index = -1;
    load_chips();
    memcpy(at.orig_chips, chip_steps, sizeof(at.orig_chips));
    at.started_us = esp_timer_get_time();
    at.state = STATE_RUNNING;
    strlcpy(at.message, "Starting", sizeof(at.message));
    xSemaphoreGive(lock);

    // If the miner restarts mid-run, AUTOTUNE_recover_after_reboot() puts
    // these back instead of booting on a test point.
    nvs_config_set_u16(NVS_CONFIG_AUTOTUNE_ORIG_FREQ, at.orig_freq);
    nvs_config_set_u16(NVS_CONFIG_AUTOTUNE_ORIG_MV, at.orig_mv);
    nvs_config_set_bool(NVS_CONFIG_AUTOTUNE_ACTIVE, true);

    // The search measures with all chips on the common frequency. The short
    // runs start from the settings of now, and the chips' steps belong to those.
    if (ASIC_has_chip_frequency(GLOBAL_STATE) && !params->quick && !params->from_table) set_chips(NULL);

    xTaskNotifyGive(task_handle);
    return ESP_OK;
}

esp_err_t AUTOTUNE_start_again(bool quick, autotune_params_t * used)
{
    autotune_params_t params = {
        .profile = AUTOTUNE_PROFILE_MAX_HASHRATE,
        .max_temp = clampf(lottup_config_get_float(KT_KEY_TEMP, 68), LIMIT_TEMP_MIN, LIMIT_TEMP_MAX),
        .max_vr_temp = clampf(lottup_config_get_float(KT_KEY_VR, 80), LIMIT_VR_TEMP_MIN, LIMIT_VR_TEMP_MAX),
        .max_power = clampf(lottup_config_get_float(KT_KEY_POWER, AUTOTUNE_default_max_power()), LIMIT_POWER_MIN, power_cap()),
        .error_target = clampf(lottup_config_get_float(KT_KEY_ERR, 3), LIMIT_ERROR_MIN, LIMIT_ERROR_MAX),
        .quick = quick,
        .per_chip = true,
    };
    if (used) *used = params;
    return AUTOTUNE_start(&params);
}

void AUTOTUNE_message(char * buf, size_t len)
{
    if (!lock) lock = xSemaphoreCreateMutex();
    xSemaphoreTake(lock, portMAX_DELAY);
    strlcpy(buf, at.message, len);
    xSemaphoreGive(lock);
}

void AUTOTUNE_recover_after_reboot(void)
{
    if (!nvs_config_get_bool(NVS_CONFIG_AUTOTUNE_ACTIVE)) return;

    uint16_t freq = nvs_config_get_u16(NVS_CONFIG_AUTOTUNE_ORIG_FREQ);
    uint16_t mv = nvs_config_get_u16(NVS_CONFIG_AUTOTUNE_ORIG_MV);
    if (freq > 0 && mv > 0) {
        apply_point(freq, mv);
    }
    nvs_config_set_bool(NVS_CONFIG_AUTOTUNE_ACTIVE, false);

    at.state = STATE_ABORTED;
    at.orig_freq = freq;
    at.orig_mv = mv;
    at.best_index = -1;
    snprintf(at.message, sizeof(at.message),
             "The miner restarted during a run. Restored %u MHz / %u mV.", freq, mv);
    ESP_LOGW(TAG, "%s", at.message);
}

void AUTOTUNE_stop(void)
{
    if (AUTOTUNE_is_running()) stop_requested = true;
}

bool AUTOTUNE_is_running(void)
{
    return at.state == STATE_RUNNING;
}

float AUTOTUNE_default_max_power(void)
{
    if (!GLOBAL_STATE) return 25;
    const FamilyConfig * family = &GLOBAL_STATE->DEVICE_CONFIG.family;
    if (GLOBAL_STATE->DEVICE_CONFIG.TPS53667) {
        // Depends on the power supply: the limit of the last finished run, or a careful start
        return clampf(lottup_config_get_float(KT_KEY_POWER, 160), LIMIT_POWER_MIN, family->max_power);
    }
    // 5 V boards: what the usual power supply can do. 12 V boards: 90% of the board's limit.
    return family->nominal_voltage > 5 ? roundf(family->max_power * 0.9f) : 25;
}

static const char * state_name(autotune_state_t s)
{
    switch (s) {
        case STATE_RUNNING: return "running";
        case STATE_DONE:    return "done";
        case STATE_STOPPED: return "stopped";
        case STATE_ABORTED: return "aborted";
        default:            return "idle";
    }
}

static cJSON * result_json(const autotune_result_t * r, bool applied)
{
    cJSON * item = cJSON_CreateObject();
    cJSON_AddNumberToObject(item, "frequency", r->freq);
    cJSON_AddNumberToObject(item, "voltage", r->mv);
    cJSON_AddBoolToObject(item, "ok", r->ok);
    if (r->ok) {
        cJSON_AddNumberToObject(item, "hashrate", r->hashrate);
        cJSON_AddNumberToObject(item, "errorPercentage", r->error_pct);
        cJSON_AddNumberToObject(item, "validHashrate", valid_hashrate(r));
        cJSON_AddNumberToObject(item, "power", r->power);
        cJSON_AddNumberToObject(item, "joulesPerTh", joules_per_th(r));
        cJSON_AddNumberToObject(item, "temp", r->temp);
        cJSON_AddNumberToObject(item, "vrTemp", r->vr_temp);
    }
    if (r->note[0]) cJSON_AddStringToObject(item, "note", r->note);
    cJSON_AddBoolToObject(item, "applied", applied);
    return item;
}

cJSON * AUTOTUNE_status_json(void)
{
    if (!lock) lock = xSemaphoreCreateMutex();

    cJSON * root = cJSON_CreateObject();
    if (!root) return NULL;

    xSemaphoreTake(lock, portMAX_DELAY);

    cJSON_AddStringToObject(root, "state", state_name(at.state));
    cJSON_AddStringToObject(root, "message", at.message);
    cJSON_AddNumberToObject(root, "defaultMaxPower", fminf(AUTOTUNE_default_max_power(), power_cap()));
    cJSON_AddNumberToObject(root, "maxPowerLimit", power_cap());
    cJSON_AddNumberToObject(root, "powerSupplyCap", lottup_health_power_cap());
    {
        // What the board allows, and where a run without a window stops
        autotune_params_t none = {0};
        const AsicConfig * asic = &GLOBAL_STATE->DEVICE_CONFIG.family.asic;
        uint16_t flo, fhi, vlo, vhi, sflo, sfhi, svlo, svhi;
        options_range(asic->frequency_options, &flo, &fhi);
        options_range(asic->voltage_options, &vlo, &vhi);
        search_range(&none, &sflo, &sfhi, &svlo, &svhi);
        cJSON_AddStringToObject(root, "board", GLOBAL_STATE->DEVICE_CONFIG.family.name);
        cJSON * range = cJSON_AddObjectToObject(root, "range");
        cJSON_AddNumberToObject(range, "minFrequency", flo);
        cJSON_AddNumberToObject(range, "maxFrequency", fhi);
        cJSON_AddNumberToObject(range, "minVoltage", vlo);
        cJSON_AddNumberToObject(range, "maxVoltage", vhi);
        cJSON_AddNumberToObject(range, "standardMaxFrequency", sfhi);
        cJSON_AddNumberToObject(range, "standardMaxVoltage", svhi);
    }
    if (GLOBAL_STATE && ASIC_has_chip_frequency(GLOBAL_STATE)) {
        float offsets[AUTOTUNE_MAX_CHIPS];
        AUTOTUNE_chip_offsets(offsets, AUTOTUNE_MAX_CHIPS);
        cJSON * chips = cJSON_AddArrayToObject(root, "chipOffsets");
        for (int i = 0; i < chip_count(); i++) {
            cJSON_AddItemToArray(chips, cJSON_CreateNumber(offsets[i]));
        }
    }

    if (at.state != STATE_IDLE) {
        cJSON_AddStringToObject(root, "profile", at.params.profile == AUTOTUNE_PROFILE_EFFICIENCY ? "efficiency" : "max");
        cJSON_AddStringToObject(root, "mode", at.params.quick ? "quick" : at.params.from_table ? "saved" : "full");
        cJSON_AddNumberToObject(root, "maxTemp", at.params.max_temp);
        cJSON_AddNumberToObject(root, "maxVrTemp", at.params.max_vr_temp);
        cJSON_AddNumberToObject(root, "maxPower", at.params.max_power);
        cJSON_AddNumberToObject(root, "errorTarget", at.params.error_target);
        if (has_window(&at.params)) {
            uint16_t flo, fhi, vlo, vhi;
            search_range(&at.params, &flo, &fhi, &vlo, &vhi);
            cJSON * w = cJSON_AddObjectToObject(root, "window");
            cJSON_AddNumberToObject(w, "minFrequency", flo);
            cJSON_AddNumberToObject(w, "maxFrequency", fhi);
            cJSON_AddNumberToObject(w, "minVoltage", vlo);
            cJSON_AddNumberToObject(w, "maxVoltage", vhi);
        }
        cJSON_AddNumberToObject(root, "originalFrequency", at.orig_freq);
        cJSON_AddNumberToObject(root, "originalVoltage", at.orig_mv);
        cJSON_AddNumberToObject(root, "elapsedSeconds", (double) ((esp_timer_get_time() - at.started_us) / 1000000));
    }

    if (at.state == STATE_RUNNING) {
        cJSON_AddNumberToObject(root, "frequency", at.cur_freq);
        cJSON_AddNumberToObject(root, "voltage", at.cur_mv);
        if (at.phase) {
            cJSON_AddStringToObject(root, "phase", at.phase);
            int64_t left = (at.phase_end_us - esp_timer_get_time()) / 1000000;
            cJSON_AddNumberToObject(root, "phaseSecondsLeft", left > 0 ? (double) left : 0);
        }
    }

    // The last full run: always when it was, and its table while this miner has
    // nothing newer to show (after a restart).
    const saved_table_t * table = load_table();
    if (table) {
        cJSON * last = cJSON_AddObjectToObject(root, "lastRun");
        cJSON_AddNumberToObject(last, "time", (double) table->at);
        cJSON_AddStringToObject(last, "profile", table->profile == AUTOTUNE_PROFILE_EFFICIENCY ? "efficiency" : "max");
        cJSON_AddNumberToObject(last, "maxPower", table->max_power);
        if (at.result_count == 0) {
            cJSON * rows = cJSON_AddArrayToObject(last, "results");
            for (int i = 0; i < table->count; i++) cJSON_AddItemToArray(rows, result_json(&table->rows[i], i == table->best));
        }
    }

    cJSON * results = cJSON_AddArrayToObject(root, "results");
    for (int i = 0; i < at.result_count; i++) {
        cJSON_AddItemToArray(results, result_json(&at.results[i], i == at.best_index));
    }

    xSemaphoreGive(lock);
    keep_tuned_json(root);
    return root;
}
