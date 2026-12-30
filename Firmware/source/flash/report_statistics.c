#include "report_statistics.h"
#include "inner_flash_ram.h"
#include "ring_battery.h"
#include "nrf_log.h"
#include <string.h>

#define WINDOW_SECONDS 60u//600u

extern NIRAM_t NIramCfg;
static ST_REPORT_STATISTICS *const stats = &NIramCfg.report_statistics;
static uint8_t current_mode;
static bool wearing;

static void reset_window(uint32_t window){
    memset(stats, 0, sizeof(*stats));
    stats->window_id = window;
}

void report_statistics_init(uint32_t now){
    if (stats->window_id != now / WINDOW_SECONDS)
        reset_window(now / WINDOW_SECONDS);
    current_mode = 0;
    wearing = false;
}

static void add(ST_REPORT_METRIC *m, uint16_t value){
    if (m->count == UINT16_MAX)
        return;
    if (!m->count || value < m->min)
        m->min = value;
    if (value > m->max)
        m->max = value;
    m->sum += value;
    ++m->count;
}

static uint16_t average(const ST_REPORT_METRIC *m){
    return m->count ? (m->sum + m->count / 2u) / m->count : 0;
}

static void save(ST_REPORT_DATA *entry){
    entry->mode = current_mode;
    entry->battery = get_batt_vol_percent();
    ret_code_t ret = report_append(entry);
    if (ret != FDS_SUCCESS)
        NRF_LOG_WARNING("Report append failed: %u", ret);
}

void report_statistics_poll(uint32_t now){
    uint32_t window = now / WINDOW_SECONDS;
    if (window == stats->window_id)
        return;
    // Do not synthesize empty windows across a clock correction.
    if (current_mode && window == stats->window_id + 1u){
        ST_REPORT_DATA entry = {0};
        entry.timestamp = window * WINDOW_SECONDS;
        entry.type = REPORT_TYPE_STATISTICS;
        entry.ps_seconds = stats->ps_seconds;
        entry.offhand_seconds = stats->offhand_seconds;
#define COPY_METRIC(name) do { \
    entry.name##_avg = average(&stats->name); \
    entry.name##_min = stats->name.min; \
    entry.name##_max = stats->name.max; \
} while (0)
        COPY_METRIC(hr);
        COPY_METRIC(spo2);
        COPY_METRIC(temp);
        COPY_METRIC(breathrate);
        COPY_METRIC(acc);
        COPY_METRIC(sbp);
        COPY_METRIC(dbp);
#undef COPY_METRIC
        save(&entry);
    }
    reset_window(window);
}

void report_statistics_mode(uint32_t now, uint8_t mode){
    //report_statistics_poll(now);
    if (mode == current_mode)
        return;
    current_mode = mode;
    wearing = false;
    ST_REPORT_DATA entry = {0};
    entry.type = REPORT_TYPE_MODE_CHANGE;
    entry.timestamp = now;
    save(&entry);
}

void report_statistics_second(bool offhand){
    wearing = current_mode == e_PS && !offhand;
    if (current_mode == e_PS && stats->ps_seconds < WINDOW_SECONDS){
        ++stats->ps_seconds;
        if (offhand)
            ++stats->offhand_seconds;
    }
}

void report_statistics_acc(uint16_t value){
    if (current_mode == e_PS)
        add(&stats->acc, value);
}

void report_statistics_optical(uint8_t hr, uint8_t spo2, uint8_t breathrate){
    if (current_mode != e_PS)
        return;
    if (hr)
        add(&stats->hr, hr);
    if (spo2)
        add(&stats->spo2, spo2);
    if (breathrate)
        add(&stats->breathrate, breathrate);
}

void report_statistics_temp(uint8_t value){
    if (wearing && value)
        add(&stats->temp, value);
}

void report_statistics_update_bp(uint8_t sbp, uint8_t dbp){
    if (wearing && sbp && dbp){
        add(&stats->sbp, sbp);
        add(&stats->dbp, dbp);
    }
}
