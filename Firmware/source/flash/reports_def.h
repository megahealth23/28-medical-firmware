#ifndef __REPORTS_DEF_H__
#define __REPORTS_DEF_H__
#include "fds.h"

#pragma pack(1)
typedef enum e_report_end_type{
    e_report_end_by_timer,
    e_report_end_by_auto,
    e_report_end_by_user,
    e_report_end_by_over_time,
    e_report_end_by_over_flow,
    e_report_end_by_reset,
    e_report_end_by_charging,
    e_report_end_by_low_power,
    e_report_end_by_fault,
} E_REPORT_END_TYPE;

enum
{
    REPORT_ERR_ID_FULL = FDS_ERR_INTERNAL+1, 
    REPORT_ERR_FALSH_FULL, 
    REPORT_ERR_ID_INVALID,
    REPORT_ERR_KEY_INVALID,
    REPORT_ERR_DATA_NULL,
    REPORT_ERR_IN_READ_PROC,
};
#pragma pack()

#define INVALID_REPORT_ID           0
#define INVALID_STEP                0
#define REPORT_FILE_ID              1u
#define REPORT_RECORD_VERSION       2u
#define REPORT_RECORD_MAX_LEN       512u
#define REPORT_DATA_MAX_COUNT       13u
#define REPORT_KEY_MAX              0xBFFFu
#define REPORT_TYPE_STATISTICS      0u
#define REPORT_TYPE_MODE_CHANGE     1u

#pragma pack(1)
// Shared little-endian BLE and FDS layout.
typedef struct {
    uint32_t timestamp; // UTC end time or mode entry time
    uint8_t type, mode, battery, reserved0;
    uint16_t ps_seconds, offhand_seconds, steps;
    uint8_t hr_avg, hr_max, hr_min;
    uint8_t spo2_avg, spo2_max, spo2_min; // 37 + value / 4
    uint8_t temp_avg, temp_max, temp_min; // 20 + value / 10
    uint8_t breathrate_avg, breathrate_max, breathrate_min; // breaths/min
    uint16_t acc_avg, acc_max, acc_min;
    uint8_t sbp_avg, sbp_max, sbp_min;
    uint8_t dbp_avg, dbp_max, dbp_min;
} ST_REPORT_DATA;

typedef struct {
    uint16_t version, count;
    uint32_t reserved;
    ST_REPORT_DATA data[REPORT_DATA_MAX_COUNT];
    uint16_t padding; // Room for word alignment when all 13 entries are present.
} ST_REPORT_RECORD;
#pragma pack()

_Static_assert(sizeof(ST_REPORT_DATA) == 38, "Report sample layout changed");
_Static_assert(sizeof(ST_REPORT_RECORD) == 504, "FDS block layout changed");

typedef struct {
    uint32_t sum;
    uint16_t count, min, max;
} ST_REPORT_METRIC;

typedef struct {
    uint32_t window_id;
    uint16_t ps_seconds, offhand_seconds;
    ST_REPORT_METRIC hr, spo2, temp, breathrate, acc, sbp, dbp;
} ST_REPORT_STATISTICS;

#endif
