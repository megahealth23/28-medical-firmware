#ifndef  __STATE_MODULE_DEF_H__
#define  __STATE_MODULE_DEF_H__
#include "sdk_errors.h"

#define STATE_MODULE_SUCCESS                (NRF_SUCCESS)
#define STATE_MODULE_STATE_INVALID          (NRF_SUCCESS+1)
#define STATE_MODULE_ACC_FAILED             (NRF_SUCCESS+2)
#define STATE_MODULE_AFE_FAILED             (NRF_SUCCESS+3)
#define STATE_MODULE_HW_CHECK_FAILED        (NRF_SUCCESS+4)
#define STATE_MODULE_FLASH_FULL             (NRF_SUCCESS+5)
#define STATE_MODULE_TEMP_FAILED            (NRF_SUCCESS+6)
#define STATE_MODULE_STRESS_START_FAILED    (NRF_SUCCESS+7)
#define STATE_MODULE_EXT_FLASH_ERROR        (NRF_SUCCESS+8)

// Mode numbers are part of the BLE protocol.
typedef enum {
    e_IDLE  = 0,
    e_LP    = 1,
    e_CHARG = 2,
    e_PS    = 4,
    e_DAILY = 7,
} E_STATE_MODULE;

#define NORMAL_NOTIFY_LEN   20

#define DAILY_MARK_PERIOD  (10*60)// (10*60) //seconds


#define AUTO_SLEEP_CHECK_PERIOD     (2*60+30)
#define DAILY_MARK_MAX_DURATION     (60)
#define MAX_SLEEP_DURATION          (12*60*60)


#endif
