#include "state_module.h"
#include "../fpu_trace.h"
#include "ring_afe.h"
#include "nrf_log.h"
#include "ble_ring.h"
#include "protocol.h"
#include "ble_service.h"
#include "inner_flash_ram.h"
#include "ring_startup.h"
#include "DataProcSPO2.h"
#include "report_statistics.h"

#ifdef PS_BP_EXPERIMENT
#include "../algorithm/bp/mega_bp_step_trimmed.h"

#define PS_BP_SAMPLE_RATE_HZ 100
static bp_calibration_t ps_bp_reference;
static uint8_t ps_bp_slot;

static bool ps_bp_reset_pending;
static bool ps_bp_pending;
static volatile struct {
    uint8_t sbp;
    uint8_t dbp;
    boolean_T need_calibration;
} ps_bp_probe;

static uint8_t ps_bp_local_slot(void)
{
    UTCTimeStruct local;
    UTC_convertUTCTime_1(&local, UTC_getClock(), NIramCfg.auto_sleep_timezone_hour,
                         NIramCfg.auto_sleep_timezone_min);
    return (local.hour >= 10 && local.hour < 22) ? 0 : 1;
}

static void ps_bp_restart(uint8_t slot)
{
    ps_bp_slot = slot;
    ps_bp_reference = bp_calibration_get(slot);
    mega_bp_step_trimmed_initialize();
    ps_bp_reset_pending = true;
    ps_bp_pending = false;
    ps_bp_probe.sbp = 0;
    ps_bp_probe.dbp = 0;
    ps_bp_probe.need_calibration = false;
    NRF_LOG_INFO("BP restart slot=%u", slot);
}

void ps_bp_refresh(uint8_t updated_slot)
{
    uint8_t slot = ps_bp_local_slot();
    if (slot != ps_bp_slot || slot == updated_slot)
        ps_bp_restart(slot);
}

static void ps_bp_process_fifo(const struct afe4900_sensor_data *frames, int16_t count)
{
    uint8_t sbp = 0;
    uint8_t dbp = 0;
    boolean_T need_calibration = false;

    for (int16_t i = 0; i < count; ++i) {
        int32_t green = frames[i].phase3 - frames[i].phase4;
        mega_bp_step_trimmed(green, 0, 0, 0, ps_bp_reference.sbp, ps_bp_reference.dbp,
                             false, PS_BP_SAMPLE_RATE_HZ, ps_bp_reset_pending,
                             &sbp, &dbp, &need_calibration);
        FPU_TRACE("BP output", green);
        ps_bp_reset_pending = false;
        ps_bp_probe.need_calibration |= need_calibration;
    }

    ps_bp_probe.sbp = sbp;
    ps_bp_probe.dbp = dbp;
    // Keep only the latest FIFO result until the next system tick.
    ps_bp_pending = !g_afe.offhand_flg && sbp != 0 && dbp != 0;

    printf("sbp: %d --- dbp: %d\n", sbp, dbp);
}
#endif

#define PS_TEMP_PERIOD (60)
extern NIRAM_t NIramCfg;

//heart process
extern uint16_t g_rr_mean;
extern int HistHrsavepos;

extern uint16_t g_HrRRNum[HR_ALG_RR_NUM];
extern uint8_t g_HrRRCnt;
extern int pre_data_len;

extern AlgProc_Para AlgPara;

// The algorithm publishes test_accval only at the end of a valid ACC window.
// Error samples advance the counter but leave the previous result unchanged.
static void ps_acc_processed(const acc_axis *sample){
    if (sample->x == acc_error_data2 && sample->y == acc_error_data2 && sample->z == acc_error_data2)
        return;
    if (length_accval > 0 && accdata.accstfp % length_accval == 0 && test_accval >= 0)
        report_statistics_acc(test_accval > UINT16_MAX ? UINT16_MAX : (uint16_t)test_accval);
}

ret_code_t PS_init(){
    NIramCfg.cur_module = e_PS;
    ret_code_t ret = base_module_init();
    if(ret != STATE_MODULE_SUCCESS)
        return ret;
                  
    PPG_board_power_on();
    bool r;


    r = acc_start(IMU_SPO2);
    if (r == false) {
        NRF_LOG_INFO("ACC START FAILED. \n");
        return STATE_MODULE_ACC_FAILED;
    }
    acc_clear_fifo();

    r = afe_start(RING_AFE_SPO2_MODE);
    if (r == false){
        NRF_LOG_INFO("AFE START FAILED. \n");
        return STATE_MODULE_AFE_FAILED;
    }

    r = afe_start(RING_AFE_HRV_ON_MODE);
    if (r == false){
        NRF_LOG_INFO("AFE HRV START FAILED. \n");
        return STATE_MODULE_AFE_FAILED;
    }

    //start temperature
    r = tmp_start(RING_TMP_ONE_SHOT_MODE, RING_INSIDE_TMP117);
    if (r == false){
        NRF_LOG_INFO("TEMPERATURE START FAILED. \n");
        return STATE_MODULE_TEMP_FAILED;
    }

    g_rr_mean = 0;
    HistHrsavepos = 0;
    pre_data_len = 0;
    
    memset(g_HrRRNum,0,HR_ALG_RR_NUM*sizeof(uint16_t));
    g_HrRRCnt = 0;
#ifdef PS_BP_EXPERIMENT
    ps_bp_restart(ps_bp_local_slot());
#endif
    //if(NIramCfg.cur_module != e_PS)
    //    clear_module_report_ram();

    acc_set_spo2_observer(ps_acc_processed);
    return STATE_MODULE_SUCCESS;
}

void PS_uninit(E_REPORT_END_TYPE e_end){
#ifdef PS_BP_EXPERIMENT
    ps_bp_pending = false;
#endif
    acc_set_spo2_observer(NULL);
    if(!acc_stop())
        NRF_LOG_INFO("acc_stop FAILED. \n");
    if(!afe_stop())
        NRF_LOG_INFO("afe_stop FAILED. \n");
    if(!tmp_stop(RING_INSIDE_TMP117))
        NRF_LOG_INFO("tmp_stop FAILED. \n");
    base_module_uninit();
}

void PS_process_sys(void *pMsg){
    uint32_t evt = *((uint32_t*)pMsg);
    uint8_t base_evt = (evt & 0xFF000000) >> 24;
    uint8_t sub_evt = (evt & 0x00FF0000) >> 16;

    switch(base_evt){
        case SYS_MODULE:
        break;
        case SYS_ONE_SECOND:{
            report_statistics_second(g_afe.offhand_flg != 0);
#ifdef PS_BP_EXPERIMENT
            ps_bp_refresh(UINT8_MAX);
            if (ps_bp_pending) {
                ps_bp_pending = false;
                if (!g_afe.offhand_flg)
                    report_statistics_update_bp(ps_bp_probe.sbp, ps_bp_probe.dbp);
            }
#endif
            temp_read(PS_TEMP_PERIOD);
            if(is_acc_in_sleep()){
                if(UTC_getClock() % 3 == 0){
                    acc_set_hold_data(38, e_acc_SPO2);
                }
            }

            //UTCTime _now = UTC_getClock();
            //if(_now % (30) == 0){
            //    ASSERT(1==2);
            //}
        }
        break;
        default:
        break;
    }
}

void PS_process_i2c(void *pMsg){
    uint16_t evt = *((uint16_t *)pMsg);

    struct afe4900_sensor_data *pData = NULL;
    int16_t data_len = 0;

    i2c_init();
    /******** I2C ACC ***********/
    if (MAJOR_DEV_ACC == (MAJOR_DEV_MASK & evt)) {
        switch (OP_MODE_MASK & evt) {
        case OP_READ_INT_STATUS:
            if (2 == GET_OP_PARM(evt)) {
                NRF_LOG_INFO("PS_process_i2c int 2 wait_isr");
                uint8_t ret = read_axis(e_acc_SPO2); // Read ACC data and save them to SpO2, EHR or Step buffer.
                FPU_TRACE("ACC", ret);
                if (0 != ret) {
                    acc_start(IMU_SPO2);
                }
            }
        break;
        }
    }

    /******** I2C AFE ***********/
    if (MAJOR_DEV_AFE == (MAJOR_DEV_MASK & evt)) {
        switch (OP_MODE_MASK & evt) {
        case OP_READ_SENSOR_DATA:{
            if(AFE4900_check_FIFO_TOGGLE() == false)
                break;
            set_afe_fifordy_status();
            if (read_afe_value(&pData, 0, &data_len, true,
                    (RING_AFE_HRV_ON_MODE-1) & afe_get_work_mode()) != AFE4900_OK ||
                    data_len <= 0) {
                data_len = 0;
                break;
            }
                  
            FPU_TRACE("AFE", data_len);
            uint8_t ret = SPO2_bufProc_wavelet((void *)pData, data_len);
            FPU_TRACE("SpO2 buffer", ret);
            if (ret == 1) {
                //afe_spo2_proc_wavelate();
                afe_dailytrack_proc_wavelate();
                if (!g_afe.offhand_flg)
                    report_statistics_optical(g_afe.hr, AlgPara.Spo2 >= 37 ? g_afe.spo2 : 0, AlgPara.breathrate);
            }

            // send_raw_data(pData, data_len);
            }
        break;
        }
    }

    i2c_uninit();
#ifdef PS_BP_EXPERIMENT
    if (data_len > 0) {
        FPU_TRACE("before BP", data_len);
        ps_bp_process_fifo(pData, data_len);
    }
#endif
}

bool PS_process_ble(uint8_t *pR, uint8_t *out){
    uint8_t cmd = *(pR);    // Response paired with the request.
    
    uint8_t rStatus = CMD_SUCCESS;
    switch(cmd){
        case APP_KEEPALIVE_CMD:{
            out[3] = get_batt_power_status();
            out[4] = get_batt_vol_percent();
            out[5] = e_PS;
            PS_set_adv_data(&out[6]);
        }
        break;
        default:
        return false;
    }

    
    if(rStatus == CMD_NO_RETURN)
        return true;

    out[2] = rStatus;
    ring_indicate(out, 20);
    return true;
}

uint8_t PS_type(){
    return e_PS;
}

void PS_set_adv_data(uint8_t *data){
    uint32_t duration = UTC_getClock() - NIramCfg.cur_module_start_time;
    data[0] = (duration >> 24) & 0xFF;
    data[1] = (duration >> 16) & 0xFF;
    data[2] = (duration >> 8) & 0xFF;
    data[3] = (duration >> 0) & 0xFF;

    data[4] = (g_afe.Spo2show >> 2) + 37;
    data[5] = g_afe.shr;
    data[6] = g_afe.flag;
    data[7] = (g_afe.offhand_flg == 1 ? 0 : 1);

    data[8] = g_afe.breathrate;
    data[9] = gCurrent_body_temperature();
}