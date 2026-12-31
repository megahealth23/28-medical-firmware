#include "report_statistics.h"
#include "app_util.h"
#include "state_module_manager.h"
#include "inner_flash_ram.h"
#include "state_module.h"
#include "mTask.h"
#include "nrf_dfu.h"
#include "ring_battery.h"
#include "fds_manager.h"
#include "nrf_log.h"

typedef    ret_code_t      (*state_module_init)();
typedef    uint8_t      (*state_module_type)();
typedef    void        (*state_module_uninit)(E_REPORT_END_TYPE e_end);
typedef    void        (*state_module_process)(void* pMsg);
typedef    bool        (*state_module_process_ble)(uint8_t *pR, uint8_t *out);
typedef    void        (*state_module_set_adv_data)(uint8_t *data);

typedef struct st_state_module{
    state_module_init init;
    state_module_uninit uninit;
    state_module_type module_type;
    state_module_process process_sys;
    state_module_process process_i2c;
    state_module_process_ble process_ble;
    state_module_set_adv_data set_adv_data;
} ST_STATE_MODULE;

static char const * const state_str[] = {
    [e_LP] = "e_LP",
    [e_CHARG] = "e_CHARG",
    [e_PS] = "e_PS",
    [e_DAILY] = "e_DAILY",
};

static const uint32_t s_system_ship_evt = SYS_SHIP << 24;
static const uint32_t s_system_reset = SYS_RESET << 24;

uint32_t system_start_time = 0;
uint8_t air_plane_mode = 0; //0: close, 1: open

extern NIRAM_t NIramCfg;
static ST_STATE_MODULE s_state_module = {0};
#define SET_STATE_MODULE_DETAIL(_module)                        \
        s_state_module.init = _module##_init;                   \
        s_state_module.uninit = _module##_uninit;               \
        s_state_module.module_type = _module##_type;            \
        s_state_module.process_sys = _module##_process_sys;     \
        s_state_module.process_i2c = _module##_process_i2c;     \
        s_state_module.process_ble = _module##_process_ble;     \
        s_state_module.set_adv_data = _module##_set_adv_data;

#define CASE_STATE_MODULE(_module)              \
    case e_##_module:                           \
        SET_STATE_MODULE_DETAIL(_module)        \
        break;

#define  CLEAR_STATE_MODULE()                       \
        s_state_module.init = NULL;                 \
        s_state_module.uninit = NULL;               \
        s_state_module.process_sys = NULL;          \
        s_state_module.process_i2c = NULL;          \
        s_state_module.process_ble = NULL;          \
        s_state_module.set_adv_data = NULL;
    
ret_code_t set_current_module(E_STATE_MODULE e_module){
    switch(e_module){
        CASE_STATE_MODULE(LP);
        CASE_STATE_MODULE(CHARG);
        CASE_STATE_MODULE(PS);
        CASE_STATE_MODULE(DAILY);
        default:
            CLEAR_STATE_MODULE();
            return STATE_MODULE_STATE_INVALID;
    }

    return STATE_MODULE_SUCCESS;
}

static bool is_module_start = false;
static bool waiting_for_space;
static uint8_t unplug_seconds;
static uint8_t retry_seconds;
static uint8_t retry_count;
static E_STATE_MODULE retry_module;
static volatile ret_code_t last_init_error;

#define MODULE_RETRY_DELAY_SEC 5
#define MODULE_MAX_RETRIES 3

static ret_code_t start_module(E_STATE_MODULE module, bool retry){
    if (!retry)
        retry_count = 0;
    retry_seconds = 0;
    unplug_seconds = 0;
    waiting_for_space = false;

    ret_code_t ret = set_current_module(module);
    if (ret == STATE_MODULE_SUCCESS)
        ret = s_state_module.init();

    if (ret != STATE_MODULE_SUCCESS) {
        last_init_error = ret;
        NRF_LOG_ERROR("Module %u init failed: %u", module, ret);
        waiting_for_space = ret == STATE_MODULE_FLASH_FULL && module == e_PS;
        if (ret != STATE_MODULE_FLASH_FULL && ret != STATE_MODULE_STATE_INVALID &&
            retry_count < MODULE_MAX_RETRIES) {
            retry_module = module;
            retry_seconds = MODULE_RETRY_DELAY_SEC;
        }
        // DAILY shuts down partially started sensors without finalizing a failed session.
        set_current_module(e_DAILY);
        DAILY_init();
    }
    is_module_start = true;
    report_statistics_mode(UTC_getClock(), cur_module_type());
    return ret;
}

static ret_code_t module_run(E_STATE_MODULE module){
    peripherals_check_init();
    afeFifoRdyinit();
    return start_module(module, false);
}

extern user_descriptor* user_desp;
extern RingInfo_t gRIval;
extern int Patch;
extern int Minor;
extern int Major;
ret_code_t state_modules_init(){
    system_start_time = UTC_getClock();
    fds_m_init();
    air_plane_mode = 0;

    gRIval.hwVer = 7 << 4 | 0;                         // 8.0
    gRIval.swVer = Major << 4 | Minor;                         // 5.X represent V8 ring.   4.x: V6.  3.x: V5.
    gRIval.rev = htons(Patch);      

    nrf_dfu_settings_t *p_dfu_settings = (nrf_dfu_settings_t *)BOOTLOADER_SETTINGS_ADDRESS;                     //
    gRIval.btVer = p_dfu_settings->bootloader_version; // V8 boot should be 3.X ; 2<<4 | 0 = 2.0;

    if (report_init() != FDS_SUCCESS)
        NRF_LOG_ERROR("Cannot restore report file");
    report_statistics_init(UTC_getClock());
    battery_start_check();
    ble_power_update();

    if(chgchip_is_oncharger()){
        return module_run(e_CHARG);
    }

    return STATE_MODULE_SUCCESS;
}

ret_code_t state_modules_switch(E_STATE_MODULE e_module, E_REPORT_END_TYPE e_end){
    ret_code_t ret = STATE_MODULE_SUCCESS;
    if(is_module_start == false)
        return STATE_MODULE_STATE_INVALID;

    if(s_state_module.module_type() == e_module){
        return ret;
    }

    if(s_state_module.uninit != NULL){
        s_state_module.uninit(e_end);
    }

    return start_module(e_module, false);
}

static void check_module_state(void){
    if (chgchip_is_oncharger()) {
        unplug_seconds = 0;
        if (!is_module_start)
            module_run(e_CHARG);
        else if (cur_module_type() != e_CHARG)
            state_modules_switch(e_CHARG, e_report_end_by_charging);
        return;
    }
    if (!battery_sample_ready())
        return;

    bool low_power = get_batt_power_status() == DEV_LOWPWR;
    if (!is_module_start) {
        E_STATE_MODULE initial = NIramCfg.cur_module;
        if (initial == 0) // Cold boot: no retained mode.
            initial = e_PS;
        module_run(low_power ? e_LP : initial);
        return;
    }

    E_STATE_MODULE current = cur_module_type();
    if (low_power) {
        state_modules_switch(e_LP, e_report_end_by_low_power);
    } else if (current == e_CHARG) {
        if (++unplug_seconds > 5) {
            E_STATE_MODULE target = get_batt_vol_percent() < 10 ? e_LP : e_PS;
            state_modules_switch(target, e_report_end_by_charging);
        }
    } else if (current == e_DAILY && retry_seconds > 0) {
        --retry_seconds;
        if (retry_seconds == 0) {
            ++retry_count;
            DAILY_uninit(e_report_end_by_fault);
            start_module(retry_module, true);
        }
    } else if (current == e_PS && report_storage_full()) {
        state_modules_switch(e_DAILY, e_report_end_by_over_flow);
        waiting_for_space = true;
    }
}

static ret_code_t remove_report_and_resume(uint16_t report_id){
    ret_code_t ret = report_remove(report_id);
    if (ret == FDS_SUCCESS && waiting_for_space && cur_module_type() == e_DAILY &&
        get_batt_power_status() == DEV_NORMAL && !report_storage_full())
        state_modules_switch(e_PS, e_report_end_by_user);
    return ret;
}

void state_modules_uninit(){
    if(s_state_module.uninit != NULL){
        s_state_module.uninit(e_report_end_by_reset);
    }
}

void charging_wdt_feed(void){
    if(0 != (app_get_sec()% CHGCHIP_FEEDWDT_PERIOD))
        return;

    charg_chip_wdt_handle();
}

void request_sys_reset(void){
    sEvent evt = { SYS_QID, &s_system_reset};
    taskPush(&evt, false);
}

void request_sys_ship(void){    
    sEvent evt = { SYS_QID, &s_system_ship_evt};
    taskPush(&evt, false);
}

static uint8_t app_set_time(uint8_t *pR, uint8_t *out) {
    uint8_t rStatus = 0;
    uint8_t idx = 0;
    uint32_t abs_time = 0;
    // get rtc sync value
    abs_time = ((uint32_t)pR[3] << 24) + ((uint32_t)pR[4] << 16) + ((uint32_t)pR[5] << 8) + pR[6];
    NRF_LOG_INFO("app_set_time old time %u s, now is %u s, diff is %ds.", UTC_getClock(), abs_time, abs_time - UTC_getClock());

    if (abs_time == 0)
        rStatus = OPERA_DISALLOW;
    else {
        rStatus = CMD_SUCCESS;
        NIramCfg.auto_sleep_timezone_hour = pR[7];
        NIramCfg.auto_sleep_timezone_min = pR[8];

        NRF_LOG_INFO("app_set_time timezone : 0x%02X:0x%02X", NIramCfg.auto_sleep_timezone_hour,NIramCfg.auto_sleep_timezone_min);
        UTC_setClock(abs_time);
    }

    out[idx++] = (abs_time >> 24) & 0xFF;
    out[idx++] = (abs_time >> 16) & 0xFF;
    out[idx++] = (abs_time >> 8) & 0xFF;
    out[idx++] = (abs_time >> 0) & 0xFF;

    updateNIClock();

    return rStatus;
}

static uint8_t app_get_time(uint8_t *pR, uint8_t *out) {
    uint8_t rStatus = 0;
    uint8_t idx = 0;
    uint32_t abs_time = UTC_getClock();
    rStatus = CMD_SUCCESS;

    out[idx++] = (abs_time >> 24) & 0xFF;
    out[idx++] = (abs_time >> 16) & 0xFF;
    out[idx++] = (abs_time >> 8) & 0xFF;
    out[idx++] = (abs_time >> 0) & 0xFF;
    out[idx++] = (system_start_time >> 24) & 0xFF;
    out[idx++] = (system_start_time >> 16) & 0xFF;
    out[idx++] = (system_start_time >> 8) & 0xFF;
    out[idx++] = (system_start_time >> 0) & 0xFF;

    return rStatus;
}

extern void wdt_feed(void);
static void power_monitor_one_second(void) {
    wdt_feed();
    charging_wdt_feed();

    switch (get_batt_power_status()) {
        case DEV_CHGFULL:
            ring_chargefull_indicate();
        break;
        case DEV_NORMAL:
            ring_stop_indicate();
        break;
        case DEV_CHGING:{
            ring_charging_indicate();
            //nrf_drv_gpiote_pin_t handon_led_pin = NRF_GPIO_PIN_MAP(0, 5);
            //nrf_gpio_cfg(handon_led_pin,
            //                NRF_GPIO_PIN_DIR_OUTPUT,
            //                NRF_GPIO_PIN_INPUT_DISCONNECT,
            //                NRF_GPIO_PIN_NOPULL,
            //                NRF_GPIO_PIN_S0S1,
            //                NRF_GPIO_PIN_NOSENSE);
            ////nrf_gpio_pin_set(handon_led_pin);
            //nrf_gpio_pin_clear(handon_led_pin);
        }
        break;
        case DEV_LOWPWR:
            ring_stop_indicate();
        break;
        default:
        break;
    }

    return;
}

void state_modules_SYS_process(void *pMsg){
    uint32_t evt = *((uint32_t*)pMsg);
    uint8_t base_evt = (evt & 0xFF000000) >> 24;
    uint8_t sub_evt = (evt & 0x00FF0000) >> 16;

    switch(base_evt){
        case SYS_MODULE:
            if(sub_evt == SYS_UPDATE_NI_FLASH){
                update_NI_flash();
            }else if(sub_evt == SYS_UPDATE_NI_FLASH_LOCAL){
                update_NI_flash_local();
            }else if(sub_evt == SYS_SWITCH_MODULE){
                uint8_t module = (evt & 0x0000FF00) >> 8;
                uint8_t end_type = (evt & 0x000000FF);
                state_modules_switch(module, end_type);
            }else if(sub_evt == SYS_REPORT_NEXT){
                report_send_next();
            }
        break;
        case SYS_ONE_SECOND:{
            report_statistics_poll(UTC_getClock());
            check_module_state();
            if (is_module_start){
                NRF_LOG_INFO("Current module: %s", state_str[cur_module_type()]);
            }

            uint32_t _now = UTC_getClock();
            update_steps_per_sec(_now);
            power_monitor_one_second();
            //notifyPower();
            updateNIClock();
            AdvUpdate();
            if(_now % 10 == 0){
                update_batteryInfo_isr();
                
                i2c_init();
                acc_sync_all_status();
                if(is_acc_in_sleep()){
                    acc_set_bypass();
                    acc_set_sleep_int(false);
                    acc_set_wake_int(true);
                }else{
                    acc_set_continous();
                    acc_set_sleep_int(true);
                    acc_set_wake_int(false);
                }
                i2c_uninit();
            }
        }
        break;
        case SYS_SHIP:
            if(s_state_module.uninit != NULL)
                s_state_module.uninit(e_report_end_by_user);
            nrf_delay_ms(2);
            reports_clear_all();
            chgchip_set_mode(RING_CHGCHIP_TRANSPORT);
        break;
        case SYS_RESET:
            if(s_state_module.uninit != NULL)
                s_state_module.uninit(e_report_end_by_reset);
            nrf_delay_ms(2);
            nrf_pwr_mgmt_shutdown(NRF_PWR_MGMT_SHUTDOWN_RESET);
        break;
        default:
        break;
    }

    if(s_state_module.process_sys != NULL)
        s_state_module.process_sys(pMsg);
}

void state_modules_I2C_process(void *pMsg){
    uint16_t evt = *((uint16_t *)pMsg);

    i2c_init();
    /******** I2C ACC ***********/
    if (MAJOR_DEV_ACC == (MAJOR_DEV_MASK & evt)) {
        switch (OP_MODE_MASK & evt) {
        case OP_READ_INT_STATUS:
            if (1 == GET_OP_PARM(evt)) {
                NRF_LOG_INFO("S int 11111111111111111111 wait_isr");
                set_acc_int1_status();

                acc_sync_all_status();
                if(is_tap_int())  //Tap -> int2
                {
                    connect_crtl.wait_isr = 1;
                    acc_config_Tap(false);
                }

                if(is_wakeup_detect())
                {
                    acc_set_continous();
                    acc_set_sleep_int(true);
                    acc_set_wake_int(false);
                }

                if(is_acc_sleep_detect()){
                    acc_set_bypass();
                    acc_set_sleep_int(false);
                    acc_set_wake_int(true);
                }
            }

            if (2 == GET_OP_PARM(evt)) {
                NRF_LOG_INFO("S int 22222222222222222222222 wait_isr");
                set_acc_int2_status();
            }
        break;
        }
    }

    /******** I2C TMP ***********/
    if (MAJOR_DEV_TMP == (MAJOR_DEV_MASK & evt)) {
        switch (OP_MODE_MASK & evt) {
        case OP_MODE_START:
            tmp_start((ring_tmp_mode_t)GET_OP_PARM(evt), GET_MINOR_DEV(evt));
        break;
        case OP_READ_SENSOR_DATA:{
            struct tmp117_sensor_data *tmp_pt;
            read_tmp_value(&tmp_pt, GET_MINOR_DEV(evt), true, RING_TMP_ONE_SHOT_MODE);
            NRF_LOG_INFO("tmp117: celcius: " NRF_LOG_FLOAT_MARKER ", temprature:%d", NRF_LOG_FLOAT(tmp_pt->celcius), tmp_pt->temp_val);
            }
        break;
        }
    }

    //******** I2C BQ ***********
    if (MAJOR_DEV_BQ == (MAJOR_DEV_MASK & evt)) {
        switch (OP_MODE_MASK & evt) {
           case OP_READ_INT_STATUS:
                update_batteryInfo_isr();
            break;
            case OP_READ_SENSOR_DATA:
            break;
            default:
            break;
        }
    }

    i2c_uninit();
    if(s_state_module.process_i2c != NULL)
        s_state_module.process_i2c(pMsg);
}

bool switch_module(E_STATE_MODULE module, uint8_t end_type){
    if(is_module_start == false)
        return false;

    if(s_state_module.module_type() == module){
        return true;
    }

    s_sys_module_evt = (SYS_MODULE << 24) | (SYS_SWITCH_MODULE<<16) | (module<<8) | end_type;
    sEvent evt = { SYS_QID, &s_sys_module_evt};
    return taskPush(&evt, false) == NRF_SUCCESS;
}

bool state_modules_BLE_process(uint8_t *pR, uint8_t *out){
    if(s_state_module.process_ble != NULL){
        if(s_state_module.process_ble(pR, out))
            return true;
    }

    uint8_t cmd = *(pR);    // Response paired with the request.
    E_STATE_MODULE e_module;
    uint8_t rStatus = CMD_SUCCESS;
    switch(cmd){
        case APP_SET_PS_CMD: // SpO2 sleep monitor and record.
            if(!is_module_start || s_state_module.module_type() == e_LP || s_state_module.module_type() == e_CHARG){
                rStatus = MODULE_NOT_ALLOW;
                break;
            }
            e_module = e_PS;
            if(switch_module(e_module, e_report_end_by_user) == false)
                rStatus = MODULE_NOT_ALLOW;
        break;
        case APP_SET_SPORT_CMD:
        case APP_SET_STRESS_CMD:
        case APP_SET_AUTO_STRESS_CMD:
        case RING_STOP_STRESS_CMD:
        case APP_START_BP_CMD:
        case APP_GET_RT_DATA_CMD:
            rStatus = MODULE_NOT_ALLOW;
        break;
        case APP_SET_DAILY_CMD:
            if(!is_module_start || s_state_module.module_type() == e_LP || s_state_module.module_type() == e_CHARG){
                rStatus = MODULE_NOT_ALLOW;
                break;
            }
            out[3] = get_current_sec_report_id();
            if (cur_module_type() == e_DAILY) {
                // An explicit stop cancels both kinds of automatic recovery.
                waiting_for_space = false;
                retry_seconds = 0;
            } else if (!switch_module(e_DAILY, e_report_end_by_user))
                rStatus = MODULE_NOT_ALLOW;
        break;
        // 0x10: each group contains 16 bytes of report ID bits. Only file 1 exists.
        case APP_GET_REPORTS_LIST:{
            NRF_LOG_INFO("APP_GET_REPORTS_LIST sn=%u group=%u", pR[1], pR[3]);
            out[3] = pR[3];
            if (pR[3] > 1){
                rStatus = REPORT_LIST_OVER;
                break;
            }
            memset(&out[4], 0, 16);
            if (!pR[3] && get_current_sec_report_id())
                out[4] = 1u << REPORT_FILE_ID;
        }
        break;
        // 0x11 response: ID[3:4], block count[5:6], payload bytes[7:10], all LE.
        case APP_GET_REPORT_BLOCK_CNT:{
            NRF_LOG_INFO("APP_GET_REPORT_BLOCK_CNT receive 0x%02X 0x%02X", pR[3], pR[4]);
            uint16_t report_id = uint16_decode(pR + 3);
            uint32_t bytes = 0;
            uint16_encode(report_id, out + 3);
            uint16_t blocks = report_start_read_file(report_id, &bytes);
            NRF_LOG_INFO("APP_GET_REPORT_BLOCK_CNT report id %u sn=%u blocks=%u bytes=%u",
                         report_id, pR[1], blocks, bytes);
            if (!blocks){
                rStatus = REPORT_IS_NULL;
                break;
            }
            uint16_encode(blocks, out + 5);
            uint32_encode(bytes, out + 7);
        }
        break;
        // 0x13: success is indicated only after the last 0x12 block notification.
        case APP_GET_REPORT_ALL:{
            NRF_LOG_INFO("APP_GET_REPORT_ALL sn=%u", pR[1]);
            ret_code_t ret = report_start_read_all();
            NRF_LOG_INFO("report_start_read_all sn=%u ret=0x%X", pR[1], ret);
            if (ret != NRF_SUCCESS){
                rStatus = ret == REPORT_ERR_ID_INVALID ? REPORT_ID_INVALID : REPORT_BLOCK_ERR;
                break;
            }
            rStatus = CMD_NO_RETURN;
            report_start_sync_block();
        }
        break;
        case APP_GET_REPORT_BLOCK:{
            uint16_t report_id = uint16_decode(pR + 3);
            uint16_t block = uint16_decode(pR + 5);
            uint16_encode(report_id, out + 3);
            uint16_encode(block, out + 5);
            NRF_LOG_INFO("report_start_read_block report id %u, block %u sn=%u", report_id, block, pR[1]);
            ret_code_t ret = report_start_read_block(report_id, block, NULL, NULL);
            if (ret != NRF_SUCCESS){
                rStatus = ret == REPORT_ERR_ID_INVALID ? REPORT_ID_INVALID : REPORT_BLOCK_ERR;
                NRF_LOG_INFO("0x12 read failed ret=0x%X status=0x%02X", ret, rStatus);
                // The common response below sends this error once. For debug reference:
                //uint8_t d[20] = {0};
                //d[0] = APP_GET_REPORT_BLOCK;
                //d[1] = get_ble_msg_sn();
                //d[2] = REPORT_BLOCK_ERR;
                //uint16_encode(report_id, d + 3);
                //uint16_encode(block, d + 5);
                //ring_indicate(d, 20);
                break;
            }
            rStatus = CMD_NO_RETURN;
            report_start_sync_block();
            NRF_LOG_INFO("0x12 report_start_read_block complete, sync scheduled");
        }
        break;
        // 0x15 acknowledges only the frozen keys. Later writes survive deletion.
        case APP_DELETE_REPORT:{
            uint16_t id = uint16_decode(pR + 3);
            uint16_encode(id, out + 3);
            NRF_LOG_INFO("APP_DELETE_REPORT report id %u sn=%u", id, pR[1]);
            if (remove_report_and_resume(id) != FDS_SUCCESS)
                rStatus = REPORT_BLOCK_ERR;
        }
        break;
#ifdef PS_BP_EXPERIMENT
        case APP_SET_BP_CALIBRATION: {
            ret_code_t rc = bp_calibration_save(pR[3], pR[4], pR[5]);
            if (rc != NRF_SUCCESS)
                rStatus = (rc == NRF_ERROR_INVALID_PARAM) ? PARAM_NOT_RESOLVE : FLASH_ERR;
            else if (is_module_start && cur_module_type() == e_PS)
                ps_bp_refresh(pR[3]);
            break;
        }
#endif
        case APP_SET_TIME_CMD: {// set time
            uint32_t interval = app_get_sec() - NIramCfg.last_charge_time;
            rStatus = app_set_time(pR, &out[3]);
#ifdef PS_BP_EXPERIMENT
            if (rStatus == CMD_SUCCESS && is_module_start && cur_module_type() == e_PS)
                ps_bp_refresh(UINT8_MAX);
#endif
            NIramCfg.last_charge_time = app_get_sec() - interval;
        }
        break;
        case APP_GET_TIME_CMD:
            rStatus = app_get_time(pR, &out[3]);
        break;
        //case APP_KEEPALIVE_CMD:
        //    out[3] = get_batt_vol_percent();
        //    //out[3] = get_batt_vol();
        //    out[4] = get_batt_power_status();
        //    out[5] = s_state_module.module_type();
        //    out[6] = get_batt_adc_value() & 0xff;
        //    out[7] = (get_batt_adc_value() >> 8) & 0xff;
        //    out[8] = (uint8_t)g_afe.offhand_flg;
        //break;
        case APP_SET_MAC_SN:
            reset_max_sn(&pR[3]);
        break;
        case APP_SET_AUTO_MONITOR_CMD: 
            set_auto_sleep(&pR[3]);
        break;
        case APP_SET_DEVICE_SHIP:{
            sEvent evt = { SYS_QID, &s_system_ship_evt};
            taskPush(&evt, false);
        }
        break;
        case APP_GET_CHIP_STATUS:{ 
            get_chip_status(&out[3],&out[4],&out[5],&out[6]);
        }
        break;
        case APP_SET_CHIP_ICHG_CTRL_0X02:{ 
            set_chip_ichg_ctrl(0x02);
        }
        break;
        case APP_SET_CHIP_ICHG_CTRL_0X82:{ 
            set_chip_ichg_ctrl(0x82);
        }
        break;
        case APP_SET_LOW_POWER_CMD:{
            set_high_precision_mark(&pR[3]);
        }
        break;
        case APP_SET_AIRPLANE_CMD:{
            air_plane_mode = 1;
            ring_disconnect();
            advertising_stop();
        }
        break;
        case APP_SET_CHARGE_ENABLE:{ 
            set_charge_enable(pR[3]);
        }
        break;
        default:
        return false;
    }

    if(rStatus == CMD_NO_RETURN)
        return true;

    out[2] = rStatus;
    ring_indicate(out, 20);
    NRF_LOG_INFO("state_modules_BLE_process ring_indicate %x->%d,%d,,%d,%d", out[0],out[1],out[2],out[3],out[4]);
    return true;
}

void set_adv_scan_rsp_data(uint8_t* data){
    if(s_state_module.module_type != NULL){
        data[0] = s_state_module.module_type();
        s_state_module.set_adv_data(&data[1]);
    }else{
        data[0] = e_DAILY;
    }
}


E_STATE_MODULE cur_module_type(){
    if(s_state_module.module_type != NULL){
        return s_state_module.module_type();
    }

    return e_DAILY;
}

