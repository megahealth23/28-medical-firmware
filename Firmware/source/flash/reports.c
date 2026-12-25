#include "reports.h"
#include "fds.h"
#include "ble_ring.h"
#include "hardfault.h"
#include "nrf_log.h"
#include "fds_manager.h"
#include "inner_flash_ram.h"
#include "state_module_def.h"
#include "ring_swtimer.h"
#include <stdlib.h>
#include "mTask.h"
#include "tools.h"

#define REPORT_DATA_BLOCK_SEPARATOR 0xA5ACA5AC

#define MIN_SEC_HR_MASK_POS                 0
#define MIN_SEC_TEMP_MASK_POS               1
#define MIN_SEC_ACC_MASK_POS                2
#define MIN_SEC_SPO2_MASK_POS               3
#define MIN_SEC_STEP_LSB_MASK_POS           4
#define MIN_SEC_STEP_MSB_MASK_POS           5
#define MIN_SEC_ELECTRIC_MASK_POS           6
#define MIN_SEC_RESERVED_1_MASK_POS         7

#define MIN_SEC_DATA_MAX                    8

#define MIN_SEC_DATA_INTERVAL_MAX           240 

#define EACH_TYPE_REPORTS_MAX_COUNT         255
#define REPORTS_KEY_START                   1
#define SEC_REPORT_ID_BASE                  1
#define HRV_REPORT_ID_BASE                  (SEC_REPORT_ID_BASE+EACH_TYPE_REPORTS_MAX_COUNT)

#define REPORT_BLOCK_SYNC_REPEAT_CNT_MAX    20

#pragma pack(1)
typedef struct st_report_head{
    uint32_t report_start_time;     //timestamp
    uint8_t report_type;            //@ref E_REPORT_TYPE
    uint8_t protocol_id;
    uint8_t report_id;              //[1:255]
    uint8_t hard_ver;
    uint8_t firmware_major;
    uint8_t firmware_minjor;
    uint16_t firmware_patch;
    uint16_t boot_ver;
    sn_t device_sn;
    uint8_t user_uid[USRD_ID_LEN];
    uint8_t report_sub_type;
    uint8_t stop_type;
} ST_REPORT_HEAD;

typedef struct st_report_block_head{
    uint32_t separator;
    uint32_t start_time;
}ST_REPORT_BLOCK_HEAD;

typedef struct st_report_min_sec_data{
    uint8_t interval;
    uint8_t mask;
    uint8_t data[MIN_SEC_DATA_MAX];
}ST_REPORT_MIN_SEC_DATA;

typedef struct st_report_read_buff{
    uint8_t buff[REPORT_BUFF_MAX_LEN];
    uint16_t crc;

    uint16_t buff_len;
    uint16_t occupied_len;
    uint16_t report_id;
    uint16_t repeat_cnt;

    uint16_t sendmode;
    uint16_t send_packet;
    uint32_t packet_cnt;
    
    uint16_t sec_packet;
    uint16_t hrv_packet;
}ST_REPORT_READ_BUFF;

#pragma pack()

ST_REPORT_MIN_SEC_DATA last_sec_data = {0};
ST_REPORT_MIN_SEC_DATA last_daily_data = {0};
uint32_t last_sec_data_time = 0;
uint32_t last_daily_data_time = 0;
ST_REPORT_READ_BUFF report_read_buff = {0};

static const uint8_t hrv_mark[4] = {'H','R','V','R'};

char const *report_type_str[] =
    {
        "sleep",
        "daily",
        "sport",
        "professional_sleep",
        "professional_stress",
        "auto_sport"
};

extern int Patch;
extern int Minor;
extern int Major;
extern productMacSn pms;
extern user_descriptor* user_desp;
extern RingInfo_t gRIval;
extern NIRAM_t NIramCfg;
extern ST_NI_FLASH_DATA g_NI_flash;


static bool storage_changed;
static volatile bool next_pending;

static bool has_report(uint16_t id){
    return id && id <= EACH_TYPE_REPORTS_MAX_COUNT &&
           (NIramCfg.sec_report_ids[id / 8] & (1u << (id % 8)));
}

static void persist_reports(void){
    g_NI_flash.cur_sec_report_id = NIramCfg.cur_sec_report_id;
    memcpy(g_NI_flash.sec_report_ids, NIramCfg.sec_report_ids, sizeof(NIramCfg.sec_report_ids));
    update_NI_flash_CMD();
}

bool is_flash_full(void){
    // Leave room for both pending blocks and the final header update.
    if (fds_m_free_space() <= 2046)
        return true;
    if (NIramCfg.cur_sec_report_id)
        return false;
    for (uint16_t id = 1; id <= EACH_TYPE_REPORTS_MAX_COUNT; ++id)
        if (!has_report(id))
            return false;
    return true;
}

bool report_storage_full(void){
    if (!storage_changed)
        return false;
    storage_changed = false;
    return is_flash_full() && (fds_m_gc() != FDS_SUCCESS || is_flash_full());
}


// FDS stores a 16-bit byte count followed by the BLE payload, padded to words.
static ret_code_t write_block(uint16_t file, uint16_t key, const ST_REPORT_BUFF *block){
    uint32_t words[(sizeof(*block) + 3) / 4] = {0};
    if (!block->occupied_len || block->occupied_len > sizeof(block->buff))
        return NRF_ERROR_INVALID_LENGTH;
    uint32_t size = sizeof(block->occupied_len) + block->occupied_len;
    memcpy(words, block, size);
    storage_changed = true;
    return fds_m_write((uint8_t *)words, size, file, key);
}

static ret_code_t read_block(uint16_t file, uint16_t key, ST_REPORT_BUFF *block){
    uint32_t size = sizeof(*block);
    ret_code_t ret = fds_m_read(file, key, (uint8_t *)block, &size);
    if (ret != FDS_SUCCESS)
        return ret;
    if (size < sizeof(block->occupied_len) || !block->occupied_len ||
        sizeof(block->occupied_len) + block->occupied_len > size)
        return NRF_ERROR_INVALID_LENGTH;
    if (file <= EACH_TYPE_REPORTS_MAX_COUNT && key == REPORTS_KEY_START &&
        (block->occupied_len != sizeof(ST_REPORT_HEAD) ||
         ((ST_REPORT_HEAD *)block->buff)->report_id != file))
        return REPORT_ERR_ID_INVALID;
    return FDS_SUCCESS;
}

static ret_code_t delete_if_present(uint16_t file){
    fds_record_desc_t desc = {0};
    fds_find_token_t token = {0};
    ret_code_t ret = fds_record_find_in_file(file, &desc, &token);
    return ret == FDS_SUCCESS ? fds_m_del_file(file) : ret;
}

static ret_code_t delete_pair(uint16_t id){
    // Delete HRV first so an interrupted deletion cannot leave HRV for a reused ID.
    ret_code_t ret = delete_if_present(id + EACH_TYPE_REPORTS_MAX_COUNT);
    if (ret != FDS_SUCCESS && ret != FDS_ERR_NOT_FOUND)
        return ret;
    ret = delete_if_present(id);
    if (ret != FDS_SUCCESS && ret != FDS_ERR_NOT_FOUND)
        return ret;
    NIramCfg.sec_report_ids[id / 8] &= ~(1u << (id % 8));
    return FDS_SUCCESS;
}

static ret_code_t new_sec_report_id(void){
    for (uint16_t id = 1; id <= EACH_TYPE_REPORTS_MAX_COUNT; ++id){
        if (!has_report(id)){
            // A power loss during file deletion can leave records without key 1.
            ret_code_t ret = delete_pair(id);
            if (ret != FDS_SUCCESS)
                return ret;
            NIramCfg.cur_sec_report_id = id;
            NIramCfg.last_sec_report_key = 0;
            NIramCfg.last_hrv_report_key = 0;
            return FDS_SUCCESS;
        }
    }
    storage_changed = true;
    return REPORT_ERR_ID_FULL;
}

uint16_t get_current_sec_report_id(){
    return NIramCfg.cur_sec_report_id;
}

void new_report_header(E_REPORT_TYPE type){
    ST_REPORT_HEAD _report_head = {0};
    _report_head.report_start_time = UTC_getClock();
    _report_head.report_type = type;
    _report_head.report_type |= 0x80;
    _report_head.protocol_id = REPORT_PROTOCOL_ID;
    _report_head.report_id = NIramCfg.cur_sec_report_id;
    _report_head.hard_ver = gRIval.hwVer;
    _report_head.firmware_major = Major;
    _report_head.firmware_minjor = Minor;
    _report_head.firmware_patch = gRIval.rev;
    _report_head.boot_ver = gRIval.btVer;
    _report_head.stop_type = e_report_end_by_fault;
    memcpy(&_report_head.device_sn, &pms.sn, sizeof(sn_t));
    memcpy(_report_head.user_uid, user_desp->user_id, sizeof(_report_head.user_uid));
    
    switch(type){
    case e_report_sleep:
    case e_report_low_power_sleep:
    case e_report_professional_sleep:
    case e_report_professional_stress:
    case e_report_auto_sport:
        memcpy(NIramCfg.sec_report_buff.buff, &_report_head, sizeof(ST_REPORT_HEAD));
        NIramCfg.sec_report_buff.occupied_len = sizeof(ST_REPORT_HEAD);
        break;
    }
}


static ret_code_t save_report_buff(E_REPORT_DATA_TYPE data_type){
    uint16_t id = NIramCfg.cur_sec_report_id;
    bool hrv = data_type == e_report_data_hrv;
    ST_REPORT_BUFF *block = hrv ? &NIramCfg.hrv_report_buff : &NIramCfg.sec_report_buff;
    uint32_t last = hrv ? NIramCfg.last_hrv_report_key : NIramCfg.last_sec_report_key;
    if (!id || id > EACH_TYPE_REPORTS_MAX_COUNT)
        return REPORT_ERR_ID_INVALID;
    if (!block->occupied_len)
        return FDS_SUCCESS;
    if (last >= 0xBFFF)
        return REPORT_ERR_KEY_INVALID;
    ret_code_t ret = write_block(hrv ? id + EACH_TYPE_REPORTS_MAX_COUNT : id, last + 1, block);
    if (ret == FDS_SUCCESS){
        block->occupied_len = 0;
        if (hrv)
            NIramCfg.last_hrv_report_key++;
        else
            NIramCfg.last_sec_report_key++;
    }
    wdt_feed();
    return ret;
}

void clear_monitor_report_ram(){
    NIramCfg.cur_sec_report_id = INVALID_REPORT_ID;

    memset(&NIramCfg.sec_report_buff, 0, sizeof(ST_REPORT_BUFF));
    memset(&NIramCfg.hrv_report_buff, 0, sizeof(ST_REPORT_BUFF));
    
    NIramCfg.last_sec_report_key = 0;
    NIramCfg.last_hrv_report_key = 0;
    if (g_NI_flash.cur_sec_report_id)
        persist_reports();
}

void clear_daily_report_ram(){
    NIramCfg.cur_daily_report_id = INVALID_REPORT_ID;
    memset(&NIramCfg.daily_report_buff, 0, sizeof(ST_REPORT_BUFF));
    memset(&NIramCfg.daily_hrv_report_buff, 0, sizeof(ST_REPORT_BUFF));
    
    g_NI_flash.cur_daily_report_id = NIramCfg.cur_daily_report_id;
    update_NI_flash_CMD();
}
void new_report_block(E_REPORT_TYPE type, E_REPORT_DATA_TYPE data_type){
    ST_REPORT_BLOCK_HEAD _header;
    _header.separator = htonl(REPORT_DATA_BLOCK_SEPARATOR);
    _header.start_time = UTC_getClock();
    uint16_t len_head = sizeof(ST_REPORT_BLOCK_HEAD);

    switch(type){
        case e_report_sleep:
        case e_report_low_power_sleep:
        case e_report_professional_sleep:
        case e_report_professional_stress:
        case e_report_auto_sport:
        case e_report_sport:{
            switch(data_type){
                case e_report_data_min_sec:{
                    memset(&NIramCfg.sec_report_buff, 0, sizeof(ST_REPORT_BUFF));
                    last_sec_data.data[MIN_SEC_HR_MASK_POS] = INVALID_HR;
                    last_sec_data.data[MIN_SEC_TEMP_MASK_POS] = INVALID_TEMP;
                    last_sec_data.data[MIN_SEC_ACC_MASK_POS] = INVALID_ACC;
                    last_sec_data.data[MIN_SEC_SPO2_MASK_POS] = INVALID_SPO2;
                    last_sec_data.data[MIN_SEC_STEP_LSB_MASK_POS] = INVALID_STEP;
                    last_sec_data.data[MIN_SEC_STEP_MSB_MASK_POS] = INVALID_STEP;
                    last_sec_data_time = _header.start_time;
                    memcpy(NIramCfg.sec_report_buff.buff, &_header, len_head);
                    NIramCfg.sec_report_buff.occupied_len += len_head;
                    break;
                } 
                case e_report_data_hrv:{
                    memset(&NIramCfg.hrv_report_buff, 0, sizeof(ST_REPORT_BUFF));
                    if(NIramCfg.last_hrv_report_key == 0){
                        memcpy(NIramCfg.hrv_report_buff.buff, hrv_mark, sizeof(hrv_mark));
                        NIramCfg.hrv_report_buff.occupied_len += sizeof(hrv_mark);
                    }
                    memcpy(NIramCfg.hrv_report_buff.buff+NIramCfg.hrv_report_buff.occupied_len, &_header, len_head);
                    NIramCfg.hrv_report_buff.occupied_len += len_head;
                    break;
                }
                default:
                    break;
                }
        }
        break;
        default:
            break; 
    }
}

ret_code_t report_push_data_sec(uint8_t hr, int8_t temp, uint8_t acc, uint8_t spo2, uint16_t step, E_REPORT_TYPE type){
    ret_code_t ret = FDS_SUCCESS;
    if(NIramCfg.cur_sec_report_id == INVALID_REPORT_ID){
        ret = new_sec_report_id();
        if(ret != FDS_SUCCESS){
            clear_monitor_report_ram();
            return ret;
        }
        new_report_header(type);
        ret = save_report_buff(e_report_data_min_sec);
        if(ret != FDS_SUCCESS){
            clear_monitor_report_ram();
            return ret;
        }
        uint16_t id = NIramCfg.cur_sec_report_id;
        NIramCfg.sec_report_ids[id / 8] |= 1u << (id % 8);
        persist_reports();
    }

    if (NIramCfg.sec_report_buff.occupied_len + sizeof(ST_REPORT_MIN_SEC_DATA) >= REPORT_BUFF_MAX_LEN){
        ret = save_report_buff(e_report_data_min_sec);
        if (ret != FDS_SUCCESS)
            return ret;
    }
    if(NIramCfg.sec_report_buff.occupied_len <= 0){
        new_report_block(type, e_report_data_min_sec);
    }

    ST_REPORT_MIN_SEC_DATA _data;
    memset(&_data, 0 , sizeof(ST_REPORT_MIN_SEC_DATA));

    uint32_t _ret_time = UTC_getClock();
    _data.interval = _ret_time - last_sec_data_time;
    bool _data_changed = false;
    uint8_t _ret_data_pos = 0;

    if(_data.interval >= MIN_SEC_DATA_INTERVAL_MAX){
        ret = save_report_buff(e_report_data_min_sec);
        if(ret != FDS_SUCCESS){
            return ret;
        }

        new_report_block(type, e_report_data_min_sec);
    }

    if(hr != last_sec_data.data[MIN_SEC_HR_MASK_POS]){
        _data.data[_ret_data_pos] = hr;
        last_sec_data.data[MIN_SEC_HR_MASK_POS] = hr;
        _data.mask |= 1 << MIN_SEC_HR_MASK_POS;
        _ret_data_pos++;
        _data_changed = true;
    }
    if(temp != last_sec_data.data[MIN_SEC_TEMP_MASK_POS]){
        _data.data[_ret_data_pos] = temp;
        last_sec_data.data[MIN_SEC_TEMP_MASK_POS] = temp;
        _data.mask |= 1 << MIN_SEC_TEMP_MASK_POS;
        _ret_data_pos++;
        _data_changed = true;
    }
    if(acc != last_sec_data.data[MIN_SEC_ACC_MASK_POS]){
        _data.data[_ret_data_pos] = acc;
        last_sec_data.data[MIN_SEC_ACC_MASK_POS] = acc;
        _data.mask |= 1 << MIN_SEC_ACC_MASK_POS;
        _ret_data_pos++;
        _data_changed = true;
    }
    if(spo2 != last_sec_data.data[MIN_SEC_SPO2_MASK_POS]){
        _data.data[_ret_data_pos] = spo2;
        last_sec_data.data[MIN_SEC_SPO2_MASK_POS] = spo2;
        _data.mask |= 1 << MIN_SEC_SPO2_MASK_POS;
        _ret_data_pos++;
        _data_changed = true;
    }
    if(step != 0){
        _data.data[_ret_data_pos] = (step & 0xFF);
        _data.data[++_ret_data_pos] = ((step >> 8) & 0xFF);
        last_sec_data.data[MIN_SEC_STEP_MSB_MASK_POS] = ((step >> 8) & 0xFF);
        last_sec_data.data[MIN_SEC_STEP_LSB_MASK_POS] = (step & 0xFF);
        _data.mask |= 1 << MIN_SEC_STEP_LSB_MASK_POS;
        _data.mask |= 1 << MIN_SEC_STEP_MSB_MASK_POS;
        _ret_data_pos++;
        _data_changed = true;
    }
       
    if(_data_changed){
        last_sec_data_time = _ret_time;
        uint16_t _data_len = sizeof(ST_REPORT_MIN_SEC_DATA) - (MIN_SEC_DATA_MAX - _ret_data_pos)*sizeof(uint8_t);
        memcpy(NIramCfg.sec_report_buff.buff + NIramCfg.sec_report_buff.occupied_len, &_data, _data_len);
        NIramCfg.sec_report_buff.occupied_len += _data_len;

        if(REPORT_BUFF_MAX_LEN - NIramCfg.sec_report_buff.occupied_len <= sizeof(ST_REPORT_MIN_SEC_DATA)){
            ret = save_report_buff(e_report_data_min_sec);
            if(ret != FDS_SUCCESS){
                return ret;
            }
        }
    }

    NRF_LOG_INFO("report_push_data_sec occupied_len = %d", NIramCfg.sec_report_buff.occupied_len);
    return NRF_SUCCESS;
}

ret_code_t report_push_data_hrv(uint8_t* rr, uint16_t length, E_REPORT_TYPE type){
    if(NIramCfg.cur_sec_report_id == INVALID_REPORT_ID)
        return REPORT_ERR_ID_INVALID;

    NRF_LOG_INFO("report_push_data_hrv length %d, occupied_len:%d", length,NIramCfg.hrv_report_buff.occupied_len);

    if (!rr || !length || length > REPORT_BUFF_MAX_LEN - sizeof(ST_REPORT_BLOCK_HEAD) - sizeof(hrv_mark))
        return NRF_ERROR_INVALID_LENGTH;
    if(NIramCfg.hrv_report_buff.occupied_len <= 0){
        new_report_block(type, e_report_data_hrv);
    }
    
    if(NIramCfg.hrv_report_buff.occupied_len + length > REPORT_BUFF_MAX_LEN){
        ret_code_t ret = save_report_buff(e_report_data_hrv);
        if(ret != FDS_SUCCESS){
            return ret;
        }
        new_report_block(type, e_report_data_hrv);
    }

    memcpy(NIramCfg.hrv_report_buff.buff + NIramCfg.hrv_report_buff.occupied_len, rr, length);
    NIramCfg.hrv_report_buff.occupied_len += length;

    return FDS_SUCCESS;
}

ret_code_t report_sec_stop(E_REPORT_TYPE type, E_REPORT_END_TYPE end_type, uint16_t *report_id){
    if(NIramCfg.cur_sec_report_id == INVALID_REPORT_ID)
        return REPORT_ERR_ID_INVALID;

    if(NIramCfg.sec_report_buff.occupied_len > 0){
        ret_code_t ret = save_report_buff(e_report_data_min_sec);
        if(ret != FDS_SUCCESS){
            return ret;
        }
    }

    if(NIramCfg.hrv_report_buff.occupied_len > 0){
        ret_code_t ret = save_report_buff(e_report_data_hrv);
        if(ret != FDS_SUCCESS){
            return ret;
        }
    }

    ST_REPORT_BUFF header;
    ret_code_t ret = read_block(NIramCfg.cur_sec_report_id, REPORTS_KEY_START, &header);
    if (ret != FDS_SUCCESS)
        return ret;
    ((ST_REPORT_HEAD *)header.buff)->stop_type = end_type;
    ret = write_block(NIramCfg.cur_sec_report_id, REPORTS_KEY_START, &header);
    *report_id = NIramCfg.cur_sec_report_id;
    clear_monitor_report_ram();

    return ret;
}

static void reset_reader(void){
    stopReportTimer();
    next_pending = false;
    memset(&report_read_buff, 0, sizeof(report_read_buff));
}

ret_code_t report_remove(uint16_t id){
    if (!has_report(id) || id == NIramCfg.cur_sec_report_id)
        return REPORT_ERR_ID_INVALID;
    if (id == report_read_buff.report_id)
        reset_reader();
    ret_code_t ret = delete_pair(id);
    if (ret == FDS_SUCCESS)
        persist_reports();
    return ret;
}

ret_code_t reports_clear_all(void){
    reset_reader();
    clear_monitor_report_ram();
    for (uint16_t id = 1; id <= EACH_TYPE_REPORTS_MAX_COUNT; ++id){
        wdt_feed();
        ret_code_t ret = delete_pair(id);
        if (ret != FDS_SUCCESS){
            persist_reports();
            return ret;
        }
    }
    persist_reports();
    return fds_m_gc();
}

uint16_t report_start_read_file(uint16_t id){
    reset_reader();
    if (!has_report(id))
        return 0;
    uint16_t sec = fds_file_last_key(id);
    if (!sec)
        return 0;
    report_read_buff.report_id = id;
    report_read_buff.sec_packet = sec;
    report_read_buff.hrv_packet = fds_file_last_key(id + EACH_TYPE_REPORTS_MAX_COUNT);
    report_read_buff.packet_cnt = sec + report_read_buff.hrv_packet;
    return report_read_buff.packet_cnt;
}

ret_code_t report_start_read_block(uint16_t id, uint16_t key, uint16_t *len, uint16_t *crc){
    if (!id || id != report_read_buff.report_id)
        return REPORT_ERR_ID_INVALID;
    uint16_t packet = key ? key : report_read_buff.send_packet + 1;
    if (!packet || packet > report_read_buff.packet_cnt)
        return REPORT_ERR_KEY_INVALID;

    stopReportTimer();
    next_pending = false;
    ST_REPORT_BUFF block;
    uint16_t sec = report_read_buff.sec_packet;
    ret_code_t ret = packet <= sec ? read_block(id, packet, &block) :
        read_block(id + EACH_TYPE_REPORTS_MAX_COUNT, packet - sec, &block);
    if (ret != FDS_SUCCESS)
        return ret;

    report_read_buff.sendmode = key == 0;
    report_read_buff.send_packet = packet;
    report_read_buff.repeat_cnt = REPORT_BLOCK_SYNC_REPEAT_CNT_MAX;
    report_read_buff.buff_len = block.occupied_len;
    report_read_buff.occupied_len = 0;
    memcpy(report_read_buff.buff, block.buff, block.occupied_len);
    report_read_buff.crc = htons(crc16_xmodem(report_read_buff.buff, block.occupied_len));
    if (len)
        memcpy(len, &block.occupied_len, sizeof(*len));
    if (crc)
        memcpy(crc, &report_read_buff.crc, sizeof(*crc));
    return FDS_SUCCESS;
}

void report_start_sync_block(){
    startReportTimer(2);
}

void report_read_block_buff(uint8_t* pData, uint32_t* len){
    if(*len+report_read_buff.occupied_len > report_read_buff.buff_len){
        *len = report_read_buff.buff_len - report_read_buff.occupied_len;
    }

    if(*len == 0)
        return;

    memcpy(pData, report_read_buff.buff+report_read_buff.occupied_len, *len);
    report_read_buff.occupied_len += *len;
    NRF_LOG_INFO("report_read_block_buff savedcnt: %d, len = %d", report_read_buff.occupied_len,(*len));
}

void report_read_block_roll_back(uint32_t len){
    report_read_buff.occupied_len -= len;
}



ret_code_t report_init(void){
    // Only valid FDS headers are report entries. Ignore old external directories.
    memset(NIramCfg.sec_report_ids, 0, sizeof(NIramCfg.sec_report_ids));
    fds_record_desc_t desc = {0};
    fds_find_token_t token = {0};
    while (fds_record_find_by_key(REPORTS_KEY_START, &desc, &token) == FDS_SUCCESS){
        fds_flash_record_t record;
        if (fds_record_open(&desc, &record) != FDS_SUCCESS)
            continue;
        uint16_t file = record.p_header->file_id;
        const ST_REPORT_BUFF *block = record.p_data;
        if (file && file <= EACH_TYPE_REPORTS_MAX_COUNT &&
            record.p_header->length_words * 4 >= sizeof(uint16_t) + sizeof(ST_REPORT_HEAD) &&
            block->occupied_len == sizeof(ST_REPORT_HEAD) &&
            ((const ST_REPORT_HEAD *)block->buff)->report_id == file)
            NIramCfg.sec_report_ids[file / 8] |= 1u << (file % 8);
        fds_record_close(&desc);
    }

    uint16_t id = NIramCfg.cur_sec_report_id;
    ret_code_t ret = FDS_SUCCESS;
    if (has_report(id)){
        // A reset may have happened between the FDS commit and clearing RAM.
        if (NIramCfg.last_sec_report_key == fds_file_last_key(id))
            ret = save_report_buff(e_report_data_min_sec);
        if (ret == FDS_SUCCESS && NIramCfg.last_hrv_report_key == fds_file_last_key(id + EACH_TYPE_REPORTS_MAX_COUNT))
            ret = save_report_buff(e_report_data_hrv);
    }
    clear_monitor_report_ram();
    if (memcmp(g_NI_flash.sec_report_ids, NIramCfg.sec_report_ids, sizeof(NIramCfg.sec_report_ids)))
        persist_reports();
    return ret;
}

// FDS waits for flash events. Read the next block in the system task, never in the timer IRQ.
static void queue_next(void){
    static uint32_t event = (SYS_MODULE << 24) | (SYS_REPORT_NEXT << 16);
    sEvent tx = {SYS_QID, &event};
    next_pending = true;
    if (taskPush(&tx, false) != NRF_SUCCESS)
        startReportTimer(1);
}

void report_send_next(void){
    if (!next_pending)
        return;
    next_pending = false;
    if (report_start_read_block(report_read_buff.report_id, 0, NULL, NULL) != NRF_SUCCESS)
        report_read_buff.repeat_cnt = 0;
    startReportTimer(1);
}

void report_timeout_handler(void * p_context){
    if (!report_read_buff.report_id)
        return;
    if (next_pending){
        queue_next();
        return;
    }
    if(report_read_buff.repeat_cnt == 0){
        uint8_t d[20] = {0};
        d[0] = APP_GET_REPORT_BLOCK;
        d[1] = get_ble_msg_sn();
        d[2] = REPORT_BLOCK_SYNC_ERR;
        *((uint16_t*)(&d[3])) = report_read_buff.report_id;
        *((uint16_t*)(&d[5])) = report_read_buff.send_packet;
        ret_code_t ret = ring_notify(d, 20);
        if(ret != NRF_SUCCESS){
            startReportTimer(1);
            return;
        }

        stopReportTimer();
        return;
    }

    uint16_t mtu = ring_max_len();
    if (mtu <= 1 || mtu > 300){
        report_read_buff.repeat_cnt--;
        startReportTimer(1);
        return;
    }

    uint8_t pData[300] = {0};
    pData[0] = RING_SYNC_REPORT_BLOCK;
    uint32_t len = mtu - 1;
    report_read_block_buff(&pData[1], &len);
    if(len == 0){
        static uint8_t d[20] = {0};
        d[0] = APP_GET_REPORT_BLOCK;
        d[1] = get_ble_msg_sn();
        d[2] = CMD_SUCCESS;
        *((uint16_t*)(&d[3])) = report_read_buff.report_id;
        *((uint16_t*)(&d[5])) = report_read_buff.send_packet;
        *((uint16_t*)(&d[7])) = report_read_buff.crc;
        ret_code_t ret1 = ring_notify(d, 20);
        if(ret1 != NRF_SUCCESS){
            if(ret1 != NRF_ERROR_RESOURCES){
                report_read_buff.repeat_cnt--;
            }
            
            startReportTimer(1);
            return;
        }
        NRF_LOG_INFO("-- notify 0x12 succ report id %d,send packet %d\r\n", report_read_buff.report_id, report_read_buff.send_packet);

        if (report_read_buff.sendmode && report_read_buff.send_packet < report_read_buff.packet_cnt)
            queue_next();
        else
            stopReportTimer();
        return;
    }

    NRF_LOG_INFO("notify report id %d,send packet %d,len %d", report_read_buff.report_id, report_read_buff.send_packet, len+1);
    ret_code_t ret = ring_notify(pData, len+1);
    if(ret == NRF_ERROR_RESOURCES){
        NRF_LOG_INFO("notify report error : NRF_ERROR_RESOURCES");
    }
    if(ret != NRF_SUCCESS){
        NRF_LOG_INFO("notify report error, code is %d",ret);
        report_read_block_roll_back(len);
        if(ret != NRF_ERROR_RESOURCES){
            report_read_buff.repeat_cnt--;
        }
    }else{
        NRF_LOG_INFO("notify succ report id %d,send packet %d,len %d", report_read_buff.report_id, report_read_buff.send_packet, len+1);
        report_read_buff.repeat_cnt = REPORT_BLOCK_SYNC_REPEAT_CNT_MAX;
    }
    
    startReportTimer(1);
}