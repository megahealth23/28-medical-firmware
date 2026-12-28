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

#include <stddef.h>
#include <string.h>

#define REPORT_BLOCK_SYNC_REPEAT_CNT_MAX 20
#define REPORT_FREE_RESERVE 2046u

typedef struct st_report_read_buff{
    uint8_t buff[REPORT_RECORD_MAX_LEN];
    uint16_t crc;

    uint16_t buff_len;
    uint16_t occupied_len;
    uint16_t report_id;
    uint16_t repeat_cnt;

    uint16_t sendmode;
    uint16_t send_packet;
    uint16_t packet_cnt; // Last key in the snapshot acknowledged by APP_DELETE_REPORT
} ST_REPORT_READ_BUFF;

static ST_REPORT_READ_BUFF report_read_buff;
static volatile bool next_pending;
static ST_REPORT_RECORD s_write_record __attribute__((aligned(4)));
static uint16_t write_key;
static bool ready, storage_changed, full;

static uint32_t record_size(const ST_REPORT_RECORD *r){
    return offsetof(ST_REPORT_RECORD, data) + r->count * sizeof(ST_REPORT_DATA);
}

static ret_code_t read_record(uint16_t key, ST_REPORT_RECORD *r){
    uint32_t size = sizeof(*r);
    ret_code_t ret = fds_m_read(REPORT_FILE_ID, key, (uint8_t *)r, &size);
    if (ret != FDS_SUCCESS)
        return ret;
    if (size < offsetof(ST_REPORT_RECORD, data) || r->version != REPORT_RECORD_VERSION ||
        !r->count || r->count > REPORT_DATA_MAX_COUNT || size != record_size(r))
        return NRF_ERROR_INVALID_DATA;
    return FDS_SUCCESS;
}

static void reset_reader(void){
    if (report_read_buff.report_id)
        stopReportTimer();
    next_pending = false;
    memset(&report_read_buff, 0, sizeof(report_read_buff));
}

ret_code_t report_init(void){
    reset_reader();
    ready = false;
    ret_code_t scan = fds_file_last_key(REPORT_FILE_ID, &write_key);
    if (scan != FDS_SUCCESS)
        return scan;
    if (write_key > REPORT_KEY_MAX)
        return REPORT_ERR_KEY_INVALID;
    memset(&s_write_record, 0, sizeof(s_write_record));
    if (write_key){
        ret_code_t ret = read_record(write_key, &s_write_record);
        if (ret != FDS_SUCCESS)
            return ret;
    }
    ready = true;
    storage_changed = true;
    full = false;
    return FDS_SUCCESS;
}

uint16_t get_current_sec_report_id(void){
    return ready && write_key ? REPORT_FILE_ID : INVALID_REPORT_ID;
}

static bool need_new_key(void){
    return write_key == report_read_buff.packet_cnt ||
           s_write_record.count == REPORT_DATA_MAX_COUNT;
}

bool is_flash_full(void){
    return !ready || (write_key >= REPORT_KEY_MAX && need_new_key()) ||
           fds_m_free_space() <= REPORT_FREE_RESERVE;
}

bool report_storage_full(void){
    if (storage_changed){
        storage_changed = false;
        full = is_flash_full();
        if (full && ready && !(write_key >= REPORT_KEY_MAX && need_new_key()))
            full = fds_m_gc() != FDS_SUCCESS || is_flash_full();
    }
    return full || !ready;
}

ret_code_t report_append(const ST_REPORT_DATA *data){
    if (!data)
        return NRF_ERROR_NULL;
    if (report_storage_full())
        return FDS_ERR_NO_SPACE_IN_FLASH;

    // Never update a key included in the latest APP snapshot.
    bool fresh = need_new_key();
    uint16_t key = write_key + (fresh ? 1 : 0);
    ST_REPORT_RECORD next __attribute__((aligned(4))) = {0};
    if (!fresh)
        next = s_write_record;
    next.version = REPORT_RECORD_VERSION;
    next.data[next.count++] = *data;
    ret_code_t ret = fds_m_write((uint8_t *)&next, record_size(&next), REPORT_FILE_ID, key);
    // Retry a rejected enqueue once. A failed enqueue never committed a record.
    if (ret == FDS_ERR_NO_SPACE_IN_QUEUES || ret == FDS_ERR_BUSY)
        ret = fds_m_write((uint8_t *)&next, record_size(&next), REPORT_FILE_ID, key);
    storage_changed = true;
    if (ret == FDS_SUCCESS){
        s_write_record = next;
        write_key = key;
    }
    return ret;
}

ret_code_t reports_clear_all(void){
    reset_reader();
    ready = false;
    ret_code_t ret = fds_m_del_file(REPORT_FILE_ID);
    if (ret != FDS_SUCCESS && ret != FDS_ERR_NOT_FOUND)
        return ret;
    ret = report_init();
    return ret == FDS_SUCCESS ? fds_m_gc() : ret;
}

ret_code_t report_remove(uint16_t id){
    uint16_t end = report_read_buff.packet_cnt;
    if (!ready || id != REPORT_FILE_ID || !end || end > write_key)
        return REPORT_ERR_ID_INVALID;
    if (end == write_key)
        return reports_clear_all();

    // The APP acknowledges the entire last snapshot. Copy in ascending order:
    // every destination is below its source, even when ranges overlap.
    reset_reader();
    ready = false;
    uint16_t remaining = write_key - end;
    ST_REPORT_RECORD record __attribute__((aligned(4)));
    for (uint16_t key = 1; key <= remaining; ++key){
        ret_code_t ret = read_record(end + key, &record);
        if (ret != FDS_SUCCESS)
            return ret;
        ret = fds_m_write((uint8_t *)&record, record_size(&record), REPORT_FILE_ID, key);
        if (ret != FDS_SUCCESS)
            return ret;
        wdt_feed();
    }
    // Remove obsolete keys from the end, keeping the live prefix contiguous.
    for (uint16_t key = write_key; key > remaining; --key){
        ret_code_t ret = fds_m_del_key(REPORT_FILE_ID, key);
        if (ret != FDS_SUCCESS)
            return ret;
        wdt_feed();
    }
    write_key = remaining;
    ready = true;
    storage_changed = true;
    return fds_m_gc();
}

uint16_t report_start_read_file(uint16_t id){
    if (id != REPORT_FILE_ID || !ready || !write_key)
        return 0;
    reset_reader();
    report_read_buff.report_id = id;
    report_read_buff.packet_cnt = write_key;
    storage_changed = true;
    return write_key;
}

ret_code_t report_start_read_block(uint16_t id, uint16_t key, uint16_t *len, uint16_t *crc){
    if (!id || id != report_read_buff.report_id)
        return REPORT_ERR_ID_INVALID;
    uint16_t packet = key ? key : report_read_buff.send_packet + 1;
    if (!packet || packet > report_read_buff.packet_cnt)
        return REPORT_ERR_KEY_INVALID;

    stopReportTimer();
    next_pending = false;
    ST_REPORT_RECORD block;
    ret_code_t ret = read_record(packet, &block);
    if (ret != FDS_SUCCESS)
        return ret;

    report_read_buff.sendmode = key == 0;
    report_read_buff.send_packet = packet;
    report_read_buff.repeat_cnt = REPORT_BLOCK_SYNC_REPEAT_CNT_MAX;
    report_read_buff.buff_len = record_size(&block);
    report_read_buff.occupied_len = 0;
    memcpy(report_read_buff.buff, &block, report_read_buff.buff_len);
    report_read_buff.crc = htons(crc16_xmodem(report_read_buff.buff, report_read_buff.buff_len));
    if (len)
        memcpy(len, &report_read_buff.buff_len, sizeof(*len));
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