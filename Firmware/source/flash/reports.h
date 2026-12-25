#ifndef __REPORTS_H__
#define  __REPORTS_H__

#include <sdk_common.h>
#include "core_cm4.h"
#include "fds.h"
#include "reports_def.h"


/**@brief Initialize the reports module after FDS initialization.
 *
 * Rebuild the report list from FDS headers and flush pending data
 * retained across a reset when the stored record keys still match.
 *
 * @retval FDS_SUCCESS  No pending write failed.
 * @return Error code if a pending block could not be saved.
 */
ret_code_t report_init(void);

/**@brief Load the next pending report block from the system task.
 *
 * Called for SYS_REPORT_NEXT to keep FDS reads out of the timer interrupt.
 */
void report_send_next(void);

/**@brief Start reading a report and reset the previous transfer.
 *
 * Select the report for subsequent calls to report_start_read_block().
 * Blocks are ordered by report header, second-by-second data, then HRV data.
 *
 * @param[in] report_id  ID of the report to read (1 to 255).
 *
 * @return Total number of BLE blocks, including the report header,
 *         or zero if the report is unavailable.
 */
uint16_t report_start_read_file(uint16_t report_id);
ret_code_t report_start_read_block(uint16_t report_id, uint16_t report_key, uint16_t* pLen, uint16_t* pCrc);
//void report_read_block_buff(uint8_t* pData, uint32_t* len);
ret_code_t reports_clear_all(void);
ret_code_t report_remove(uint16_t report_id);
ret_code_t report_sec_stop(E_REPORT_TYPE type, E_REPORT_END_TYPE end_type, uint16_t *report_id);
ret_code_t report_push_data_hrv(uint8_t* rr, uint16_t length, E_REPORT_TYPE type);
ret_code_t report_push_data_sec(uint8_t hr, int8_t temp, uint8_t acc, uint8_t spo2, uint16_t step, E_REPORT_TYPE type);
void clear_monitor_report_ram();
void clear_daily_report_ram();
void report_start_sync_block();
bool is_flash_full();
bool report_storage_full(void);
ret_code_t report_push_data_daily(uint8_t hr, uint8_t temp, uint8_t acc, uint8_t spo2, uint16_t step, uint8_t eletric);
ret_code_t report_push_data_daily_hrv(uint8_t* rr, uint16_t length, E_REPORT_TYPE type);
ret_code_t report_daily_stop(E_REPORT_END_TYPE end_type);
ret_code_t report_daily_save();
uint16_t get_current_sec_report_id();
#endif
