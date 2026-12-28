#ifndef __REPORTS_H__
#define  __REPORTS_H__

#include <sdk_common.h>
#include "core_cm4.h"
#include "fds.h"
#include "reports_def.h"


/**@brief Initialize the reports module after FDS initialization.
 *
 * Find the last key in file 1 and restore its current record in RAM.
 *
 * @retval FDS_SUCCESS  Record restored or file empty.
 * @return Error code if the current record cannot be loaded.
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
 * Freeze the returned key range. New entries go into a later record.
 *
 * @param[in] report_id  ID of the report to read (REPORT_FILE_ID).
 *
 * @return Total number of FDS records in this snapshot,
 *         or zero if the report is unavailable.
 */
uint16_t report_start_read_file(uint16_t report_id);
/**@brief Read one complete record including its 8-byte version/count header.
 * @param[in] report_key  One-based key, or zero for streaming the next key.
 * @param[out] pLen       Optional payload size in bytes.
 * @param[out] pCrc       Optional wire-order XMODEM CRC.
 */
ret_code_t report_start_read_block(uint16_t report_id, uint16_t report_key, uint16_t* pLen, uint16_t* pCrc);
//void report_read_block_buff(uint8_t* pData, uint32_t* len);
/**@brief Erase the entire report file, including entries after a snapshot. */
ret_code_t reports_clear_all(void);
/**@brief Acknowledge the last snapshot and shift all newer keys down to 1. */
ret_code_t report_remove(uint16_t report_id);
/**@brief Append a statistics or mode entry and wait for FDS completion. */
ret_code_t report_append(const ST_REPORT_DATA *data);
/**@brief Start BLE transmission of the selected block. */
void report_start_sync_block(void);
/**@brief Check the contiguous free space reserve and remaining key range. */
bool is_flash_full(void);
/**@brief Retry the space check after garbage collection if necessary. */
bool report_storage_full(void);
/**@brief Return file ID 1 when the report contains at least one record. */
uint16_t get_current_sec_report_id(void);
#endif
