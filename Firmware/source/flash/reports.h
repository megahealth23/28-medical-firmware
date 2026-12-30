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
 * @param[out] bytes Optional total payload length, including each 8-byte
 *                   record header, excluding FDS metadata and BLE framing.
 * @return Total number of FDS records in this snapshot,
 *         or zero if the report is unavailable.
 */
uint16_t report_start_read_file(uint16_t report_id, uint32_t *bytes);

/**@brief Prepare APP_GET_REPORT_ALL (0x13) from key 1.
 *
 * Reuse the snapshot selected by 0x11. If none exists, select file 1.
 * On success call report_start_sync_block() to start the timer.
 * @retval FDS_SUCCESS           First block ready.
 * @retval REPORT_ERR_ID_INVALID No readable report.
 * @return Record read or validation error on failure.
 */
ret_code_t report_start_read_all(void);

/**@brief Read one complete record including its 8-byte version/count header.
 * @param[in] report_id   File selected by report_start_read_file().
 * @param[in] report_key  One-based key, or zero for streaming the next key.
 * @param[out] pLen       Optional payload size in bytes.
 * @param[out] pCrc       Optional 16-bit byte sum, high byte first on the wire.
 * @return FDS_SUCCESS when ready, otherwise an ID, key or record read error.
 */
ret_code_t report_start_read_block(uint16_t report_id, uint16_t report_key, uint16_t* pLen, uint16_t* pCrc);
//void report_read_block_buff(uint8_t* pData, uint32_t* len);
/**@brief Erase the entire report file, including entries after a snapshot. */
ret_code_t reports_clear_all(void);

/**@brief Acknowledge the last snapshot and shift all newer keys down to 1.
 * @param[in] report_id File ID acknowledged by APP_DELETE_REPORT (0x15).
 * @return FDS_SUCCESS on success, otherwise an ID or storage error.
 */
ret_code_t report_remove(uint16_t report_id);
/**@brief Append a statistics or mode entry and wait for FDS completion. */
ret_code_t report_append(const ST_REPORT_DATA *data);

/**@brief Start BLE transmission of the selected block.
 *
 * Send 0x14 fragments and a 0x12 trailer per key via Notify. For 0x13,
 * queue subsequent reads in SYS_REPORT_NEXT and indicate completion once
 * the last trailer has been accepted by the BLE stack.
 */
void report_start_sync_block(void);
/**@brief Check the contiguous free space reserve and remaining key range. */
bool is_flash_full(void);
/**@brief Retry the space check after garbage collection if necessary. */
bool report_storage_full(void);
/**@brief Return file ID 1 when the report contains at least one record. */
uint16_t get_current_sec_report_id(void);
#endif
