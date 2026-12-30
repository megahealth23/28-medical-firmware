#pragma once
#include <stdint.h>
#include <stdbool.h>

/**@brief Restore this UTC window or start a new one after reset. */
void report_statistics_init(uint32_t now);
/**@brief Close the previous statistics window before processing mode changes. */
void report_statistics_poll(uint32_t now);
/**@brief Record entry into the actual mode without clearing accumulated samples. */
void report_statistics_mode(uint32_t now, uint8_t mode);
/**@brief Count one second of PS operation and wear state. */
void report_statistics_second(bool offhand);
/**@brief Accumulate a new uncompressed accelerometer deviation. */
void report_statistics_acc(uint16_t value);
/**@brief Accumulate heart rate, encoded SpO2 and breaths/min independently. Zero means unavailable. */
void report_statistics_optical(uint8_t hr, uint8_t spo2, uint8_t breathrate);
/**@brief Accumulate one successful temperature conversion in the existing format. */
void report_statistics_temp(uint8_t value);
/**@brief Accumulate a nonzero PS pressure pair while worn. Calibration is handled by the caller. */
void report_statistics_update_bp(uint8_t sbp, uint8_t dbp);
