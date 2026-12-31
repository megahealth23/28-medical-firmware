#ifndef __STATE_MODULE_H__
#define __STATE_MODULE_H__

#include "state_module_def.h"
#include "inner_flash_ram.h"
#include "ring_afe.h"

#define MODULE_FUNC_DEF(_module)                    \
    ret_code_t _module##_init();                    \
    void _module##_uninit(E_REPORT_END_TYPE e_end); \
    uint8_t _module##_type();                       \
    void _module##_process_sys(void* pMsg);         \
    void _module##_process_i2c(void* pMsg);         \
    bool _module##_process_ble(uint8_t *pR, uint8_t *out);   \
    void _module##_set_adv_data(uint8_t *data);
    
extern uint8_t accval;
extern NIRAM_t NIramCfg;
extern uint32_t s_sys_module_evt;

MODULE_FUNC_DEF(LP)
MODULE_FUNC_DEF(CHARG)
MODULE_FUNC_DEF(PS)
#ifdef PS_BP_EXPERIMENT
/**@brief Refresh BP on local period change or active calibration update (UINT8_MAX for clock only). */
void ps_bp_refresh(uint8_t updated_slot);
#endif
MODULE_FUNC_DEF(DAILY)
//MODULE_FUNC_DEF(base_module)

#endif