/* The clocks of the test programs. */

#include <fsl_clock.h>
#include <fsl_gpio.h>
#include <fsl_iocon.h>
#include <fsl_power.h>

#define CORE_HZ 96000000

/* Run the core at 96 MHz from the FRO, as NXP's BOARD_BootClockFROHF96M
 * does. */
static inline void clock_init(void) {
    POWER_DisablePD(kPDRUNCFG_PD_FRO192M);
    CLOCK_SetupFROClocking(12000000);
    CLOCK_AttachClk(kFRO12M_to_MAIN_CLK);
    CLOCK_SetupFROClocking(CORE_HZ);
    POWER_SetVoltageForFreq(CORE_HZ);
    CLOCK_SetFLASHAccessCyclesForFreq(CORE_HZ);
    CLOCK_SetClkDiv(kCLOCK_DivAhbClk, 1, false);
    CLOCK_AttachClk(kFRO_HF_to_MAIN_CLK);
}
