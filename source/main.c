/*
 * John Yu
 * byu9@ncsu.edu
 * 2/18/2025
 */


#include "pru_periph.h"
#include <stddef.h>


/*
 * Bug catcher
 */
static void unrecoverable_error(void);
#define ASSERT(COND) \
    if (!(COND)) { \
        unrecoverable_error(); \
    }


/*
 * When PRU internal PINMUX is set to sigma-delta demodulator mode, the CPU registers R30 and
 * R31 are connected to the PRU demodulator circuits.
 *
 * Special directives on TI-PRU compilers. The compiler will always allocate these two variables
 * in the corresponding registers. See 5.7.2 on PRU Compiler User Guide SPRUHV7B.
 */
volatile register unsigned int __R30;
volatile register unsigned int __R31;

/*
 * A third order comb filter with 28-bit arithmetic.
 */
struct third_order_comb
{
    uint32_t delayed1;
    uint32_t delayed2;
    uint32_t delayed3;
};

static void initialize_third_order_comb(struct third_order_comb *const filter)
{
    filter->delayed1 = 0;
    filter->delayed2 = 0;
    filter->delayed3 = 0;
}

static uint32_t update_third_order_comb(struct third_order_comb *const filter, const uint32_t input)
{
    const uint32_t mask_28b = 0x0FFFFFFF;

    const uint32_t subtractor1 = (input - filter->delayed1) & mask_28b;
    const uint32_t subtractor2 = (subtractor1 - filter->delayed2) & mask_28b;
    const uint32_t subtractor3 = (subtractor2 - filter->delayed3) & mask_28b;
    const uint32_t output = subtractor3;

    // Updates delay blocks.
    filter->delayed1 = input;
    filter->delayed2 = subtractor1;
    filter->delayed3 = subtractor2;

    return output;
}

static void pru_enable_circuit_clocks(void)
{
    PRU_CFG->CGR_REG_bit.BOTTOM_HALF_CLK_GATE_EN = 1;
    PRU_CFG->CGR_REG_bit.TOP_HALF_CLK_GATE_EN = 1;

    /* SD Clock output Setup
     * EGPO Shift out: rate set by two cascaded dividers fed by ICSSG_CORE_CLK, configured in PRU_ICSSG CFG
     * Shift out supports two clock submodules: Free Running clock (default) and fixed clock
     *     PRU0_CLOCKOUT is a free running clock, goes out of PRU<n>_CLOCKOUT?
     *     For speed see table 6-391
     *    Free running clock mode: "shift operation will continue until PRU0_ENABLE_SHIFT is cleared.
     *    TRM 4.5.2.2.3.4.2.1 says R30.bit31 = 0x1 will "enable shift" (start clock?)
     */

   /* Set Shift out Divisors, must be done before enabling shift out mode*/
   // This should be 10 Mhz per Table 6-391
   PRU_CFG->GPCFG0_REG_bit.PRU0_GPO_DIV0 = 0x12;
   PRU_CFG->GPCFG0_REG_bit.PRU0_GPO_DIV1 = 0x02;

   // Enable shift-out mode, this should send a clock signal out of PRU0_GPO1
   // Should happen well before setting PRU GPIO MUX to SD
   //       per TRM 6.4.5.2.2.3.5.1
   PRU_CFG->GPCFG0_REG_bit.PRU0_GPO_MODE = 1;
}


/*
 * Sigma-Delta Demodulator Related
 */
static void pru_enable_circuit_clocks(void);
static void pru_use_sigma_delta_pin_mode(void);
static void pru_use_sigma_delta_channel0(void);
static void pru_use_sigma_delta_channel1(void);
static void pru_reset_sigma_delta_channel(const uint32_t channel);
static void pru_enable_all_sigma_delta_channels(void);
static uint32_t pru_wait_for_sigma_delta_accumulator(const uint32_t channel);

#define EXPERIMENT_BUFFER_SIZE  (1024)

__attribute__((section(".noinit")))
volatile static uint32_t signal_buffer[EXPERIMENT_BUFFER_SIZE];

void main(void)
{
    /*
     * Device PINMUX Configurations
     *
     * Since the PRU firmware does not yet have the ability to access device pin configuration
     * registers, we assume the device pins have been configured through Linux or using the
     * firmware on the Cortex-R5 as follows:
     *
     * | Signal           | PADCONFIG Address | PADCONFIG Value | MUX Mode | BGA Ball | EVM PRU Connector |
     * | SD1_CLKIN (GPI2) | 0x000F4168 (90)   | 0x00250001      | 1        | U2       | 15                |
     * | SD1_DATA  (GPI3) | 0x000F416C (91)   | 0x00250001      | 1        | V2       | 16                |
     * | SHIFTOUT  (GPO1) | 0x000F4164 (89)   | 0x00014000      | 0        | R4       | 14                |
     */

    struct third_order_comb comb_stage;
    initialize_third_order_comb(&comb_stage);


    pru_enable_circuit_clocks();


    // Enable Sigma delta mode
    pru_use_sigma_delta_pin_mode();

    pru_use_sigma_delta_channel1();

    // pru_reset_sigma_delta_channel(0);
    pru_reset_sigma_delta_channel(1);
    pru_enable_all_sigma_delta_channels();

    uint16_t buffer_index = 0;
    for (;;)
    {
        const uint32_t accumulator = pru_wait_for_sigma_delta_accumulator(1);
        const uint32_t demodulated = update_third_order_comb(&comb_stage, accumulator);

        signal_buffer[buffer_index] = demodulated;

        // Account for both DC gains, one in modulator, one after CIC filter
        ++buffer_index;
        buffer_index %= EXPERIMENT_BUFFER_SIZE;
    }
}



static void unrecoverable_error(void)
{
    for (;;)
    {
        // Intentionally left blank
    }
}




/*
 * For an explanation of the activities in the following subroutines, see
 * section 6.4.5.2.2.3.5.4 in reference manual SPRUIM2H.
 */


static void pru_use_sigma_delta_pin_mode(void)
{
    /*
     * We configure the PRU internal PINMUX in sigma-delta demodulator mode.
     *
     * It is described in Section 6.4.5.2.2.3.5.1 in reference manual SPRUIM2H that the PRU
     * internal PINMUX must be set to 3 to enable the sigma-delta pin configuration. There are 8
     * sigma-delta demodulator channels and on each channel, both the sigma-delta clock and data
     * are inputs. If Manchester encoding mode is configured, the sigma-delta clock is superimposed
     * onto the data by the modulators, allowing the demodulators to use a specialized circuit to
     * recover the clocks. At this time we do not use Manchester encoding and a clock signal must
     * be provided to the demodulator circuit and the external modulator chip.
     */

    // Configures PRU internal PINMUX to signma-delta demodulator mode.
    PRU_CFG->GPCFG0_REG_bit.PR1_PRU0_GP_MUX_SEL = 3;
}

static void pru_use_sigma_delta_channel0(void)
{
    /*
     * Sigma-delta demodulator channel 0 configuration
     *
     * Step 1: Configure clock sources, accumulator source, and sample size.
     */

    // Step 1A: Select demodulator channel clock source
    // Selects clock input 0 as clock of channel 0.
    PRU_CFG->PRU0_SD_CLK_SEL_REG0_bit.PRU0_SD_CLK_SEL0 = 1;

    // Step 1B: Configure clock polarity.
    // The sigma-delta accumulator is updated on the rising edge of the clock.
    PRU_CFG->PRU0_SD_CLK_SEL_REG0_bit.PRU0_SD_CLK_INV0 = 0;

    // Step 1C: Select which accumulator to access.
    // Connects accumulator 3 to register R31.
    PRU_CFG->PRU0_SD_CLK_SEL_REG0_bit.PRU0_SD_ACC_SEL0 = 0;

    // Step 1D: Select how often the accumulator shadow is updated.
    // We update the accumulator shadow register every 128 samples, corresponding to a down-sample
    // ratio of 128.
    PRU_CFG->PRU0_SD_SAMPLE_SIZE_REG0_bit.PRU0_SD_SAMPLE_SIZE0 = 127; // Updates every 128 samples
}

static void pru_use_sigma_delta_channel1(void)
{
    /*
     * Sigma-delta demodulator channel 1 configuration
     *
     * Step 1: Configure clock sources, accumulator source, and sample size.
     */

    // Step 1A: Select demodulator channel clock source
    // Selects clock input 1 as clock of channel 1.
    PRU_CFG->PRU0_SD_CLK_SEL_REG1_bit.PRU0_SD_CLK_SEL1 = 1; // Expect clock signal at SD1_CLK

    // Step 1B: Configure clock polarity.
    // The sigma-delta accumulator is updated on the rising edge of the clock
    PRU_CFG->PRU0_SD_CLK_SEL_REG1_bit.PRU0_SD_CLK_INV1 = 0;

    // Step 1C: Select which accumulator to access.
    // Connects accumulator 3 to register R31.
    PRU_CFG->PRU0_SD_CLK_SEL_REG1_bit.PRU0_SD_ACC_SEL1 = 0;

    // Step 1D: Select how often the accumulator shadow is updated.
    // We update the accumulator shadow register every 128 samples, corresponding to a down-sample
    // ratio of 128.
    PRU_CFG->PRU0_SD_SAMPLE_SIZE_REG1_bit.PRU0_SD_SAMPLE_SIZE1 = 127;
}

static void pru_reset_sigma_delta_channel(const uint32_t channel)
{
    /*
     * Step 2: Reinitialize channels
     */

    // Step 2A: Select channel by writing to R30[29:26].
    __R30 = (__R30 & ~(0xF << 26)) | (channel << 26);

    // Step 2B: Delay at least 1 PRU cycle.
    __asm volatile("\n\t NOP");

    // Step 2C: Reinitialize selected channel by setting R31[23].
    __R31 |= 1 << 23;
}

static void pru_enable_all_sigma_delta_channels(void)
{
    /*
     * Step 3: Enables all channels by setting R30[25].
     */
    __R30 |= 1 << 25;
}

static uint32_t pru_wait_for_sigma_delta_accumulator(const uint32_t channel)
{
    ASSERT(channel <= 8);

    /*
     * Step 4: Select channel by writing to R30[29:26]
     */
    __R30 = (__R30 & ~(0xF << 26)) | (channel << 26);

    // Step 4A: Wait for accumulator data to be ready by polling R31[28].
    while (!(__R31 & (1 << 28)))
    {
        // Step 4B: Wait for at least 1 PRU cycle before polling again.
        __asm volatile("\n\t NOP");
    }

    // Step 4C: Read accumulator data from R31[27:0]
    const uint32_t accumulator_value = __R31 & 0x0FFFFFFF;

    //NOTE: See how above, the read data includes bit 24, but below, bit 24
    // is reset. __R31 must be different "circuits" depending on if you're reading
    // or writing.

    // Step 4D: Clear shadow update flag by setting R31[24]
    __R31 |= 1 << 24;

    return accumulator_value;
}

/* Other Notes
 *
 * Device PINMUX Configurations
 * | PRG0_ECAP0_IN_APWM_OUT | 0x000F41FC (127)  | 0x00010008      | 8        | R2       | 32                |
 */
/* ECAP Setup
 * ECAP_CAP1 (Offset 8h) stores PWM Period  (counts up)
 * ECAP_CAP2 (Offset Ch) stores PWM Compare ("on" time; output high when PRD < CMP, low when PRD >= CMP, APWMPOL == 0 (active-high mode))
 * ECAP_CAP3 (Offset 10h)shadows CAP1
 * ECAP_CAP4 (Offset 14h)shadows CAP2
 *
 * ECAP_ECCTRL
 * Bit 26   APWMPOL  0h      APWM output is active high
 * Bit 25   CAP_APWM 1h(maybe 2h??) APWM Mode, TSCNT resets to PRD, Shadow loading of CAP1,2 allowed, disables loading timestamps, APWMPin is output
 * Bit 23-22 SYNCO_SEL 2h       disable SyncOout
 * Bit 21   SYNCI_EN 0h         disable SyncIn
 */

//    PRU_ECAP->CAP1 = 200U; // Assuming 200 MHz clock, want a 1 MHz period
//    PRU_ECAP->CAP2 = 100U; // 50% Duty Cycle
//
//    PRU_ECAP->CNTPHS = 0x0; // No phase offset
//
//    PRU_ECAP->ECCTL2_ECCTL1_bit.CAP_APWM = 0x1; // ECAP Operated in APWM Mode
/*From Table 12-4299 in the TRM:
 *
 *
 */

//    PRU_ECAP->ECCTL2_ECCTL1_bit.APWMPOL = 0x1; // Active High
//    PRU_ECAP->ECCTL2_ECCTL1_bit.SYNCI_EN = 0x1; // EC_DISABLE
//    PRU_ECAP->ECCTL2_ECCTL1_bit.SYNCO_SEL = 0x2; //EC_SYNCO_DIS
//    PRU_ECAP->ECCTL2_ECCTL1_bit.TSCNTSTP = 0x1; // EC_RUN
