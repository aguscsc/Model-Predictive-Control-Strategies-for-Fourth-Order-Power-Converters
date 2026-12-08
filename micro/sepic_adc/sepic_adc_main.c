//#############################################################################
//
// FILE:   sepic_adc_main.c   (project sepic_adc)
//
// PWM + measurement of the SEPIC state variables.
//   - EPWM1A on GPIO0 (LaunchPad J4 pin 40), 100 kHz, up-down (centered) count
//   - EPWM1 SOCA at counter = period (centre of the off-time) starts ALL the
//     ADC conversions below at the same instant
//   - ADCA INT1 ISR (once per PWM period) reads every channel, converts it to
//     physical units and updates the duty -> the control law goes here (step 3)
//   - Heartbeat LED on GPIO31 (yellow on this board)
//   - Serial port (SCI-A -> XDS100v2 COM port, /dev/ttyUSB1), 115200 8N1:
//       c          capture CAP_N consecutive samples of iL1, iL2, vCs, vo
//                  (raw ADC counts, one per PWM period) and send them
//                  between CAP_BEGIN / CAP_END lines (see "CAPTURE" below)
//       d <pct>    fix the duty by hand, e.g. "d 63.9" (pot ignored)
//       p          back to pot control
//       ?          status: duty, mode, ISR / error counters
//     PC side: micro/tools/sepic_capture.py saves a capture as .mat + .csv
//
// ADC channels are MODULAR: each measured variable has its own block in the
// "MEASUREMENTS" section (pin, ADC, scaling). To add a variable:
//   1. copy a block, change name / pin / gain
//   2. add &name to the senses[] list right below the blocks
// Everything else (ADC power-up, SOC setup, reading, scaling) is generic.
//
// LaunchPad ADC reference: VREFHI = 3.0 V (REF5030 on the board), so an input
// reads full scale (4095) at 3.0 V. NEVER put more than 3.3 V on an ADC pin.
//
// Build with configuration CPU1_LAUNCHXL_RAM (defines _LAUNCHXL_F28379D so
// device.h uses the LaunchPad's 10 MHz crystal -> SYSCLK = 200 MHz).
// SysConfig is NOT used; all peripherals are configured with driverlib.
//
// Based on TI C2000Ware empty_driverlib_project (BSD-3-Clause, (C) TI).
//#############################################################################

#include "driverlib.h"
#include "device.h"
#include <stdlib.h>

//
// PWM parameters
//
#define PWM_FREQ_HZ   100000UL
#define EPWM_CLK_HZ   (DEVICE_SYSCLK_FREQ / 2U)               // 100 MHz (EPWMCLKDIV = /2)
#define TBPRD_VAL     (EPWM_CLK_HZ / (2U * PWM_FREQ_HZ))      // up-down -> 500 counts

#define DUTY_MAX      0.9f                                    // SEPIC: never near D = 1

//
// Serial parameters
//
#define SCI_BAUD      115200UL
#define LINE_MAX      16U

//
// ADC common parameters
//
#define ADC_VREF          3.0f                       // LaunchPad VREFHI (REF5030)
#define ADC_COUNTS        4096.0f                    // 12-bit
#define ADC_V_PER_COUNT   (ADC_VREF / ADC_COUNTS)    // 0.732 mV per count

#define ACQPS_SENSOR      49U     // S/H = 50 SYSCLK = 250 ns  (low-impedance source, e.g. INA240)
#define ACQPS_SLOW        99U     // S/H = 100 SYSCLK = 500 ns (high-impedance source, e.g. pot, divider)

//
// One measured signal
//
typedef struct
{
    uint32_t          adcBase;      // ADCA_BASE, ADCB_BASE, ...
    uint32_t          resultBase;   // ADCARESULT_BASE, ...
    ADC_Channel       channel;      // ADC_CH_ADCINx
    ADC_SOCNumber     soc;          // SOC slot inside that ADC (unique per ADC)
    uint16_t          acqps;        // sample window, SYSCLK cycles - 1
    float             gain;         // physical units per ADC count  (editable in debugger)
    float             offset;       // physical units subtracted     (editable in debugger)
    volatile uint16_t raw;          // last result, 0..4095
    volatile float    value;        // last value in physical units (A, V, ...)
} AdcSense;

//#############################################################################
//
// MEASUREMENTS  -- one block per variable
//
// The three ADC modules (A, B, C) convert in parallel, so channels on
// different modules are sampled at exactly the same instant; a second
// channel on the same module is sampled ~0.5 us later.
//
//#############################################################################

//-----------------------------------------------------------------------------
// iL1 : input inductor current (L1)  [A]
//   INA240A1 (20 V/V) across R_c1 = 50 mOhm  ->  1 V/A
//   REF1 = GND, REF2 = V+ (3.3 V)  ->  0 A reads V+/2 = 1.65 V (bidirectional)
//   I = (Vadc - 1.65) / 1  ->  range about -1.65 A .. +1.35 A (ADC tops at 3.0 V)
//   Board connector "iL1"  ->  LaunchPad J3 pin 29  (ADCINA2)
//-----------------------------------------------------------------------------
#define IL1_V_PER_A   (20.0f * 0.050f)
#define IL1_ZERO_V    1.65f                     // output at 0 A = V+/2 (fine-tune: iL1.offset)
AdcSense iL1 = {
    ADCA_BASE, ADCARESULT_BASE, ADC_CH_ADCIN2, ADC_SOC_NUMBER0, ACQPS_SENSOR,
    ADC_V_PER_COUNT / IL1_V_PER_A,      // gain   [A/count]
    IL1_ZERO_V / IL1_V_PER_A          // offset [A]  (1.65 A <-> 1.65 V)
};

//-----------------------------------------------------------------------------
// iL2 : output-side inductor current (L2)  [A]
//   INA240A1 (20 V/V) across R_c2 = 50 mOhm  ->  1 V/A
//   REF1 = GND, REF2 = V+ (3.3 V)  ->  0 A reads V+/2 = 1.65 V (bidirectional)
//   I = (Vadc - 1.65) / 1  ->  range about -1.65 A .. +1.35 A (ADC tops at 3.0 V)
//   Shunt is between GND and L2 with IN+ on the L2 side: the normal SEPIC
//   iL2 (from GND up through L2 to the diode, average = Io) makes the INA
//   output go BELOW 1.65 V -> IL2_SIGN = -1 so iL2 reads positive.
//   Board connector "iL2"  ->  LaunchPad J3 pin 28  (ADCINB2)
//-----------------------------------------------------------------------------
#define IL2_V_PER_A   (20.0f * 0.050f)
#define IL2_SIGN      (-1.0f)                   // sensor polarity vs model iL2
#define IL2_ZERO_V    1.65f                     // output at 0 A = V+/2 (fine-tune: iL2.offset)
AdcSense iL2 = {
    ADCB_BASE, ADCBRESULT_BASE, ADC_CH_ADCIN2, ADC_SOC_NUMBER0, ACQPS_SENSOR,
    IL2_SIGN * ADC_V_PER_COUNT / IL2_V_PER_A,   // gain   [A/count]
    IL2_SIGN * IL2_ZERO_V / IL2_V_PER_A          // offset [A]  (1.65 A <-> 1.65 V)
};

//-----------------------------------------------------------------------------
// vCs : coupling (series) capacitor voltage  [V]   (~Vin, 12 V nominal)
//   Needs a resistor divider: 12 V must NOT reach the pin directly!
//   e.g. 10k (top) / 1k (bottom) -> ratio 11 -> 33 V full scale
//   Board connector "Vcs1" -> divider -> LaunchPad J3 pin 27  (ADCINC2)
//-----------------------------------------------------------------------------
#define VCS_DIVIDER   ((10.0f + 1.0f) / 1.0f)          // (Rtop + Rbot) / Rbot  -- SET TO YOUR RESISTORS
AdcSense vCs = {
    ADCC_BASE, ADCCRESULT_BASE, ADC_CH_ADCIN2, ADC_SOC_NUMBER0, ACQPS_SLOW,
    ADC_V_PER_COUNT * VCS_DIVIDER,      // gain   [V/count]
    0.0f                                // offset [V]
};

//-----------------------------------------------------------------------------
// vo : output capacitor voltage  [V]   (20 V nominal)
//   Needs a resistor divider: 20 V must NOT reach the pin directly!
//   e.g. 10k (top) / 1k (bottom) -> ratio 11 -> 33 V full scale
//   Output "Vo"  -> divider -> LaunchPad J3 pin 25  (ADCINB3)
//-----------------------------------------------------------------------------
#define VO_DIVIDER    ((1988.0f + 194.4f) / 194.4f)   // Rtop = 994+994, Rbot = 194.4 -> k = 11.2, FS = 33.7 V
AdcSense vo = {
    ADCB_BASE, ADCBRESULT_BASE, ADC_CH_ADCIN3, ADC_SOC_NUMBER1, ACQPS_SLOW,
    ADC_V_PER_COUNT * VO_DIVIDER,       // gain   [V/count]
    0.0f                                // offset [V]
};

//-----------------------------------------------------------------------------
// pot : potentiometer duty command  [0..1]   (not a state, open-loop input)
//   Wiper powered from LaunchPad 3V3/GND  ->  LaunchPad J3 pin 30  (ADCINA0)
//   (reads 1.0 already at 3.0 V, the last ~10 % of the travel is saturated)
//-----------------------------------------------------------------------------
AdcSense pot = {
    ADCA_BASE, ADCARESULT_BASE, ADC_CH_ADCIN0, ADC_SOC_NUMBER1, ACQPS_SLOW,
    1.0f / 4095.0f,                     // gain   [fraction/count]
    0.0f
};

//
// List of every block above -- add new variables here
//
static AdcSense * const senses[] = { &iL1, &iL2, &vCs, &vo, &pot };
#define N_SENSES   (sizeof(senses) / sizeof(senses[0]))

//#############################################################################
// END OF MEASUREMENTS
//#############################################################################

#define POT_FILTER_K   0.001f        // 1st-order low-pass on the pot, tau ~ 1/(K*fs) = 10 ms

//
// Globals (watch these in the debugger, together with iL1.value, vo.value ...)
//
volatile bool     potControl = true;   // true: pot sets duty | false: 'duty' set by hand
volatile float    duty       = 0.0f;   // applied duty cycle
volatile float    potFilt    = 0.0f;   // filtered pot position, 0..1
volatile uint32_t isrCount   = 0U;     // should increase at 100 kHz
volatile uint32_t adcTimeouts = 0U;    // should stay 0 (an ADC did not finish in time)
volatile uint32_t adcOverflows = 0U;   // should stay 0 (a trigger came before the ISR finished)

//#############################################################################
//
// CAPTURE  -- record CAP_N consecutive ISR samples, then send them over serial
//
//   1. 'c' arrives            -> capState = CAP_ARMED
//   2. ISR, every period      -> stores the RAW counts of capSense[] at capIdx
//   3. after CAP_N samples    -> capState = CAP_FULL (ISR stops writing)
//   4. main loop sees FULL    -> sendCapture() prints it, capState = CAP_IDLE
//
// Raw counts (not A / V) are stored so old captures can be rescaled if a gain
// or offset is corrected later; the gains/offsets in use are sent in the header.
//
// 4 channels x 2048 samples = 8192 words: too big for RAMLS5 (where normal
// variables go, 2K words), so the buffer sits in RAMGS0 + RAMGS1 (4K words each,
// sections "ramgs0" / "ramgs1" already exist in 2837xD_RAM_lnk_cpu1.cmd).
//
//#############################################################################
#define CAP_N      2048U                 // samples per channel = 20.48 ms at 100 kHz
#define CAP_CH     4U                    // channels captured

#pragma DATA_SECTION(capA, "ramgs0")
static uint16_t capA[2][CAP_N];          // iL1, iL2
#pragma DATA_SECTION(capB, "ramgs1")
static uint16_t capB[2][CAP_N];          // vCs, vo

typedef enum { CAP_IDLE, CAP_ARMED, CAP_FULL } CapState;

static volatile CapState capState  = CAP_IDLE;
static volatile uint16_t capIdx    = 0U;
static volatile uint32_t capIsr0   = 0U;  // isrCount at the first sample
static volatile uint32_t capIsr1   = 0U;  // isrCount at the last sample (= capIsr0 + CAP_N - 1)
static volatile uint32_t capErr0   = 0U;  // adcTimeouts + adcOverflows at the start
static volatile float    capDuty   = 0.0f; // duty when the capture started

// which signal goes in which buffer row (same order everywhere)
static AdcSense * const capSense[CAP_CH] = { &iL1,    &iL2,    &vCs,    &vo    };
static uint16_t * const capBuf[CAP_CH]   = { capA[0], capA[1], capB[0], capB[1] };
static const char * const capName[CAP_CH] = { "iL1",  "iL2",   "vCs",   "vo"   };

//
// ADC modules actually used (filled in by initADCs)
//
#define MAX_ADCS   4U
static uint32_t adcUsed[MAX_ADCS];
static uint16_t nAdcUsed = 0U;

__interrupt void adcA1ISR(void);

//
// EPWM1 configuration
//
static void initEPWM1(void)
{
    // Time base: TBCLK = EPWMCLK / (1 * 1) = 100 MHz (HSPCLKDIV resets to /2!)
    EPWM_setClockPrescaler(EPWM1_BASE, EPWM_CLOCK_DIVIDER_1, EPWM_HSCLOCK_DIVIDER_1);
    EPWM_setTimeBasePeriod(EPWM1_BASE, TBPRD_VAL);
    EPWM_setTimeBaseCounter(EPWM1_BASE, 0U);
    EPWM_setTimeBaseCounterMode(EPWM1_BASE, EPWM_COUNTER_MODE_UP_DOWN);
    EPWM_disablePhaseShiftLoad(EPWM1_BASE);

    // Compare A is shadowed: new values load at counter = 0 (glitch-free)
    EPWM_setCounterCompareShadowLoadMode(EPWM1_BASE, EPWM_COUNTER_COMPARE_A,
                                         EPWM_COMP_LOAD_ON_CNTR_ZERO);
    EPWM_setCounterCompareValue(EPWM1_BASE, EPWM_COUNTER_COMPARE_A, 0U);

    // Output high while counter < CMPA  ->  D = CMPA / TBPRD
    EPWM_setActionQualifierAction(EPWM1_BASE, EPWM_AQ_OUTPUT_A,
                                  EPWM_AQ_OUTPUT_LOW,  EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPA);
    EPWM_setActionQualifierAction(EPWM1_BASE, EPWM_AQ_OUTPUT_A,
                                  EPWM_AQ_OUTPUT_HIGH, EPWM_AQ_OUTPUT_ON_TIMEBASE_DOWN_CMPA);

    // ADC trigger: SOCA at counter = period = centre of the off-time, far from
    // the switching edges, where the inductor currents equal their average
    EPWM_setADCTriggerSource(EPWM1_BASE, EPWM_SOC_A, EPWM_SOC_TBCTR_PERIOD);
    EPWM_setADCTriggerEventPrescale(EPWM1_BASE, EPWM_SOC_A, 1U);   // every period
    EPWM_enableADCTrigger(EPWM1_BASE, EPWM_SOC_A);
}

//
// Power up one ADC module (only once, however many channels use it)
//
static void initAdcModule(uint32_t base)
{
    uint16_t i;
    for (i = 0U; i < nAdcUsed; i++)
    {
        if (adcUsed[i] == base)
        {
            return;                                         // already on
        }
    }
    adcUsed[nAdcUsed++] = base;

    ADC_setPrescaler(base, ADC_CLK_DIV_4_0);                // 200/4 = 50 MHz (max)
    ADC_setMode(base, ADC_RESOLUTION_12BIT, ADC_MODE_SINGLE_ENDED);
    ADC_setInterruptPulseMode(base, ADC_PULSE_END_OF_CONV);
    ADC_enableConverter(base);
}

//
// Configure every channel in senses[]: all triggered by EPWM1 SOCA.
// Each module raises its INT1 flag after its LAST SOC, so "INT1 flag set"
// means "every channel on that module is done".
//
static void initADCs(void)
{
    uint16_t i, m;

    for (i = 0U; i < N_SENSES; i++)
    {
        initAdcModule(senses[i]->adcBase);
    }
    DEVICE_DELAY_US(1000U);                                 // ADC power-up time

    for (i = 0U; i < N_SENSES; i++)
    {
        ADC_setupSOC(senses[i]->adcBase, senses[i]->soc, ADC_TRIGGER_EPWM1_SOCA,
                     senses[i]->channel, senses[i]->acqps);
    }

    for (m = 0U; m < nAdcUsed; m++)
    {
        // highest SOC number used on this module = last one converted
        ADC_SOCNumber last = ADC_SOC_NUMBER0;
        for (i = 0U; i < N_SENSES; i++)
        {
            if (senses[i]->adcBase == adcUsed[m] && senses[i]->soc > last)
            {
                last = senses[i]->soc;
            }
        }
        ADC_setInterruptSource(adcUsed[m], ADC_INT_NUMBER1, last);
        ADC_clearInterruptStatus(adcUsed[m], ADC_INT_NUMBER1);
        ADC_enableInterrupt(adcUsed[m], ADC_INT_NUMBER1);
    }
    // Only ADCA's INT1 goes to the CPU (adcA1ISR); B/C flags are just polled.
}

static void setDuty(float d)
{
    if (d < 0.0f)     d = 0.0f;
    if (d > DUTY_MAX) d = DUTY_MAX;
    EPWM_setCounterCompareValue(EPWM1_BASE, EPWM_COUNTER_COMPARE_A,
                                (uint16_t)(d * (float)TBPRD_VAL));
}

//
// ADCA1 ISR: runs once per PWM period (100 kHz) -> 2000 CPU cycles available
//
__interrupt void adcA1ISR(void)
{
    uint16_t i;

    // Make sure the other modules finished too (they start together, so this
    // normally passes immediately)
    for (i = 0U; i < nAdcUsed; i++)
    {
        uint16_t guard = 200U;
        while (!ADC_getInterruptStatus(adcUsed[i], ADC_INT_NUMBER1) && --guard)
        {
        }
        if (guard == 0U)
        {
            adcTimeouts++;
        }
    }

    // Read and scale every measurement
    for (i = 0U; i < N_SENSES; i++)
    {
        AdcSense *s = senses[i];
        s->raw   = ADC_readResult(s->resultBase, s->soc);
        s->value = (float)s->raw * s->gain - s->offset;
    }

    //---------------- control / duty (step 3 goes here) ----------------
    potFilt += POT_FILTER_K * (pot.value - potFilt);   // smooth the pot

    if (potControl)
    {
        duty = DUTY_MAX * potFilt;      // pot fully up -> D = 0.9
    }
    setDuty(duty);
    //--------------------------------------------------------------------

    //---------------- capture (only stores, never prints) ---------------
    if (capState == CAP_ARMED)
    {
        if (capIdx == 0U)
        {
            capIsr0 = isrCount;
            capErr0 = adcTimeouts + adcOverflows;
            capDuty = duty;
        }
        for (i = 0U; i < CAP_CH; i++)
        {
            capBuf[i][capIdx] = capSense[i]->raw;
        }
        if (++capIdx >= CAP_N)
        {
            capIsr1  = isrCount;
            capState = CAP_FULL;                // main loop sends it
        }
    }
    //--------------------------------------------------------------------

    isrCount++;

    // Acknowledge every module (and overflow, if a trigger was missed)
    for (i = 0U; i < nAdcUsed; i++)
    {
        ADC_clearInterruptStatus(adcUsed[i], ADC_INT_NUMBER1);
        if (ADC_getInterruptOverflowStatus(adcUsed[i], ADC_INT_NUMBER1))
        {
            adcOverflows++;
            ADC_clearInterruptOverflowStatus(adcUsed[i], ADC_INT_NUMBER1);
            ADC_clearInterruptStatus(adcUsed[i], ADC_INT_NUMBER1);
        }
    }
    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP1);
}

//#############################################################################
//
// SCI-A (USB virtual COM port) -- same helpers as sepic_duty
// They live in their own code section (".text:serial") so the linker can place
// them in a different 2K-word RAM block than the rest of this file.
//
//#############################################################################
#pragma CODE_SECTION(initSCIA, ".text:serial")
static void initSCIA(void)
{
    GPIO_setPinConfig(DEVICE_GPIO_CFG_SCIRXDA);
    GPIO_setDirectionMode(DEVICE_GPIO_PIN_SCIRXDA, GPIO_DIR_MODE_IN);
    GPIO_setPadConfig(DEVICE_GPIO_PIN_SCIRXDA, GPIO_PIN_TYPE_STD);
    GPIO_setQualificationMode(DEVICE_GPIO_PIN_SCIRXDA, GPIO_QUAL_ASYNC);

    GPIO_setPinConfig(DEVICE_GPIO_CFG_SCITXDA);
    GPIO_setDirectionMode(DEVICE_GPIO_PIN_SCITXDA, GPIO_DIR_MODE_OUT);
    GPIO_setPadConfig(DEVICE_GPIO_PIN_SCITXDA, GPIO_PIN_TYPE_STD);
    GPIO_setQualificationMode(DEVICE_GPIO_PIN_SCITXDA, GPIO_QUAL_ASYNC);

    SCI_performSoftwareReset(SCIA_BASE);
    SCI_setConfig(SCIA_BASE, DEVICE_LSPCLK_FREQ, SCI_BAUD,
                  (SCI_CONFIG_WLEN_8 | SCI_CONFIG_STOP_ONE | SCI_CONFIG_PAR_NONE));
    SCI_resetChannels(SCIA_BASE);
    SCI_resetRxFIFO(SCIA_BASE);
    SCI_resetTxFIFO(SCIA_BASE);
    SCI_enableFIFO(SCIA_BASE);
    SCI_enableModule(SCIA_BASE);
    SCI_performSoftwareReset(SCIA_BASE);
}

#pragma CODE_SECTION(sciPutc, ".text:serial")
static void sciPutc(char c)
{
    SCI_writeCharBlockingFIFO(SCIA_BASE, (uint16_t)c);
}

#pragma CODE_SECTION(sciPuts, ".text:serial")
static void sciPuts(const char *s)
{
    while (*s != '\0')
    {
        sciPutc(*s++);
    }
}

// Print an unsigned integer
#pragma CODE_SECTION(sciPutU, ".text:serial")
static void sciPutU(uint32_t n)
{
    char buf[11];
    int  i = 10;
    buf[i] = '\0';
    do
    {
        buf[--i] = (char)('0' + n % 10U);
        n /= 10U;
    } while (n != 0U);
    sciPuts(&buf[i]);
}

// Print a float with 'dec' decimals (no printf: it is huge on C2000)
#pragma CODE_SECTION(sciPutF, ".text:serial")
static void sciPutF(float v, uint16_t dec)
{
    uint32_t scale = 1U, ip, fp;
    uint16_t k;

    for (k = 0U; k < dec; k++)
    {
        scale *= 10U;
    }
    if (v < 0.0f)
    {
        sciPutc('-');
        v = -v;
    }
    fp = (uint32_t)(v * (float)scale + 0.5f);
    ip = fp / scale;
    fp = fp % scale;

    sciPutU(ip);
    if (dec > 0U)
    {
        sciPutc('.');
        for (scale /= 10U; scale > 0U; scale /= 10U)   // leading zeros of the fraction
        {
            sciPutc((char)('0' + (fp / scale) % 10U));
        }
    }
}

//#############################################################################
//
// Capture export. Format (plain text, readable in any terminal):
//
//   CAP_BEGIN
//   n=2048                      samples per channel
//   fs=100000                   sample rate [Hz] (one sample per PWM period)
//   ch=iL1,iL2,vCs,vo           column order of the data lines
//   gain=...,...,...,...        physical units per count   value = raw*gain - offset
//   offset=...,...,...,...      physical units subtracted
//   duty=0.6390                 duty when the capture started
//   mode=serial | pot           where the duty came from
//   isr=<first>,<last>          ISR counter at the first and last sample
//   errors=<k>                  ADC timeouts + overflows DURING the capture (must be 0)
//   DATA
//   2012,1890,1411,2290         one line per sample, raw counts
//   ...
//   CAP_END
//
// 2048 lines of ~20 characters at 115200 baud take about 4 s.
//
//#############################################################################
#pragma CODE_SECTION(sendCapture, ".text:serial")
static void sendCapture(void)
{
    uint16_t k, c;

    sciPuts("CAP_BEGIN\r\n");
    sciPuts("n=");      sciPutU(CAP_N);              sciPuts("\r\n");
    sciPuts("fs=");     sciPutU(PWM_FREQ_HZ);        sciPuts("\r\n");

    sciPuts("ch=");
    for (c = 0U; c < CAP_CH; c++)
    {
        if (c > 0U) sciPutc(',');
        sciPuts(capName[c]);
    }
    sciPuts("\r\ngain=");
    for (c = 0U; c < CAP_CH; c++)
    {
        if (c > 0U) sciPutc(',');
        sciPutF(capSense[c]->gain, 9U);         // ~1e-4..1e-2: needs many decimals
    }
    sciPuts("\r\noffset=");
    for (c = 0U; c < CAP_CH; c++)
    {
        if (c > 0U) sciPutc(',');
        sciPutF(capSense[c]->offset, 6U);
    }
    sciPuts("\r\nduty=");   sciPutF(capDuty, 4U);
    sciPuts("\r\nmode=");   sciPuts(potControl ? "pot" : "serial");
    sciPuts("\r\nisr=");    sciPutU(capIsr0); sciPutc(','); sciPutU(capIsr1);
    sciPuts("\r\nerrors="); sciPutU(adcTimeouts + adcOverflows - capErr0);
    sciPuts("\r\nDATA\r\n");

    for (k = 0U; k < CAP_N; k++)
    {
        for (c = 0U; c < CAP_CH; c++)
        {
            if (c > 0U) sciPutc(',');
            sciPutU(capBuf[c][k]);
        }
        sciPuts("\r\n");
    }
    sciPuts("CAP_END\r\n");
}

#pragma CODE_SECTION(printStatus, ".text:serial")
static void printStatus(void)
{
    sciPuts("duty=");      sciPutF(duty * 100.0f, 1U);
    sciPuts("% mode=");    sciPuts(potControl ? "pot" : "serial");
    sciPuts(" isr=");      sciPutU(isrCount);
    sciPuts(" timeouts="); sciPutU(adcTimeouts);
    sciPuts(" overflows=");sciPutU(adcOverflows);
    sciPuts("\r\n");
}

// Handle one complete line
#pragma CODE_SECTION(handleLine, ".text:serial")
static void handleLine(char *line)
{
    if (line[0] == 'c' || line[0] == 'C')
    {
        if (capState == CAP_IDLE)
        {
            capIdx   = 0U;
            capState = CAP_ARMED;          // the ISR fills it, main loop sends it
        }
        else
        {
            sciPuts("capture already running\r\n");
        }
    }
    else if (line[0] == 'd' || line[0] == 'D')
    {
        char  *end;
        float  pct = strtof(&line[1], &end);

        if (end == &line[1])
        {
            sciPuts("usage: d 63.9   (duty in percent)\r\n");
        }
        else
        {
            if (pct < 0.0f) pct = 0.0f;
            potControl = false;
            duty = pct * 0.01f;
            if (duty > DUTY_MAX) duty = DUTY_MAX;
            printStatus();
        }
    }
    else if (line[0] == 'p' || line[0] == 'P')
    {
        potControl = true;
        printStatus();
    }
    else if (line[0] == '?')
    {
        printStatus();
    }
    else if (line[0] != '\0')
    {
        sciPuts("?? c capture | d <pct> duty | p pot | ? status\r\n");
    }
}

// Non-blocking: read whatever arrived, process a line on Enter.
// No echo, so a PC program reading the port only sees replies.
#pragma CODE_SECTION(pollSerial, ".text:serial")
static void pollSerial(void)
{
    static char     line[LINE_MAX + 1U];
    static uint16_t len = 0U;

    // Clear a receive error (overrun/framing) so the SCI keeps working
    if ((SCI_getRxStatus(SCIA_BASE) & SCI_RXSTATUS_ERROR) != 0U)
    {
        SCI_performSoftwareReset(SCIA_BASE);
    }

    while (SCI_getRxFIFOStatus(SCIA_BASE) != SCI_FIFO_RX0)
    {
        char c = (char)SCI_readCharNonBlocking(SCIA_BASE);

        if (c == '\r' || c == '\n')
        {
            line[len] = '\0';
            handleLine(line);
            len = 0U;
        }
        else if (c >= ' ' && len < LINE_MAX)
        {
            line[len++] = c;
        }
    }
}

//
// Main
//
void main(void)
{
    Device_init();                 // PLL -> 200 MHz, watchdog off, peripheral clocks on
    Device_initGPIO();
    Interrupt_initModule();
    Interrupt_initVectorTable();

    // GPIO0 -> EPWM1A
    GPIO_setPinConfig(GPIO_0_EPWM1A);
    GPIO_setPadConfig(0U, GPIO_PIN_TYPE_STD);

    // Heartbeat LED (LaunchPad LED on GPIO31 -- yellow on this board, active low)
    GPIO_setPinConfig(GPIO_31_GPIO31);
    GPIO_setDirectionMode(31U, GPIO_DIR_MODE_OUT);

    initSCIA();

    // ADC interrupt -> ISR (ADCA must be one of the modules in senses[])
    Interrupt_register(INT_ADCA1, &adcA1ISR);

    initADCs();

    // Configure ePWM with its time-base clock stopped, then start it
    SysCtl_disablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);
    initEPWM1();
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);

    Interrupt_enable(INT_ADCA1);
    EINT;
    ERTM;

    sciPuts("\r\nsepic_adc ready: c capture | d <pct> duty | p pot | ? status\r\n");

    uint16_t ticks = 0U;
    while (1)
    {
        pollSerial();

        if (capState == CAP_FULL)
        {
            sendCapture();             // ~4 s; the ISR keeps running meanwhile
            capState = CAP_IDLE;
        }

        DEVICE_DELAY_US(100U);
        if (++ticks >= 2000U)      // ~0.2 s -> LED blinks ~2.5 Hz if the code is running
        {
            ticks = 0U;
            GPIO_togglePin(31U);
        }
    }
}
