//----------------------------------------------------------------------------------------------------------------------------------

#ifndef FPGA_CONTROL_H
#define FPGA_CONTROL_H

//----------------------------------------------------------------------------------------------------------------------------------

#include "types.h"
#include "variables.h"

//----------------------------------------------------------------------------------------------------------------------------------

//FPGA port registers (Port E on the F1C100s)
#define FPGA_BUS_CFG_REG        ((volatile uint32 *)(0x01C20890))
#define FPGA_CTRL_CFG_REG       ((volatile uint32 *)(0x01C20894))
#define FPGA_DATA_REG           ((volatile uint32 *)(0x01C208A0))

//Initialize the control lines for communication with the FPGA (PE8:10 output)
#define FPGA_CTRL_INIT()        *FPGA_CTRL_CFG_REG = (*FPGA_CTRL_CFG_REG & 0xFFFFF000) | 0x00000111

//Initialize the clock line to high
#define FPGA_CLK_INIT()         (*FPGA_DATA_REG |= 0x00000100)

//Set the different target options for communication with the FPGA
#define FPGA_CMD_WRITE()        (*FPGA_DATA_REG = (*FPGA_DATA_REG & 0xFFFFF9FF) | 0x00000600)
#define FPGA_CMD_READ()         (*FPGA_DATA_REG = (*FPGA_DATA_REG & 0xFFFFF9FF) | 0x00000400)
#define FPGA_DATA_WRITE()       (*FPGA_DATA_REG = (*FPGA_DATA_REG & 0xFFFFF9FF) | 0x00000200)
#define FPGA_DATA_READ()        (*FPGA_DATA_REG = (*FPGA_DATA_REG & 0xFFFFF9FF) | 0x00000000)

//v1.01l9 (TEMPORARY, diagnosis of the ADC check 0xF7 on l8): register only waits on the FPGA bus. With the D-cache (l8)
//the sample read loops no longer stall about 90 CPU cycles on each DRAM store, so the clock pulses came closer than in
//l6. fpga_bus_lo: after the clock goes low, fpga_bus_hi: after it goes high (before the data is read), fpga_bus_ta:
//bus turnaround (before the CPU drives the bus, after it releases it). In loops of about 4 CPU cycles; 0 = no wait.
//Diagnostics FPGA tab: Bus timing on / off (fpga_bus_timing).
extern uint32 fpga_bus_lo;
extern uint32 fpga_bus_hi;
extern uint32 fpga_bus_ta;

#define FPGA_BUS_WAIT(n)        do { uint32 fbw_n = (n); if(fbw_n) __asm__ __volatile__ ("1:\n" "subs %0, %0, #1\n" "bne 1b" : "+r"(fbw_n)); } while(0)

//Clock control
#if 0 //v1.01l9: + the waits (fpga_bus_lo / fpga_bus_hi)
#define FPGA_PULSE_CLK()        (*FPGA_DATA_REG &= 0xFFFFFEFF);(*FPGA_DATA_REG |= 0x00000100)
#endif
#define FPGA_PULSE_CLK()        (*FPGA_DATA_REG &= 0xFFFFFEFF); FPGA_BUS_WAIT(fpga_bus_lo); (*FPGA_DATA_REG |= 0x00000100); FPGA_BUS_WAIT(fpga_bus_hi)
//v1.01m0: the record loop without waits (FPGA bus CLK Fast, as l8) and with the waits in local variables
#define FPGA_PULSE_CLK_FAST()   (*FPGA_DATA_REG &= 0xFFFFFEFF);(*FPGA_DATA_REG |= 0x00000100)
#define FPGA_PULSE_CLK_L(l, h)  (*FPGA_DATA_REG &= 0xFFFFFEFF); FPGA_BUS_WAIT(l); (*FPGA_DATA_REG |= 0x00000100); FPGA_BUS_WAIT(h)

//Control the direction of the FPGA databus
#if 0 //v1.01l9: + the turnaround wait (fpga_bus_ta): out after the wait, in before it
#define FPGA_BUS_DIR_IN()       *FPGA_BUS_CFG_REG  = 0x00000000
#define FPGA_BUS_DIR_OUT()      *FPGA_BUS_CFG_REG  = 0x11111111
#endif
#define FPGA_BUS_DIR_IN()       *FPGA_BUS_CFG_REG  = 0x00000000; FPGA_BUS_WAIT(fpga_bus_ta)
#define FPGA_BUS_DIR_OUT()      FPGA_BUS_WAIT(fpga_bus_ta); *FPGA_BUS_CFG_REG  = 0x11111111

//Put data on or get data from the FPGA databus
#define FPGA_SET_DATA(x)        (*FPGA_DATA_REG = (*FPGA_DATA_REG & 0xFFFFFF00) | (x & 0x000000FF))
#define FPGA_GET_DATA()         (*FPGA_DATA_REG & 0x000000FF)

//----------------------------------------------------------------------------------------------------------------------------------

void   fpga_init(void);

void   fpga_write_cmd(uint8 command);
uint8  fpga_read_cmd(void);

void   fpga_write_byte(uint8 data);
uint8  fpga_read_byte(void);

void   fpga_write_short(uint16 data);
uint16 fpga_read_short(void);

void   fpga_write_int(uint32 data);

void   fpga_set_backlight_brightness(uint16 brightness);
void   fpga_set_translated_brightness(void);

uint16 fpga_get_version(void);
uint32 fpga_memory_words(void);                     //v1.00x3
uint32 fpga_max_samples(void);                      //v1.00x4
uint32 fpga_memory_choice(uint32 i);                //v1.00x4
void   fpga_limit_record_length(void);              //v1.00x4
void   fpga_set_holdoff(void);                      //v1.00x3
void   fpga_set_trigger_hysteresis(void);           //v1.00x9
void   fpga_holdoff_clear_request(void);            //v1.00x9
int32  fpga_read_encode_check(void);                //v1.00x9

#if 0 //v1.01m0: l9 test switches replaced (Divider in reset always, no Acq gap, FPGA bus CLK setting)
//v1.01l9 (TEMPORARY): diagnosis of the ADC check 0xF7 (sticky encode error) on l8 above 2 MSa/s; RAM only, after power
//up all on. Diagnostics FPGA tab.
extern uint32 fpga_bus_timing;                      //1 = the bus waits above (fpga_bus_lo / hi / ta) on
extern uint32 fpga_acq_gap_ms;                      //minimum time between two scope captures (0 = off)
extern uint32 fpga_div_in_reset;                    //1 = 0x0D / 0x53 / 0x56 / 0x54 written with the sampling held in reset
void   fpga_bus_timing_set(uint32 on);
void   fpga_acq_gap_wait(void);                     //before a scope capture: waits up to fpga_acq_gap_ms since the last one
#endif
//v1.01m0: FPGA bus CLK (Diagnostics -> FPGA, settings sector 709 word 207): 0 Fast (no waits, as l8), 1 Normal (the
//l9 waits: low 4, high 24, turnaround 8 loops), 2 Slow (2x), 3 Slowest (4x)
#define FPGA_BUS_CLK_LEVELS 4
#define FPGA_BUS_CLK_MAGIC  0xB500                  //settings sector 709 word 207: 0xB500 | level
extern uint32 fpga_bus_clk;
extern uint32 fpga_enc_total;                       //captures checked (ADC check 0x33 read after each capture)
extern uint32 fpga_enc_err;                         //of them with the sticky bit 0 set
extern uint32 fpga_rd_us;                           //v1.01m0: read time of the last capture (all lanes) in us
void   fpga_bus_clk_set(uint32 level);
void   fpga_enc_count(void);                        //after a scope capture: reads 0x33, counts the sticky errors
void   fpga_sampling_reset_pulse(void);             //0x01 = 1, ready, 0x01 = 0, 5 ms (the ADC check shows the state now)
uint32 fpga_logger_running(void);                   //v1.00y9: streaming logger (0x2050 / 0x3050)
#define FLOG_SKIP     0       //v1.01a0: logger words: sample skipping (two samples per word)
#define FLOG_PEAK     1       //{ max, min } of a window of raw samples at 200 MSa/s (0x56 bit 1)
#define FLOG_BOXCAR   2       //sum of a window >> shift (0x53 = 1, 0x54)
uint32 fpga_logger_start(uint32 divider, uint32 hw);
uint32 fpga_logger_window(uint32 divider);
uint32 fpga_logger_shift(uint32 n);
uint16 fpga_hw_hires_level(void);     //v1.01a1: hardware Hi-Res (boxcar) trigger level
extern uint8 fpga_hw_hires_on;
void   fpga_logger_stop(uint32 restore);
int32  fpga_logger_read(uint8 *dst, uint32 maxwords, uint32 *gap);
int32  fpga_logger_selftest(void);
extern uint8 fpga_hw_peak_on;                       //v1.00y2: the hardware peak detect is in use
extern uint8 fpga_hw_peak_block;                    //v1.00y7: 1 = no peak detect (AUTO SET measuring)
uint32 fpga_hw_peak_wanted(uint32 samplerate);      //v1.00y2
void   fpga_set_adc_capture(uint16 capsel);         //v1.00y1
void   fpga_restore_adc_capture(void);              //v1.00y1
//uint16 fpga_adc_capture_calibrate(uint32 *ch1counts, uint32 *ch2counts);   //v1.00y1
#define CAPCAL_NO_RESULT   0      //v1.00y4: the data did not follow the offset (nothing measured)
#define CAPCAL_OK          1      //new stages found (in the FPGA, to be kept or undone)
#define CAPCAL_SAME        2      //the result equals the power-on stage 3 / 3 (v1.01m1: stored as verified, written at boot)
#define CAPCAL_FAILED      3      //a channel without a clean stage
uint32 fpga_adc_capture_calibrate(uint32 *ch1counts, uint32 *ch2counts, uint16 *value);   //v1.00y4
extern int32 fpga_capcal_moved1, fpga_capcal_moved2;                 //v1.01e6
extern uint32 fpga_capcal_nocapture;                                 //v1.01e7
extern void (*fpga_capcal_progress)(uint32 done, uint32 total);
uint64 fpga_square_set(uint64 f_mhz, uint32 duty);  //v1.00x3 (FPGA 0x2050)
void   fpga_square_off(void);                       //v1.00x3 (FPGA 0x2050)

void   fpga_check_ready(void);

void   fpga_enable_system(void);

void   fpga_on_off_generator(void);
void   fpga_set_generator_freq(uint32 freq_hz);
void   fpga_set_generator_duty(uint8 duty);

void   fpga_set_channel_enable(PCHANNELSETTINGS settings);
void   fpga_set_channel_coupling(PCHANNELSETTINGS settings);
void   fpga_set_channel_voltperdiv(PCHANNELSETTINGS settings);
void   fpga_set_channel_offset(PCHANNELSETTINGS settings);

void   fpga_set_sample_rate(uint32 samplerate);
void   fpga_set_time_base(uint32 timebase);     //void   fpga_set_short_timebase(void);

void   fpga_set_long_timebase(uint32 timebase);            //For long time base

void   fpga_set_trigger_channel(void);
void   fpga_set_trigger_edge(void);
uint32 trig_channel_inverted(void);     //v1.01h9
uint32 trig_edge_fpga(void);            //v1.01h9: the edge the FPGA compares the raw codes with
uint32 trig_edge_screen(void);          //v1.01h9: the edge of the record / trace on the screen
void   fpga_swap_trigger_channel(void);
void   fpga_set_trigger_level(void);

//v1.01f0: trigger level and marker with the conversions of the trace
int32  channel_dc_shift_px(PCHANNELSETTINGS settings);
int32  channel_dc_shift16(PCHANNELSETTINGS settings);                         //v1.01f1
int32  channel_dc_shift16_hw(PCHANNELSETTINGS settings);                      //v1.01h9: without the invert sign
int32  channel_dc_offset_for_codes(PCHANNELSETTINGS settings, int32 codes);  //v1.01f1
int32  fpga_trigger_code_to_position(PCHANNELSETTINGS settings, int32 code);
int32  fpga_trigger_level_code(PCHANNELSETTINGS settings, int32 position);
void   fpga_set_trigger_mode(void);

void   fpga_do_conversion(void);
uint8  fpga_done_conversion(void);

uint16 fpga_prepare_for_transfer(void);

void   fpga_read_sample_data(PCHANNELSETTINGS settings, uint32 triggerpoint);
void   fpga_read_adc_data(PCHANNELSETTINGS settings);

uint16 fpga_average_trace_data(PCHANNELSETTINGS settings);  //For long time base
uint16 fpga_average_trace_data_long(PCHANNELSETTINGS settings);

//void   fpga_set_battery_level(void);

void   fpga_delay(uint32 usec);

//----------------------------------------------------------------------------------------------------------------------------------
//v1.01d3: ADC core calibration (acal). Each channel has two interleaved ADC cores, A (adc1command, odd samples) and B
//(adc2command, even samples). Per channel, clock class, core and range the raw code at 0 V in 1/16 code (z16), per
//class and core a relative gain (Q14, 16384 = 1.0, the mean gated gain of both cores is the reference). Class FULL =
//200 MSa/s and the hardware Hi-Res / peak detect (the ADCs run at full rate), GATED = every slower rate. The corrected
//sample in 1/16 code is 2048 + (raw * 16 - z16) * gain; the trace buffer holds it rounded to 8 bits and acal_frac the
//rest (-8..7), so drawing and the measurements work with 12 bits. Stored in SD sector 708 from word ACAL_WORD_OFFSET.
//int8 is plain char (unsigned on ARM): the 12 bit rest needs a real signed byte
typedef signed char sint8;

#define ACAL_FULL           0
#define ACAL_GATED          1
#define ACAL_CLASSES        2
#define ACAL_RANGES         6
#define ACAL_V_ZERO         0x01      //z16 and pwm measured
#define ACAL_V_GAIN         0x02      //gains measured
#define ACAL_V_STEP         0x04      //v1.01f1: offset PWM per code measured on every range (DC offset shift)
#define ACAL_GAIN_ONE       16384
#define ACAL_STEP_MIN       4096      //v1.01f1: 1 PWM per code (Q12), lower steps are not accepted
#define ACAL_STEP_MAX       65535     //v1.01f1: 16 PWM per code (Q12)
#define DC_OFFSET_MAX       1000      //v1.01f1: limit of the user DC offset (offset PWM steps)
#define DC_SHIFT_STEP_DEFAULT_Q20  4037017   //v1.01f1: 3.85 PWM per code (dc_shift_value 385) in Q20

typedef struct
{
  uint16 valid;                                       //ACAL_V_ZERO | ACAL_V_GAIN
  uint16 serial;                                      //changes with every new set (rebuilds the tables)
  int16  z16[2][ACAL_CLASSES][2][ACAL_RANGES];        //[channel][class][core][range]
  uint16 gain[2][ACAL_CLASSES][2];                    //[channel][class][core]
  uint16 pwm[2][ACAL_RANGES];                         //dc_calibration_offset the zeros were measured at
  uint16 step[2][ACAL_RANGES];                        //v1.01f1: offset PWM per raw code (Q12) per range, 0 = none
} ACALDATA;

typedef struct
{
  int32  min16;
  int32  max16;
  int32  avg16;
  int32  pp16;
  uint32 rms16;
  uint8  valid;
} ACALMEAS;

extern ACALDATA acal;
extern ACALMEAS acal_meas[2];
extern sint8     acal_frac[2][MAX_SAMPLE_BUFFER_SIZE + 2];
extern uint32   fpga_lane_sum[2];                   //raw sums of core A and B of the last fpga_read_sample_data
extern uint32   fpga_lane_clip[2];                  //raw 0 / 255 samples of core A and B

uint32 acal_class(void);
void   acal_update(PCHANNELSETTINGS settings);
uint32 acal_raw_threshold(PCHANNELSETTINGS settings, int32 level, uint32 table);     //v1.01f0
int32  acal_hires_raw16(PCHANNELSETTINGS settings, int32 level);                     //v1.01f0
void   acal_invalidate_tables(void);
sint8  *acal_frac_for(PCHANNELSETTINGS settings);
const ACALMEAS *acal_meas_for(PCHANNELSETTINGS settings);
void   acal_frac_set_valid(uint32 channel, uint8 *buffer);
void   acal_frac_clear(void);
void   acal_meas_from_buffer(PCHANNELSETTINGS settings, uint32 channel);
void   acal_pack(uint16 *words);
uint32 acal_unpack(const uint16 *words);
void   fpga_cal_pin_level(uint32 high);

//----------------------------------------------------------------------------------------------------------------------------------

#endif /* FPGA_CONTROL_H */

