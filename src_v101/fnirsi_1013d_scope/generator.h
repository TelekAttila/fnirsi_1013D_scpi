//******************************************************************************
/* 
 * File:   generator.h
 * Author: dk
 *
 * Created on November 26, 2025, 9:52 AM
 */
//******************************************************************************
#ifndef GENERATOR_H
#define GENERATOR_H
//==============================================================================

#define GEN_f_MAX 10000000   // max frequency 10 MHz (v1.00z0: comment corrected, was "5Mhz")

#define NUMBUF_MAX 12   // + / - + max 10 číslic

void buffer_clear(void);
void buffer_set_sign(char sign);
void buffer_add_digit(char digit);
void buffer_backspace(void);
int32 buffer_to_int32(void);
void buffer_set_number(int32 value);
void buffer_add_comma(void);          //v1.01g9

//v1.01g9: keyboard modes of the external generator
#define GEN_KB_FREQ    1
#define GEN_KB_VOLT    2
#define GEN_KB_VOLTS   3
#define GEN_KB_INT     4
extern uint8 gen_kb_mode;
extern uint8 gen_kb_unit_v;
uint32 gen_kb_key_ok(uint32 k);
uint32 gen_kb_special(uint32 k);

//v1.01f9: generator source (internal / external profile from \generators), menu with hidden unsupported rows
void   gen_menu_open(void);
void   gen_menu_touch_loop(void);
uint32 gen_top_freq(void);
uint32 gen_top_duty(void);
uint32 gen_top_enable(void);
uint32 gen_is_external(void);
uint32 gen_top_link(void);          //v1.01g4: 0 none, 1 ready, 2 error (Ext on the generator button)

//v1.01i0: frequency response sweep with the external generator
uint32 gen_bode_begin(void);
uint32 gen_bode_set_freq(uint32 hz);
uint32 gen_bode_freq_max(void);
void   gen_bode_end(void);
void   gen_settings_save(uint16 *w);
void   gen_settings_load(const uint16 *w);

//v1.01g2: generator log (RAM + \gen_log\gen_log_NNN.txt), used by usb_host.c; main context only, never an interrupt
void glog_session_start(void);
void glog_begin(void);
void glog_s(const char *text);
void glog_hex(uint32 value, uint32 digits);
void glog_dec(int32 value);
void glog_hexbytes(const uint8 *data, uint32 n);
void glog_text(const uint8 *data, uint32 n);
void glog_end(void);
void glog_line(const char *text);
void glog_flush(void);
void glog_tick(void);
const char *glog_get_line(uint32 back);   //v1.01i9: 0 = the newest line, 0 when none
uint32 glog_get_seq(void);                 //v1.01i9: changes with every new line
void   glog_clear_window(void);             //v1.01k8: the window lines away (the file keeps them)
extern uint32 glog_file_only;              //v1.01k5: 1 = lines only into the file (errors also on the screen)
void   glog_set_target(const char *dir, const char *prefix);   //v1.01j0: log folder and file name start ("\\gen_log", "gen_log_")

uint32 gen_log_menu_on(void);       //v1.01g3: Diagnostics switch
void   gen_log_menu_toggle(void);

#define GEN_SETTINGS_OFFSET   245   //v1.01f9: sector 709 words 245..252 (magic, file name, channel), v1.01g3: 253 Log / Comm switch



//==============================================================================
#endif /* GENERATOR_H */
