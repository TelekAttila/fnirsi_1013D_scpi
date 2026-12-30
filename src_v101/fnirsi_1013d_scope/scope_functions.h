//----------------------------------------------------------------------------------------------------------------------------------

#ifndef SCOPE_FUNCTIONS_H
#define SCOPE_FUNCTIONS_H

//----------------------------------------------------------------------------------------------------------------------------------
#include "fnirsi_1013d_scope.h"
#include "variables.h"

//----------------------------------------------------------------------------------------------------------------------------------
//----------------------------------------------------------------------------------------------------------------------------------
// Menu functions
//----------------------------------------------------------------------------------------------------------------------------------
//----------------------------------------------------------------------------------------------------------------------------------
//void scope_adjust_timebase(void);
void scope_adjust_timebase_and_voltdiv (void);
#if 0 //v1.01l8: the whole DRAM is cached (mmu_setup)
void shot_cache_range(uint32 *start, uint32 *end);     //v1.01l7: photo buffers for the D-cache
#endif
void scope_set_timebase(void);
void scope_preset_values(void);
void scope_clear_wavescreen(void);
//----------------------------------------------------------------------------------------------------------------------------------
// Grid and cursor functions
//----------------------------------------------------------------------------------------------------------------------------------

void scope_draw_pointers(void);

//----------------------------------------------------------------------------------------------------------------------------------
// Signal data processing functions
//----------------------------------------------------------------------------------------------------------------------------------

void scope_calculate_trigger_vertical_position();

//void scope_start_acquire_trace_data(void);
void scope_acquire_trace_data(void);
//void scope_acquire_trace_data_long(void);

void scope_process_trigger(uint32 count);   

uint32 scope_do_baseline_calibration(void);
uint32 scope_do_channel_calibration(void);
void scope_input_calibration(void);

void scope_do_50_percent_trigger_setup(void);

void scope_do_auto_setup(void);
void scope_do_auto_setup_old(void);
void scope_do_auto_setup_new(void);

//----------------------------------------------------------------------------------------------------------------------------------
// Signal data display functions
//----------------------------------------------------------------------------------------------------------------------------------

void scope_display_trace_data(void);
extern uint8  calibration_no_topbar;     //v1.01c2
extern uint32 calibration_result;
void scope_average_channel(uint8 *buffer, uint32 *acc, uint32 channel);   //v1.00w2
void scope_average_reset(void);                                            //v1.00x2
uint32 scope_persistence_begin(void);                                      //v1.00w6
void scope_persistence_end(void);                                          //v1.00w6
extern uint8 persist_clear_request;                                        //v1.00w6: 1 clears the persistence layer

int32 scope_get_x_sample(PCHANNELSETTINGS settings, int32 index);
int32 scope_get_y_sample(PCHANNELSETTINGS settings, int32 index);
int32 scope_get_y_sample16(PCHANNELSETTINGS settings, int32 index);     //v1.01d3: 1/16 pixel from the 12 bit record
void  scope_display_voltage16(PCHANNELSETTINGS settings, int32 value16); //v1.01d3: value in 1/16 code

void scope_display_channel_linear_trace(PCHANNELSETTINGS settings);

void scope_display_channel_linear_trace_old(PCHANNELSETTINGS settings);
void scope_display_channel_dots_trace(PCHANNELSETTINGS settings);
void scope_display_channel_peak_trace(PCHANNELSETTINGS settings);
void scope_display_channel_pro_trace(PCHANNELSETTINGS settings);

void scope_display_channel_sinx_trace(PCHANNELSETTINGS settings);
void scope_display_channel_auto_trace(PCHANNELSETTINGS settings);   //v1.00v8
uint32 scope_trace_mode_in_use(void);                               //v1.00v8
uint32 scope_ext_trigger_active(void);                              //v1.00z8
void   scope_draw_ext_pointer(void);
void   scope_draw_trigger_level_text(int32 ypos);
uint32 scope_trigger_line_active(void);     //v1.01i1
int32  scope_trigger_level_px16(PCHANNELSETTINGS s);     //v1.01f0
int32  scope_trigger_level_px16_at(PCHANNELSETTINGS s, int32 position);     //v1.01i1
void   scope_trigger_keep_volts(PCHANNELSETTINGS s, uint32 oldvdiv);        //v1.01i1
int32  scope_trigger_marker_position(void);               //v1.01f0
int64  scope_uv16_q8(PCHANNELSETTINGS s);                 //v1.01f3: uV at the input of 1/16 code, Q8 (diagnostics)
void   scope_offset_text_show(uint32 ch);                                     //v1.01f2
void   scope_draw_offset_text(PCHANNELSETTINGS s, uint32 ch, int32 ypos);     //v1.01f2
uint32 scope_channel_offset_step(PCHANNELSETTINGS s, int32 dir);              //v1.01f2
void   scope_channel_offset_buttons(PCHANNELSETTINGS s, uint32 minus);        //v1.01f2
void   scope_dc_offset_keep(PCHANNELSETTINGS s);                              //v1.01f2
void   scope_dc_offset_restore(PCHANNELSETTINGS s);                           //v1.01f2
void   scope_trigger_text_show(void);
void   scope_trigger_text_tick(void);
extern uint16 *save_picture_source;     //v1.01k4: SAVE PICTURE copy of the screen (0 = the screen itself)
void   scope_shot_take(void);           //v1.01k4
void   scope_shot_release(void);        //v1.01k4
//v1.01k3: fast file write (scope_functions.c): parts of the content, the path that was used
typedef struct { const uint8 *p; uint32 n; } SCOPE_FWSEG;
#define SCOPE_FW_DIRECT     0     //f_expand + whole sectors to the card
#define SCOPE_FW_PARTS      1     //as 0, a run needed pieces of 128 sectors
#define SCOPE_FW_NOEXPAND   2     //f_expand failed: f_write
#define SCOPE_FW_FWRITE     3     //the card write failed: f_write
uint32 scope_fast_write(FIL *fp, const SCOPE_FWSEG *seg, uint32 nseg, uint32 *path, void (*progress)(uint32 done, uint32 total));
void   scope_trigger_text_hide(void);     //v1.01k0
extern uint8 trig_line_hidden;            //v1.01k0: a trace is dragged, no trigger level line / text
void scope_display_channel_sinc_trace(PCHANNELSETTINGS settings);   //v1.00v8
void scope_display_channel_hires_trace(PCHANNELSETTINGS settings);  //v1.00w3
void scope_trace_line(int32 x1, int32 y1, int32 x2, int32 y2);       //v1.00w5
void scope_trace_pixel(int32 x, int32 y);                            //v1.00w5

void scope_display_cursor_measurements(void);

void scope_display_measurements(void);
void scope_display_channel_measurements(PCHANNELSETTINGS settings, uint8 *measuresstate, uint32 xstart, uint32 color);

extern int32  print_value_last_value;     //remote control: see scope_print_value
extern uint32 print_value_last_scale;

void scope_display_vmax(PCHANNELSETTINGS settings);
void scope_display_vmin(PCHANNELSETTINGS settings);
void scope_display_vavg(PCHANNELSETTINGS settings);
void scope_display_vrms(PCHANNELSETTINGS settings);
void scope_display_vpp(PCHANNELSETTINGS settings);
void scope_display_vp(PCHANNELSETTINGS settings);
void scope_display_freq(PCHANNELSETTINGS settings);
void scope_display_cycle(PCHANNELSETTINGS settings);
void scope_display_time_plus(PCHANNELSETTINGS settings);
void scope_display_time_min(PCHANNELSETTINGS settings);
void scope_display_duty_plus(PCHANNELSETTINGS settings);
void scope_display_duty_min(PCHANNELSETTINGS settings);

void scope_display_voltage(PCHANNELSETTINGS settings, int32 value);

void scope_print_value(char *buffer, int32 value, uint32 scale, char *header, char *sign);

char *scope_print_decimal(char *buffer, int32 value, uint32 decimalplace, uint32 negative);

//----------------------------------------------------------------------------------------------------------------------------------
// File display functions
//----------------------------------------------------------------------------------------------------------------------------------

//These two functions are for save guarding the operational settings when switched to waveform view mode
void scope_save_setup(PSCOPESETTINGS settings);
void scope_restore_setup(PSCOPESETTINGS settings);

//These two functions are for the system settings, preparing for and restoring from file
void scope_prepare_setup_for_file(void);
void scope_restore_setup_from_file(void);
void scope_wave_samples_apply(uint32 filesize);     //v1.01k0: record length of a loaded .wav
void scope_wave_samples_restore(void);              //v1.01k0: the live record length again
int32 scope_check_waveform_file(void);

void scope_print_file_name(uint32 filenumber);

int32 scope_load_thumbnail_file(void);
void scope_thumbnail_fix_paths(void);                //v1.00v5
uint32 scope_picture_view_type(void);                //v1.00v5
void scope_display_saved_file_name(uint32 x, uint32 y);   //v1.00v7
int32 scope_save_thumbnail_file(void);

void scope_save_view_item_file(int32 type);

#if 0 //v1.01f9: replaced by usb_screenshot_*
int32 take_foto(void);
extern volatile uint32 take_foto_request;
void take_foto_service(void);
#endif
//v1.01f9: screen picture on the USB command "p" (copy in the USB interrupt, file \picture\NNNN[_date_time].bmp)
extern volatile uint32 usb_screenshot_request;
extern volatile uint32 usb_screenshot_busy_reply;
void  usb_screenshot_capture_irq(void);
#if 0 //v1.01k2: replaced by shot_save_files (static, scope_functions.c)
int32 usb_screenshot_save(char *name);
#endif
void  usb_screenshot_service(void);

void scope_remove_item_from_thumbnails(uint32 delete);

int32 scope_load_trace_data(void);

int32 scope_load_bitmap_data(void);
int32 load_picture(const char* filename);

void scope_sync_thumbnail_files(void);

void scope_initialize_and_display_thumbnails(void);

void scope_display_thumbnails(void);

void scope_display_thumbnail_data(uint32 xstart, uint32 xend, uint32 ypos, uint32 color, uint8 *buffer);

void scope_create_thumbnail(PTHUMBNAILDATA thumbnaildata);

void scope_thumbnail_set_trace_data(PCHANNELSETTINGS settings, uint8 *buffer);
void scope_thumbnail_calculate_trace_data(int32 xstart, int32 ystart, int32 xend, int32 yend);

void scope_thumbnail_draw_pointer(uint32 xpos, uint32 ypos, uint32 direction, uint32 color);

int32 scope_display_picture_item(void);

void scope_display_selected_signs(void);

extern const char *scope_file_busy_title;     //v1.01e6
void scope_display_file_status_message(int32 msgid, int32 alwayswait);
//void scope_display_file_status_message(int32 msgid, int32 index, int32 alwayswait);

//----------------------------------------------------------------------------------------------------------------------------------
// Configuration data functions
//----------------------------------------------------------------------------------------------------------------------------------

void scope_load_configuration_data(void);
void scope_save_configuration_data(void);
uint16 scope_roll_memory_valid(uint32 n);              //v1.00z4
void scope_start_last_view(void);                      //v1.00z4
void scope_write_files_list(void);                     //v1.01i7: \firmware Atlan & PECO\scope_files.txt
void scope_save_configuration_on_power_off(void);      //v1.00z4

void scope_load_input_calibration_data(void);
void scope_save_input_calibration_data(void);

void scope_reset_config_data(void);

void scope_save_config_data(void);
void scope_restore_config_data(void);

//----------------------------------------------------------------------------------------------------------------------------------

#ifndef USE_TP_CONFIG
#ifdef SAVE_TP_CONFIG
void save_tp_config(void);
#endif
#endif

//----------------------------------------------------------------------------------------------------------------------------------

//v1.00v3: CSV export helpers (scope_functions.c) and the scope waveform CSV
uint32 csv_open(void);
uint32 csv_close(void);
void   csv_puts(const char *t);
void   csv_putfixed(int64 v, int decimals);
uint32 scope_csv_write_waveform(void);


//v1.01i1: file names (descriptions) of the saved files: names.txt in the folder of the type, also in the file itself
#define FILE_NAME_MAX   24
extern char        save_pending_label[FILE_NAME_MAX + 1];
extern const char *csv_name_override;
void        scope_file_path(char *p, uint32 type, uint32 number);
void        scope_names_flush(void);
const char *scope_name_get(uint32 type, uint32 number);
void        scope_name_put(uint32 type, uint32 number, const char *name);
uint32      scope_name_change(uint32 type, uint32 number, const char *name);
void        scope_name_adopt(uint32 type, uint32 number);
uint32      scope_thumb_number(PTHUMBNAILDATA t);
void        scope_file_show_name(char *out, PTHUMBNAILDATA t, uint32 type, int32 maxw, uint32 fixed8);
void        scope_draw_file_tag(PTHUMBNAILDATA t, uint32 type);
uint32      scope_file_tag_hit(int32 x, int32 y);
uint32      scope_name_edit(uint32 type, uint32 number);
int32       scope_button_box(const char *title, const char *line, const char **labels, const uint8 *enabled, uint32 n, uint32 frame, const uint32 *fills);
void        scope_save_ask_name(const char *what);
void        scope_save_name_to_file(uint32 type, uint32 number);
void        scope_export_selected(void);
const char *scope_ref_file_name(uint32 n);
void        scope_ref_names_invalidate(void);
void        scope_export_file_part(char *d, const char *s);

#endif /* SCOPE_FUNCTIONS_H */
