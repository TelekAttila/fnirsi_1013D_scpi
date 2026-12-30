//----------------------------------------------------------------------------------------------------------------------------------

#include "fnirsi_1013d_scope.h"
#include "variables.h"
//v1.01c5: the declarations of the decoder (v1.01a2 .. v1.01c4) moved to decoder.h
#include "decoder.h"



void scope_get_long_timebase_data(void);
void scope_roll_logger_pass(void);     //v1.00y9: roll on the FPGA streaming logger (0x2050 / 0x3050)
//v1.00z0: roll record (length = Memory), scroll box, save / thumbnail / viewer
extern uint32 rollview_count;
void   scope_roll_view_draw(void);
void   scope_roll_view_set(uint32 count, uint32 view);
uint32 scope_roll_live(void);
void   scope_roll_preset(void);
void   scope_roll_linearize(uint32 *count, uint32 *view);
uint32 scope_roll_thumbnail(PTHUMBNAILDATA td);
uint32 scope_roll_slider_touch(void);
void   scope_roll_restart(void);     //v1.00z1
uint32 scope_roll_ui(void);          //v1.00z1
//v1.00z5: measurements, Peak / Pro trace and REF in the logger roll
extern uint8 scope_roll_meas;        //1 while the measurement tiles of the roll are formatted (time / frequency units)
extern uint8 view_ref_roll;          //v1.00z6: REF files in the ref_roll folder (scope_functions.c)
uint32 scope_roll_trace_mode(void);
void   scope_roll_measurements(void);
uint32 scope_ref_is_roll(PCHANNELSETTINGS ref);
void   scope_roll_ref_copy(PCHANNELSETTINGS dest, PCHANNELSETTINGS src);
void   scope_roll_ref_moved(void);      //v1.00z6
extern uint8 view_ref_roll_force;    //v1.00z7: REF files in the ref_roll folder outside the roll too (startup load)
void   scope_refset_sync(void);         //v1.00z7: REF sets of the normal time base and of the roll
uint8  scope_refset_get(uint32 roll, uint32 r);
void   scope_refset_loaded(uint32 mask);
void   scope_refset_load_roll_files(void);


void scope_check_long_trigger(void);



//----------------------------------------------------------------------------------------------------------------------------------

void scope_test_ADoffset_value(void);

void scope_test_TP(void);


void scope_test_longbase_value(void);

void scope_test_trigerposition_value(void);
void scope_test_calibration_value(void);

//----------------------------------------------------------------------------------------------------------------------------------
//----------------------------------------------------------------------------------------------------------------------------------
