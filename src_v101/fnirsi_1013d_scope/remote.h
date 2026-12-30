//----------------------------------------------------------------------------------------------------------------------------------
// Remote control over the USB serial port ('#' commands and SCPI). See remote.c and scpi.c
//----------------------------------------------------------------------------------------------------------------------------------

#ifndef REMOTE_H
#define REMOTE_H

#include "types.h"

//1 when the line is a remote control command (a '#' command or SCPI), 0 when it is one of the
//firmware's own short test commands (empty line, "p", a letter a..k with a number)
uint8 remote_is_command(const char *line);

//Run one complete command line. The line is changed while it is taken apart.
void remote_execute(char *line);

//1 while the scope presents itself as a Rigol ("#IDN,RIGOL"): nothing unasked may be sent then
uint8 remote_quiet(void);

//Called for every command line received over USB. See DEV_FEL_SESSION_GUARD in variables.h
void dev_session_confirm(void);

#endif /* REMOTE_H */

//----------------------------------------------------------------------------------------------------------------------------------
