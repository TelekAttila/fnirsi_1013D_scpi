//----------------------------------------------------------------------------------------------------------------------------------

#ifndef SCPI_H
#define SCPI_H

//Run one line of SCPI commands received on the USB serial port. The line is changed while it is taken apart.
void scpi_execute(char *line);

#endif /* SCPI_H */

//----------------------------------------------------------------------------------------------------------------------------------
