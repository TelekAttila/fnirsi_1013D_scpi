//----------------------------------------------------------------------------------------------------------------------------------

#ifndef SCPI_H
#define SCPI_H

//Run one line of SCPI commands received on the USB serial port. The line is changed while it is taken apart.
void scpi_execute(char *line);

//Choose how the scope presents itself: 0 under its own name, 1 as a Rigol DS1052E, for PC software
//that only talks to instruments it knows (sigrok's rigol-ds driver). As a Rigol *IDN? names that
//model and :WAVeform:DATA? answers in that model's format (600 points, its own scaling).
//Set with the "#IDN,RIGOL" / "#IDN,FNIRSI" command; not stored.
void scpi_set_rigol_identity(uint8 rigol);
uint8 scpi_get_rigol_identity(void);

#endif /* SCPI_H */

//----------------------------------------------------------------------------------------------------------------------------------
