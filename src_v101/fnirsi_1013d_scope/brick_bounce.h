//v1.01h5: Brick Bounce, a small hidden game (brick_bounce.c)

#ifndef BRICK_BOUNCE_H
#define BRICK_BOUNCE_H

//Runs the game until Close; draws over the whole screen, the caller redraws its page afterwards
void scope_brick_bounce(void);

#if 0 //v1.01h8: no diagnostics tab
//v1.01h7: TOP 10 for the diagnostics: load from the SD sector (number of entries), one entry (0 = empty)
uint32 brick_bounce_top_load(void);
uint32 brick_bounce_top_entry(uint32 i, char *name, uint32 *score, uint32 *level);
#endif

#endif
