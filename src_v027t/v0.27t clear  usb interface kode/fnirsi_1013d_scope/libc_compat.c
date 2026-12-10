//----------------------------------------------------------------------------------------------------------------------------------
// Minimal freestanding replacements for the few libc string functions some files call
// directly (strcmp, strncmp). The project is built with -nostdlib, so these are not
// supplied by a C library, same reason strlen.s/strcpy.s/memcpy.s/etc already exist.
//----------------------------------------------------------------------------------------------------------------------------------

#include "types.h"

int strcmp(const char *s1, const char *s2)
{
    while (*s1 && (*s1 == *s2))
    {
        s1++;
        s2++;
    }
    return *(const unsigned char *)s1 - *(const unsigned char *)s2;
}

int strncmp(const char *s1, const char *s2, int n)
{
    int i;

    for (i = 0; i < n; i++)
    {
        if (s1[i] != s2[i] || s1[i] == 0)
            return (unsigned char)s1[i] - (unsigned char)s2[i];
    }
    return 0;
}
