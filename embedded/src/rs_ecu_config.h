/* Compile-time guarantees for every ECU translation unit: no floating point, no heap. */
#ifndef RS_ECU_CONFIG_H
#define RS_ECU_CONFIG_H

#if defined(__GNUC__) && !defined(__cplusplus)
#pragma GCC poison float double malloc calloc realloc free
#endif

#endif /* RS_ECU_CONFIG_H */
