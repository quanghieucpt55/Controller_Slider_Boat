/* Stub cytypes.h cho test HOST (bản thật dùng __attribute__ chỉ có trong GCC) */
#ifndef INC_CYTYPES_H_
#define INC_CYTYPES_H_

#include <stdint.h>
#include <stddef.h>

#define uint8 uint8_t
#define uint16 uint16_t
#define uint32 uint32_t
#define int8 int8_t
#define int16 int16_t
#define int32 int32_t

#define CYRET_SUCCESS           (0x00u)
#define CYRET_EMPTY             (0x05u)
#define CY_PACKED_ATTR
#define CY_PACKED

typedef unsigned long cystatus;

#endif
