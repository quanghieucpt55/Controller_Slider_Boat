/*---------------------------------------------------------------------------/
/  FatFs - FAT file system module configuration file (R0.12c)
/  Tối ưu cho Controller_Slider STM32F407: gọn nhẹ, không dùng heap/malloc,
/  tương thích 100% FAT16 / FAT32 trên Windows / Excel.
/---------------------------------------------------------------------------*/

#ifndef _FFCONF
#define _FFCONF 68300   /* Revision ID khớp với ff.h R0.12c */

#define _FS_READONLY     0   /* Cho phép Đọc & Ghi */
#define _FS_MINIMIZE     0   /* Giữ đầy đủ f_open, f_write, f_read, f_sync, f_lseek, f_truncate, f_stat */
#define _USE_STRFUNC     0   /* Format chuỗi bằng snprintf rồi ghi qua f_write */
#define _USE_FIND        0
#define _USE_MKFS        0   /* Thẻ SD format sẵn FAT16/FAT32 */
#define _USE_FASTSEEK    0
#define _USE_EXPAND      0
#define _USE_CHMOD       0
#define _USE_LABEL       0
#define _USE_FORWARD     0

#define _CODE_PAGE       1   /* ASCII chuẩn cho tên file 8.3 (không tốn bảng mã lớn) */
#define _USE_LFN         0   /* Tên file 8.3 (VD: D261214.CSV, EVENTS.CSV, EVT_Q.BIN) — 0 tốn Heap */
#define _MAX_LFN         255
#define _LFN_UNICODE     0
#define _STRF_ENCODE     3
#define _FS_RPATH        0

#define _VOLUMES         1   /* 1 ổ đĩa MicroSD ("0:") */
#define _STR_VOLUME_ID   0
#define _VOLUME_STRS     "SD"
#define _MULTI_PARTITION 0
#define _MIN_SS          512
#define _MAX_SS          512
#define _USE_TRIM        0
#define _FS_NOFSINFO     0

#define _FS_TINY         1   /* Dùng chung buffer 512B trong FATFS, tiết kiệm RAM cho mỗi FIL */
#define _FS_EXFAT        0
#define _FS_NORTC        0   /* Dùng get_fattime() lấy thời gian thực từ RTC / GPS */
#define _NORTC_MON       1
#define _NORTC_MDAY      1
#define _NORTC_YEAR      2026

#define _FS_LOCK         0
#define _FS_REENTRANT    0

#endif /* _FFCONF */
