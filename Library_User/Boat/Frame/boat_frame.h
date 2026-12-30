#ifndef _BOAT_FRAME_H_
#define _BOAT_FRAME_H_

#include "cytypes.h"
#include "event_sync.h"

/* Ping 350B theo khung SmartCharger (giữ tương thích máy chủ hiện tại) */
uint32_t Boat_Frame_Ping_Complete(uint8_t * buf,uint32_t size);
uint32_t Boat_Frame_Event(uint8_t *buf, uint32_t size);
uint8_t FrameCheck(uint8_t * buf,uint32_t size);

/* ĐỢT 3: Đóng gói khung sự kiện 8B tương thích cũ từ bản ghi đã peek (KHÔNG xóa hàng đợi).
 * Byte buf[6] (cột Group trên Backend C#) mã hóa trạng thái/mã bit lỗi chi tiết mà không cần sửa Backend! */
uint8_t  Boat_EncodeLegacyEventDetailByte(uint8_t event_code, uint32_t event_data);
uint32_t Boat_Frame_Event_FromRecord(const event_sync_record_t *rec, uint8_t *buf, uint32_t size);

/* ĐỢT 3: Hợp đồng gói tin JSON có phiên bản (v2) sẵn sàng cho đội Web/Server */
uint32_t Boat_Frame_TelemetryV2_Json(char *buf, uint32_t size);
uint32_t Boat_Frame_EventV2_Json(char *buf, uint32_t size,
                                 const event_sync_record_t *rec, uint8_t dup);

#endif
