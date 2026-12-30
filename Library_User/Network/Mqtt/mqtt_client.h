#ifndef __MQTTUSER_H_
#define __MQTTUSER_H_

#include "mqtt_connect.h"
#include "mqtt_publish.h"
#include "mqtt_subscrice.h"
#include "cytypes.h"
#include "mqtt_unsubscrice.h"
#include "mqtt_interface.h"
#include "boat_frame.h"
#include <stdbool.h>

typedef struct Client Client;
struct Client {
    unsigned int next_packetid;
    unsigned char *buf_recv;
    unsigned char *buf_resp;
    uint32_t * len_buf_recv;
    uint32_t size_buf_recv;
    uint32_t * len_buf_resp;
    uint32_t size_buf_resp;

    unsigned int keepAliveInterval;
    char ping_outstanding;
    int isconnected;

    void (*MessageHandle) (lwmqtt_message_t *);
    NetworkMqtt* ipstack;
};

/* USER */
#define MQTT_ALIVE 180
#define MQTT_USER "mqttscharge"
#define MQTT_PASSWORD "scharge555444"
#define MQTT_CLIENT_ID_BASE "scharge"

#define TOPIC_BOAT_SUB      "scharge/sub/"
#define TOPIC_BOAT_FIRM_SUB "scharge/firm/sub/"

uint8_t IsFindNewID(void);

// Hàm subcribe vào topic (topic đk chính và topic nhận yc OTA)
void Client_SubTopic_Boat(Client * c);
void Client_SubTopic_FirmwareUpdate(Client * c);

// Hàm connect tới Broker
void Client_ConnectBroker(Client * c);

//Hàm publish thông tin sự kiện lỗi, thay đổi trạng thái...
uint16_t Mqtt_NextPacketId(Client * c);
bool Client_PublishBoat_Event(Client * c);
bool Client_PublishBoat_Event_Ex(Client * c, uint32_t now_ms, uint16_t * out_packet_id);

/* Hàm publish dữ liệu chi tiết (trả true nếu đã gửi gói MQTT) */
bool Client_Ping_Boat(Client * c);// ping connect
bool Client_Ping_Boat_Ex(Client * c, uint16_t * out_packet_id);

/* ĐỢT 3: Đẩy bù điểm quỹ đạo/thông số 30s (TEL_Q.BIN) lên scharge/backup/<ID> (ưu tiên thấp hơn Event) */
bool Client_PublishBoat_Backup_Ex(Client * c, uint32_t now_ms, uint16_t * out_packet_id);

// Hàm giải mã dữ liệu nhận được
lwmqtt_err_t Mqtt_DecodePacket(Client * c);

// Hàm phản hồi lệnh đk và yc OTA cho server
void Client_PublishBoat_ResponseRemote(Client * c);;
void Client_PublishFirm_ResponseRemote(Client * c);
#endif

