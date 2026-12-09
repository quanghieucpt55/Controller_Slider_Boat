#include "main.h"
#include "global.h"
#include "clock.h"
#include "stdio.h"
#include "sim.h"
#include "mqtt_client.h"
#include "stdlib.h"
#include "mqtt_interface.h"
#include "network.h"
#include "string.h"
#include "sim_utils.h"
#include "remote_boat.h"
#include "uart_ring_buffer.h"
#include "sim_io.h"
#include "remote_firmware.h"
#include "VCU_State.h"

#define CMNET "\"APN\""

#define ENABLE_SIM_SLEEP
#define MODE_NOT_SECURITY 0
#define MODE_SSL 1

#define BUFFER_RECV_GPRS 500
#define BUFFER_RESP_GPRS 600
#define TIME_ON_MSG_MQTT 5

#define CYCLE_SEND netConfig.cycle_send_slow // gửi dữ liệu chậm khi thuyền không di chuyển
#define CYCLE_SEND_FAST netConfig.cycle_send_fast // gửi dữ liệu nhanh khi thuyền chạy

e_sim_work simCount=COUNT_SIM_PWON;
e_sim_status simStatus; // trạng thái sim
e_sim_messageType_t msgType;

uint8_t cmdStep=1,
        simStep=0,
        simTimeOut=0,
        haveDataGprs,
        simCycleSend=2;
uint8_t sim_signal_quanlity;// chất lượng sóng
uint8_t simRetryCount=0; // số lần thử kết nối
uint8_t simErrorRetry=0; // số lần thử mạng
uint8_t simCard, // lựa chon sim
        simRequireSendImmediate=0; // yêu cầu sim gửi dữ liệu ngay lập tức
uint8_t simModeSecurity=MODE_NOT_SECURITY;
uint8_t buffer_recv_gprs[BUFFER_RECV_GPRS + 1];
uint8_t buffer_resp_gprs[BUFFER_RESP_GPRS];
int16_t  SIM_HaveCommand=0;
uint8_t SIM_HaveAck = 0; // có phản hồi từ server
uint32_t len_buf_recv_gprs,len_buf_send_gprs;
int32_t lastTime2Sim=0,lastTime3Sim=0; // thời gian trễ thứ 2 của sim
int32_t gprs_timeNewMsgMqtt;
NetworkMqtt n_gprs;
Client c_gprs;
lwmqtt_message_t gprs_MsgMqtt;

/* ==================== EC800M-CN TCP/IP State & Modbus Debug ==================== */
#define SIM_QIOPEN_TIMEOUT_MS   150000u  /* Max 150s theo Quectel EC800M-CN TCP/IP spec */
#define SIM_QIACT_TIMEOUT_MS    150000u  /* Max 150s cho AT+QIACT=1 */
#define SIM_QICLOSE_TIMEOUT_MS   10000u  /* Max 10s cho AT+QICLOSE=0 */
#define SIM_QIDEACT_TIMEOUT_MS   40000u  /* Max 40s cho AT+QIDEACT=1 */
#define SIM_ESCAPE_GUARD_MS       1500u  /* Guard time >= 1s trước và sau +++ */

static uint8_t  simQiopenPending      = 0u; /* 1 = đang chờ phản hồi AT+QIOPEN */
static uint8_t  simPdpActivating      = 0u; /* 1 = đang chờ phản hồi AT+QIACT=1 */
static uint8_t  simTransparentMode    = 0u; /* 1 = module đã vào Transparent Mode */
static uint8_t  simConnectFailStreak  = 0u; /* số lần lỗi TCP liên tiếp trong phiên */
static uint32_t simStepTick           = 0u; /* mốc HAL_GetTick() cho non-blocking step */
static uint32_t simQiopenStartTick    = 0u; /* mốc HAL_GetTick() lúc gửi AT+QIOPEN */
static uint32_t simRxParsedPos        = 0u; /* vị trí đã quét dòng AT trong buffer_recv_gprs */

/* Cờ kết quả phân tích từng dòng AT trong hội thoại hiện tại */
static uint8_t simConvSawOk                 = 0u;
static uint8_t simConvSawConnect            = 0u;
static uint8_t simConvSawConnectFail        = 0u;
static uint8_t simConvSawError              = 0u;
static uint8_t simConvSawCmeError           = 0u;
static uint8_t simConvSawClosed             = 0u;
static uint8_t simConvSawNoCarrier          = 0u;
static uint8_t simConvQiactActiveValidIp    = 0u;
static uint8_t simConvQiactActiveNoIp       = 0u;
static uint8_t simConvQiopenUrcFail         = 0u;

/* Biến debug Modbus FC04 — KHÔNG tự xóa về 0 trước khi người dùng đọc */
static volatile uint16_t simUartRxTotalBytes = 0u;
static uint16_t simTcpErrorCode              = 0u; /* Reg 148: mã lỗi từ AT+QIGETERROR */
static uint16_t simTcpWaitSec                = 0u; /* Reg 149: thời gian chờ QIOPEN (giây) */
static uint16_t simTcpRetryTotal             = 0u; /* Reg 150: tổng số lần retry TCP */
static uint16_t simPdpState                  = (uint16_t)SIM_PDP_STATE_INACTIVE; /* Reg 151 */
static uint16_t simLastAtResp                = (uint16_t)SIM_AT_RESP_NONE;       /* Reg 153 */
static uint16_t simLastErrResp               = (uint16_t)SIM_AT_RESP_NONE;       /* Reg 154 */
static uint16_t simLastCmeError              = 0u;                               /* Reg 155 */
static char     simLastAtStr[8]              = {0, 0, 0, 0, 0, 0, 0, 0};         /* Reg 156..159 */

static void Sim_PollAtResponses(void);
static void Sim_SaveAtStr(const char *s);
static void Sim_RecordTimeout(const char *tag);


#define BUFFER_UART_SIZE 800
uint8_t buf_uart_sim[BUFFER_UART_SIZE];
ring_buffer_t tx_ring_buffer_sim;

void Sim_SwitchModeSecurity(void);

//-------------------------------------------------------------------------------//
int Sim_PWOn(void);
int Sim_StartUp(void);
int Sim_SelectSim(void);// 1
int Sim_SetUp(void);
int Sim_ConnectServer(void);
int Sim_MqttEstablish(void);
int Sim_MqttComunication(void);
int Sim_Disconnect(void);
int Sim_Sleep(void);
void Sim_MqttDecodeMsg(void);
void Sim_WakeUp(void);
void Sim1_CheckConnectServer(void);
void Sim_MqttMsgHandle(lwmqtt_message_t * msg);
uint16_t SendData_ThowGprs(uint8_t * buf_send,uint32_t lenBufferSend);
void NextCmdStep(void);
//-------------------------------------------------------------------------------//

void Sim_Init(void)
{

    n_gprs.mqttwrite=SendData_ThowGprs;
    n_gprs.type=TYPE_GPRS;

    c_gprs.buf_recv=buffer_recv_gprs;
    c_gprs.len_buf_recv=&len_buf_recv_gprs;
    c_gprs.size_buf_recv=BUFFER_RECV_GPRS;

    c_gprs.buf_resp=buffer_resp_gprs;
    c_gprs.len_buf_resp=&len_buf_send_gprs;
    c_gprs.size_buf_resp=BUFFER_RESP_GPRS;
    c_gprs.ipstack=&n_gprs;

    c_gprs.MessageHandle=Sim_MqttMsgHandle;

    tx_ring_buffer_sim.buffer=buf_uart_sim;
	tx_ring_buffer_sim.bufferSize=BUFFER_UART_SIZE;
	tx_ring_buffer_sim.head=0;
	tx_ring_buffer_sim.tail=0;

	/* Giữ PD15 (EN 3V9 AP64352) luôn ở mức HIGH */
	PWRKEY_Write(1);

	/* Enable the UART Data Register not empty Interrupt */
	__HAL_UART_ENABLE_IT(uart_sim, UART_IT_RXNE);
}
void Sim_Work(void)
{
	int result=0;
    /* Luôn giữ PD15 = HIGH trong suốt quá trình hoạt động */
    PWRKEY_Write(1);
    if (!simTransparentMode)
    {
        Sim_PollAtResponses();
    }
    Sim1_CheckConnectServer();
    Sim_MqttDecodeMsg();
    Sim_WakeUp();
	switch (simCount)
	{
		case COUNT_SIM_PWON:
			result=Sim_PWOn();
			break;
        case COUNT_SIM_SELECT:
            result=2;//Sim_SelectSim();
            break;
    	case COUNT_SIM_STARTUP:
        	result=Sim_StartUp(); // chọn nhà mạng
         	break;
		case COUNT_SIM_SETUP: // cài đặt mạng
			result=Sim_SetUp();
			break;
		case COUNT_SIM_CONNECT:// kết nối server
			result=Sim_ConnectServer();
			break;
        case COUNT_MQTT_ESTABLISH: // thiết lập kết nối mqtt connect, sub
            result=Sim_MqttEstablish();
            break;
        case COUNT_MQTT_COMUNICATION:
            result=Sim_MqttComunication();
            break;
        case COUNT_SIM_DISCONNECT:
        	 result=Sim_Disconnect();
            break;
        #ifdef ENABLE_SIM_SLEEP
        case COUNT_SIM_SLEEP:
            result=Sim_Sleep();
            break;
        #endif

		default:
			simCount=COUNT_SIM_PWON;
			result=0;
	}
	if (result>0)
	{
		simCount+=result-1;
		simStep=0;
        simTimeOut=0;
		simRetryCount=0;
	}
	if (result<0)
	{
    	simStep=0;
        simTimeOut=0;
	}
}


void Sim_MqttMsgHandle(lwmqtt_message_t * msg)
{
    gprs_MsgMqtt.type=msg->type;
    gprs_MsgMqtt.id=msg->id;
    switch(msg->type)
    {
        case LWMQTT_CONNACK_PACKET:
            break;
        case LWMQTT_CONNECT_PACKET:

            break;
        case LWMQTT_PUBLISH_PACKET:
        {
            if(cstrpos(TOPIC_BOAT_SUB,msg->topicName.data,msg->topicName.len))
            {
                RemoteBoat_ExcuteCommand(msg->payload,msg->payload_len);
            }
            else
            {
            	RemoteFirm_ExcuteCommand(msg->payload,msg->payload_len);
            }

        }
        break;
        case LWMQTT_PUBACK_PACKET:
            SIM_HaveAck = 1;
            break;
        case LWMQTT_PUBREC_PACKET:
        case LWMQTT_PUBREL_PACKET:
            break;
        case LWMQTT_SUBACK_PACKET:

            break;
    }
}

void UART_SIM_WriteByte(uint8_t c)
{
	int i = (tx_ring_buffer_sim.head + 1) % tx_ring_buffer_sim.bufferSize;
	while (i == tx_ring_buffer_sim.tail);

	tx_ring_buffer_sim.buffer[tx_ring_buffer_sim.head] = (uint8_t)c;
	tx_ring_buffer_sim.head = i;

	__HAL_UART_ENABLE_IT(uart_sim, UART_IT_TXE); // Enable UART transmission interrupt
}

void UART_SIM_PutArray(uint8_t * frame,uint32_t len)
{
	for(uint32_t i=0;i<len;i++)
	{
		UART_SIM_WriteByte(frame[i]);
	}
}

void UART_SIM_PutString(const char *str)
{
	 while(*str)
	{
		 UART_SIM_WriteByte(*str++);
	}
}


uint16_t SendData_ThowGprs(uint8_t * buf_send,uint32_t lenBufferSend)
{
	UART_SIM_PutArray(buf_send,lenBufferSend);
	return lenBufferSend;
}

cystatus Sim_CheckMsgMqtt(uint8_t typeMsg)
{
    if(gprs_MsgMqtt.type!=LWMQTT_NO_PACKET)
        if(gprs_MsgMqtt.type==typeMsg)
        {
            gprs_MsgMqtt.type=LWMQTT_NO_PACKET;// clear aviod duplicate data
            return CYRET_SUCCESS;
        }
    return CYRET_BAD_DATA;
}
void Stepto(int NewStep)
{
	simStep=NewStep;
	simTimeOut=0;
}
void Sim1CountTo(int count)
{
    simCount=count;
}
void NextStep(void)
{
	simStep++;
    for (int i=0;i<1000;i++);
	simTimeOut=0;
}
void NextCmdStep(void)
{
	cmdStep++;
    if (cmdStep>11)
        cmdStep=1;
}
void PreviousStep(void)
{
	simStep--;
	simTimeOut=0;
}
void Sim_ResetConversation(void)
{
	len_buf_recv_gprs=0;
    buffer_recv_gprs[0]=0;
    SIM_HaveCommand=0;
    haveDataGprs=0;
    simRxParsedPos=0;
    simConvSawOk=0;
    simConvSawConnect=0;
    simConvSawConnectFail=0;
    simConvSawError=0;
    simConvSawCmeError=0;
    simConvSawClosed=0;
    simConvSawNoCarrier=0;
    simConvQiactActiveValidIp=0;
    simConvQiactActiveNoIp=0;
    simConvQiopenUrcFail=0;
}
void Sim1_CountToStepTo(e_sim_work newCount,int newStep)
{
    if (newCount != COUNT_SIM_CONNECT)
    {
        simQiopenPending = 0u;
    }
    if (newCount != COUNT_SIM_SETUP)
    {
        simPdpActivating = 0u;
    }
	simStep=newStep;
	simTimeOut=0;
	simCount=newCount;
    simStepTick=HAL_GetTick();
    Sim_ResetConversation();
}

static void Sim_SaveAtStr(const char *s)
{
    uint8_t idx = 0u;
    while ((s[idx] != '\0') && (idx < 8u))
    {
        simLastAtStr[idx] = s[idx];
        idx++;
    }
    while (idx < 8u)
    {
        simLastAtStr[idx++] = '\0';
    }
}

static void Sim_RecordTimeout(const char *tag)
{
    simLastAtResp  = (uint16_t)SIM_AT_RESP_TIMEOUT;
    simLastErrResp = (uint16_t)SIM_AT_RESP_TIMEOUT;
    Sim_SaveAtStr(tag);
}

static int32_t Sim_ParseLeadingInt(const char *p, uint8_t *found)
{
    int32_t val = 0;
    uint8_t has_digit = 0u;
    while ((*p == ' ') || (*p == '\t'))
    {
        p++;
    }
    while ((*p >= '0') && (*p <= '9'))
    {
        val = (val * 10) + (int32_t)(*p - '0');
        has_digit = 1u;
        p++;
    }
    if (found != NULL)
    {
        *found = has_digit;
    }
    return val;
}

/* Kiểm tra chuỗi +QIACT: <cid>,<state>,<type>,"<ip>" cho context 1 */
static void Sim_ParseQiactLine(const char *line)
{
    const char *p = line + 7; /* sau "+QIACT:" */
    uint8_t ok_cid = 0u, ok_state = 0u;
    int32_t cid, state;

    while ((*p == ' ') || (*p == '\t')) p++;
    cid = Sim_ParseLeadingInt(p, &ok_cid);
    if (!ok_cid) return;

    p = strchr(p, ',');
    if (p == NULL) return;
    p++;
    state = Sim_ParseLeadingInt(p, &ok_state);
    if (!ok_state) return;

    if (cid != 1) return;
    if (state != 1)
    {
        return;
    }

    /* Tìm IP trong cặp dấu nháy kép "..." */
    const char *q1 = strchr(p, '"');
    if (q1 == NULL)
    {
        simConvQiactActiveNoIp = 1u;
        return;
    }
    q1++;
    const char *q2 = strchr(q1, '"');
    if ((q2 == NULL) || (q2 <= q1))
    {
        simConvQiactActiveNoIp = 1u;
        return;
    }

    /* Xác nhận có ít nhất 1 chữ số khác '0' và có dấu '.' (IPv4 hợp lệ != 0.0.0.0) hoặc ':' (IPv6) */
    uint8_t has_nonzero = 0u;
    uint8_t has_sep = 0u;
    for (const char *c = q1; c < q2; c++)
    {
        if ((*c >= '1') && (*c <= '9'))
        {
            has_nonzero = 1u;
        }
        if ((*c == '.') || (*c == ':'))
        {
            has_sep = 1u;
        }
    }

    if (has_nonzero && has_sep)
    {
        simConvQiactActiveValidIp = 1u;
    }
    else
    {
        simConvQiactActiveNoIp = 1u;
    }
}

/* Quét các dòng hoàn chỉnh (kết thúc bằng \r hoặc \n) trong buffer_recv_gprs */
static void Sim_PollAtResponses(void)
{
    uint32_t rx_len = len_buf_recv_gprs;
    if (rx_len > BUFFER_RECV_GPRS)
    {
        rx_len = BUFFER_RECV_GPRS;
    }

    while (simRxParsedPos < rx_len)
    {
        uint32_t term = simRxParsedPos;
        while ((term < rx_len) &&
               (buffer_recv_gprs[term] != '\r') &&
               (buffer_recv_gprs[term] != '\n'))
        {
            term++;
        }

        if (term >= rx_len)
        {
            /* Dòng chưa kết thúc bằng CR/LF -> chờ nhận đủ để không khớp nhầm CONNECT vs CONNECT FAIL */
            break;
        }

        char line[96];
        uint32_t lpos = 0u;
        for (uint32_t i = simRxParsedPos; (i < term) && (lpos < (sizeof(line) - 1u)); i++)
        {
            uint8_t ch = buffer_recv_gprs[i];
            if (ch != 0u)
            {
                line[lpos++] = (char)ch;
            }
        }
        line[lpos] = '\0';

        /* Tiến con trỏ qua CR/LF */
        simRxParsedPos = term + 1u;
        if ((buffer_recv_gprs[term] == '\r') &&
            (simRxParsedPos < rx_len) &&
            (buffer_recv_gprs[simRxParsedPos] == '\n'))
        {
            simRxParsedPos++;
        }

        /* Trim khoảng trắng đầu/cuối dòng */
        char *start = line;
        while ((*start == ' ') || (*start == '\t'))
        {
            start++;
        }
        size_t slen = strlen(start);
        while ((slen > 0u) && ((start[slen - 1u] == ' ') || (start[slen - 1u] == '\t')))
        {
            start[--slen] = '\0';
        }

        if (slen == 0u)
        {
            continue;
        }

        /* Bỏ qua dòng echo lệnh AT (nếu ATE0 chưa chạy) */
        if ((strncmp(start, "AT+", 3) == 0) ||
            (strcmp(start, "AT") == 0) ||
            (strcmp(start, "ATE0") == 0))
        {
            continue;
        }

        /* Phân loại chính xác theo toàn bộ dòng phản hồi */
        if (strcmp(start, "OK") == 0)
        {
            simConvSawOk  = 1u;
            simLastAtResp = (uint16_t)SIM_AT_RESP_OK;
            if (simLastAtStr[0] == '\0')
            {
                Sim_SaveAtStr("OK");
            }
        }
        else if ((strcmp(start, "CONNECT FAIL") == 0) ||
                 (strncmp(start, "CONNECT FAIL ", 13) == 0))
        {
            simConvSawConnectFail = 1u;
            simLastAtResp         = (uint16_t)SIM_AT_RESP_CONNECT_FAIL;
            simLastErrResp        = (uint16_t)SIM_AT_RESP_CONNECT_FAIL;
            Sim_SaveAtStr("CONNFAIL");
        }
        else if ((strcmp(start, "CONNECT") == 0) ||
                 (strcmp(start, "CONNECT OK") == 0) ||
                 ((strncmp(start, "CONNECT ", 8) == 0) && (strncmp(start + 8, "FAIL", 4) != 0)))
        {
            simConvSawConnect = 1u;
            simLastAtResp     = (uint16_t)SIM_AT_RESP_CONNECT;
            Sim_SaveAtStr("CONNECT");
        }
        else if (strcmp(start, "ERROR") == 0)
        {
            simConvSawError = 1u;
            simLastAtResp   = (uint16_t)SIM_AT_RESP_ERROR;
            simLastErrResp  = (uint16_t)SIM_AT_RESP_ERROR;
            Sim_SaveAtStr("ERROR");
        }
        else if (strncmp(start, "+CME ERROR", 10) == 0)
        {
            simConvSawCmeError = 1u;
            simLastAtResp      = (uint16_t)SIM_AT_RESP_CME_ERROR;
            simLastErrResp     = (uint16_t)SIM_AT_RESP_CME_ERROR;
            const char *colon  = strchr(start, ':');
            if (colon != NULL)
            {
                uint8_t has_code = 0u;
                int32_t cme = Sim_ParseLeadingInt(colon + 1, &has_code);
                if (has_code)
                {
                    simLastCmeError = (uint16_t)cme;
                }
            }
            Sim_SaveAtStr(start);
        }
        else if ((strcmp(start, "CLOSED") == 0) ||
                 (strncmp(start, "+QIURC: \"closed\"", 16) == 0))
        {
            simConvSawClosed = 1u;
            simLastAtResp    = (uint16_t)SIM_AT_RESP_CLOSED;
            simLastErrResp   = (uint16_t)SIM_AT_RESP_CLOSED;
            Sim_SaveAtStr("CLOSED");
        }
        else if (strcmp(start, "NO CARRIER") == 0)
        {
            simConvSawNoCarrier = 1u;
            simLastAtResp       = (uint16_t)SIM_AT_RESP_NO_CARRIER;
            simLastErrResp      = (uint16_t)SIM_AT_RESP_NO_CARRIER;
            Sim_SaveAtStr("NOCARIER");
        }
        else if (strncmp(start, "+QIGETERROR:", 12) == 0)
        {
            uint8_t has_err = 0u;
            int32_t qerr = Sim_ParseLeadingInt(start + 12, &has_err);
            simLastAtResp = (uint16_t)SIM_AT_RESP_QIGETERROR;
            if (has_err && (qerr > 0))
            {
                simTcpErrorCode = (uint16_t)qerr;
            }
            const char *desc = start + 12;
            while ((*desc == ' ') || (*desc == '\t')) desc++;
            Sim_SaveAtStr(desc);
        }
        else if (strncmp(start, "+QIACT:", 7) == 0)
        {
            simLastAtResp = (uint16_t)SIM_AT_RESP_QIACT;
            Sim_ParseQiactLine(start);
        }
        else if (strncmp(start, "+QIOPEN:", 8) == 0)
        {
            simLastAtResp = (uint16_t)SIM_AT_RESP_QIOPEN_URC;
            const char *comma = strchr(start + 8, ',');
            if (comma != NULL)
            {
                uint8_t has_err = 0u;
                int32_t uerr = Sim_ParseLeadingInt(comma + 1, &has_err);
                if (has_err && (uerr != 0))
                {
                    simTcpErrorCode      = (uint16_t)uerr;
                    simConvQiopenUrcFail = 1u;
                    simLastErrResp       = (uint16_t)SIM_AT_RESP_QIOPEN_URC;
                    Sim_SaveAtStr(start);
                }
            }
        }
        else
        {
            simLastAtResp = (uint16_t)SIM_AT_RESP_OTHER;
        }
    }
}


void Sim_UartIsrHandle(void)
{
	UART_HandleTypeDef *huart=uart_sim;
	uint32_t isrflags   = READ_REG(huart->Instance->SR);
	uint32_t cr1its     = READ_REG(huart->Instance->CR1);

    /* if DR is not empty and the Rx Int is enabled */
    if (((isrflags & USART_SR_RXNE) != RESET) && ((cr1its & USART_CR1_RXNEIE) != RESET))
    {

		huart->Instance->SR;                       /* Read status register */
        uint8_t c = huart->Instance->DR;     /* Read data register */
        unsigned char getchar=c;
		simUartRxTotalBytes++;
		gprs_timeNewMsgMqtt=millis();
		haveDataGprs=1;
		if (!SIM_HaveCommand)
		{
			buffer_recv_gprs[len_buf_recv_gprs++]=getchar;
			buffer_recv_gprs[len_buf_recv_gprs]=0;
			if (len_buf_recv_gprs>=BUFFER_RECV_GPRS)
				SIM_HaveCommand=1;
		}

    }

    /*If interrupt is caused due to Transmit Data Register Empty */
    if (((isrflags & USART_SR_TXE) != RESET) && ((cr1its & USART_CR1_TXEIE) != RESET))
    {
    	if(tx_ring_buffer_sim.head == tx_ring_buffer_sim.tail)
		{
		  // Buffer empty, so disable interrupts
		  __HAL_UART_DISABLE_IT(huart, UART_IT_TXE);

		}

    	else
		{
		  // There is more data in the output buffer. Send the next byte
		  unsigned char c = tx_ring_buffer_sim.buffer[tx_ring_buffer_sim.tail];
		  tx_ring_buffer_sim.tail = (tx_ring_buffer_sim.tail + 1) % tx_ring_buffer_sim.bufferSize;

		  huart->Instance->SR;
		  huart->Instance->DR = c;

		}
    }
}


uint8_t IsOnMessageMqtt(void)
{
    if(haveDataGprs)
    {
        if((millis()-gprs_timeNewMsgMqtt)>TIME_ON_MSG_MQTT)
        {
            return 1;
        }
    }
    return 0;
}
unsigned char UartSimBufferSize_OverFlow(void)
{
	return SIM_HaveCommand;
}
uint16_t UartSimBufferSize(void )
{
	return len_buf_recv_gprs;
}
void GPRS_Ask(const char cmd[])
{
	/* Không gửi thêm lệnh AT khi QIOPEN đang chờ phản hồi */
	if (simQiopenPending)
	{
		return;
	}
	/* Không gửi AT thông thường khi module đang ở Transparent Mode (chỉ cho phép chuỗi thoát +++) */
	if (simTransparentMode && (strcmp(cmd, "+++") != 0))
	{
		return;
	}
	Sim_ResetConversation();
	UART_SIM_PutString(cmd);
	NextStep();
}
char Wait(unsigned char t)
{
	if (IsSecondChange())
	{
		if (simTimeOut==0)
			simTimeOut=t-1;
		else
			simTimeOut--;
		if (simTimeOut==0)
			return 2;
	}
	return 0;
}
void SimWait2_Reset(void)
{
    lastTime2Sim=millis();
}
void SimWait3_Reset(void)
{
    lastTime3Sim=millis();
}

uint8_t SimWait2(int32_t delay)
{
    if(millis()-lastTime2Sim>=delay)
    {
        lastTime2Sim=millis();
        return 1;
    }
    return 0;
}

uint8_t SimWait3(int32_t delay)
{
    if(millis()-lastTime3Sim>=delay)
    {
        lastTime3Sim=millis();
        return 1;
    }
    return 0;
}

unsigned char WaitAnswer(const char answer[])
{
	return(cstrpos(answer,(char *)buffer_recv_gprs,UartSimBufferSize()));
}
void PWRKEY_Off()
{
    PWRKEY_Write(0);
}
void PWRKEY_On()
{
    PWRKEY_Write(1);
}


uint8_t Sim_SignalQuanlityPercent(void)
{
    return sim_signal_quanlity;
}

//return:
// 0: dang thuc hien
// <0(0xFF): Co loi, phai khoi dong lai
// >0: Thanh cong
// Step Inc = return +/(-) 1
int Sim_PWOn(void)			// 0
{
    simStatus=Sim_StartUp_Status;
    PWRKEY_On(); /* Luôn giữ PD15 = HIGH */
	switch(simStep)
	{
		case 0x00:					// Kiểm tra phản hồi AT (nếu module đã bật sẵn)
			simRetryCount=0;
			simQiopenPending=0u;
			simPdpActivating=0u;
			if (simTransparentMode)
			{
				simStepTick=HAL_GetTick();
				Stepto(0x02);
				break;
			}
			simStepTick=HAL_GetTick();
			GPRS_Ask("AT\r\n");
			break;
		case 0x01:
			if (simConvSawOk || WaitAnswer("OK"))
            {
                return 2;
            }
			else if ((HAL_GetTick() - simStepTick) >= 2000u)
			{
				simStepTick=HAL_GetTick();
				NextStep();
			}
			break;
		case 0x02:					// Guard time >= 1.5s không gửi dữ liệu trước +++
			if ((HAL_GetTick() - simStepTick) >= SIM_ESCAPE_GUARD_MS)
		  	{
				Sim_ResetConversation();
				UART_SIM_PutString("+++");
				simStepTick=HAL_GetTick();
				NextStep();
			}
			break;
		case 0x03:					// Guard time >= 1.5s sau +++, thoát Transparent Mode (PD15 vẫn HIGH)
			if ((HAL_GetTick() - simStepTick) >= SIM_ESCAPE_GUARD_MS)
		  	{
		  		simTransparentMode=0u;
		  		NextStep();
		  	}
			break;
		case 0x04:
			simStepTick=HAL_GetTick();
			GPRS_Ask("\r\nAT\r\n");
			break;
		case 0x05:
			if (simConvSawOk || WaitAnswer("OK"))
            {
                simErrorRetry=0;
				return 2;
            }
			else if ((HAL_GetTick() - simStepTick) >= 3000u)
			{
                if (simRetryCount++ < 5)
                {
                    Stepto(0x04);
                }
                else
                {
                    return -1;
                }
            }
            break;
		default:
			Stepto(0x00);
			break;
	}
	return 0;
}

int Sim_SelectSim(void)// 1
{
    switch(simStep)
    {

        case 2:
            GPRS_Ask("AT+CPIN?\r\n");
            break;
        case 3:

            if(WaitAnswer("ERROR"))
            {
                NextStep();
            }
            else if (WaitAnswer("+CPIN: READY")||WaitAnswer("OK"))
                return 2;
            else if (Wait(3))
                return -1;
            break;
        case 4:
            GPRS_Ask("AT+QDSIM=?\r\n");
            break;
        case 5:
            if(WaitAnswer("+QDSIM: 0"))
            {
                simCard=1;//chuyển sang sim 2
                NextStep();
            }
            else
                if(WaitAnswer("+QDSIM: 1"))
                {
                    simCard=0;
                    NextStep();
                }
            else if(Wait(2))
            {
                simCard=!simCard;
                NextStep();
            }
            break;
        case 6:
            if(simCard)// đang ở sim 1 -> chuyển sim 2
            {
                GPRS_Ask("AT+QDSIM=1,1\r\n");// chuyển sim 2
            }
            else
            {
                GPRS_Ask("AT+QDSIM=0,1\r\n");
            }
            break;
        case 7:
            GPRS_Ask("AT+QPOWD=0\r\n");
            break;
        case 8:
            if(WaitAnswer("OK"))
                return -1;
            else
                if(Wait(2))
                    return -2;

            break;
    }
    return 0;
}

int Sim_StartUp(void)			// 2
{
	switch (simStep)
	{
//        case 0:
//            GPRS_Ask("AT+QSIMDET=1,0\r\n");
//        break;
//        case 1:
//            if (WaitAnswer("OK"))						// Module buffer_recv_gprs
//				NextStep();
//			else if (Wait(3))	//2								// Module don't buffer_recv_gprs or No SIM
//            {
//                Sim1_CountToStepTo(COUNT_SIM_PWON,2);
//            }
//        break;
		case 0x02:
			GPRS_Ask("AT+CPIN?\r\n");							// Test connection
			break;
		case 0x03:
			if (WaitAnswer("+CPIN: READY")||WaitAnswer("OK"))						// Module buffer_recv_gprs
			 NextStep();
			else if (Wait(2))	//2								// Module don't buffer_recv_gprs or No SIM
            {
                if(WaitAnswer("NO SIM"))
                {
                    simStatus=Sim_NoSim_Status;
                }
                Sim1_CountToStepTo(COUNT_SIM_PWON,2);
            }
			break;
		case 0x04:												// Check NetworkMqtt SIM_PROVIDER
			GPRS_Ask("AT+COPS?\r\n");							// Test connection
            simStatus=Sim_CheckSignal_Status_1;
			break;
		case 0x05:
			if (WaitAnswer("+COPS: 0,"))
			{
                if(Wait(2)) {
                    simErrorRetry=0;
                    NextStep();
                }	    
			}
			else if (Wait(5))//2							// Module don't buffer_recv_gprs or No SIM
			{
                											// WaitAnswer("+COPS: 0")
                if (++simErrorRetry>=4)
                {
                    Sim1_CountToStepTo(COUNT_SIM_PWON,2);
                    return 0;
                } else {
                    return -1;
                }
			}
			break;
        case 0x06:
            GPRS_Ask("AT+CSQ\r\n");
            break;
        case 0x07:
            if(WaitAnswer("OK"))
            {
                // lấy chất lượng đường truyền
                uint8_t pos=WaitAnswer("+CSQ: ");
                if(pos>0)
                {
                    sim_signal_quanlity=(buffer_recv_gprs[pos]-'0')*10+(buffer_recv_gprs[pos+1]-'0');
                    // quy đổi sang phần trăm
                    sim_signal_quanlity=Sim_CalculatorSignal(sim_signal_quanlity);
                }
                NextStep();
            }
			else if(Wait(2))
				return -2;
            break;
        case 0x08:
			GPRS_Ask("ATE0\r\n"); // tat echo
			break;
		case 0x09:
			if(WaitAnswer("OK"))
				NextStep();
			else if(Wait(2))
				return -2;
			break;

        case 14: // end set up!
            return 2;
        break;
		default:
			NextStep();
	}
	return 0;
}


int Sim_SetUp(void)
{
    simStatus=Sim_CheckSignal_Status_2;
    switch (simStep)
	{
        case 0:
            simErrorRetry=0;
            simPdpActivating=0u;
            simStepTick=HAL_GetTick();
            GPRS_Ask("AT+CGATT=1\r\n");
            break;
        case 1:
            if (simConvSawOk)
            {
                NextStep();
            }
            else if (simConvSawError || simConvSawCmeError || ((HAL_GetTick() - simStepTick) >= 5000u))
            {
                if (++simErrorRetry >= 10u)
                {
                    simErrorRetry = 0u;
                    Sim1_CountToStepTo(COUNT_SIM_PWON, 0);
                    return 0;
                }
                Stepto(0);
            }
            break;
        case 2:
            simStepTick=HAL_GetTick();
            GPRS_Ask("AT+CGATT?\r\n");
            break;
        case 3:
            if (WaitAnswer("+CGATT: 1") && simConvSawOk)
            {
                simErrorRetry=0;
                NextStep();
            }
            else if (simConvSawError || simConvSawCmeError)
            {
                Sim1_CountToStepTo(COUNT_SIM_PWON, 0);
                return 0;
            }
            else if ((HAL_GetTick() - simStepTick) >= 3000u)
            {
                if (++simErrorRetry >= 10u)
                {
                    simErrorRetry = 0u;
                    Sim1_CountToStepTo(COUNT_SIM_STARTUP, 2);
                    return 0;
                }
                Stepto(2);
            }
            break;
        case 4:
            simStepTick=HAL_GetTick();
            GPRS_Ask("AT+QICSGP=1\r\n");
            break;
        case 5:
            if (simConvSawOk || simConvSawError || simConvSawCmeError || ((HAL_GetTick() - simStepTick) >= 3000u))
            {
                NextStep();
            }
            break;
        case 6:
            /* Kiểm tra AT+QIACT? trước: nếu PDP context 1 đã active & có IP hợp lệ thì không gọi lại AT+QIACT=1 */
            simPdpActivating=0u;
            simStepTick=HAL_GetTick();
            GPRS_Ask("AT+QIACT?\r\n");
            break;
        case 7:
            if (simConvSawOk)
            {
                if (simConvQiactActiveValidIp)
                {
                    simPdpState = (uint16_t)SIM_PDP_STATE_ACTIVE_IP_OK;
                    return 2;
                }
                simPdpState = simConvQiactActiveNoIp
                            ? (uint16_t)SIM_PDP_STATE_ACTIVE_NO_IP
                            : (uint16_t)SIM_PDP_STATE_INACTIVE;
                NextStep();
            }
            else if (simConvSawError || simConvSawCmeError || ((HAL_GetTick() - simStepTick) >= 5000u))
            {
                NextStep();
            }
            break;
        case 8:
            /* Kích hoạt PDP context 1 — theo tài liệu EC800M-CN thời gian phản hồi tối đa 150s */
            simStepTick=HAL_GetTick();
            simPdpActivating=1u;
            GPRS_Ask("AT+QIACT=1\r\n");
            break;
        case 9:
            if (simConvSawOk)
            {
                simPdpActivating=0u;
                NextStep();
            }
            else if (simConvSawError || simConvSawCmeError)
            {
                simPdpActivating=0u;
                simPdpState = (uint16_t)SIM_PDP_STATE_ERROR;
                Stepto(12);
            }
            else if ((HAL_GetTick() - simStepTick) >= SIM_QIACT_TIMEOUT_MS)
            {
                simPdpActivating=0u;
                simPdpState = (uint16_t)SIM_PDP_STATE_ERROR;
                Sim_RecordTimeout("QIACT150");
                Stepto(12);
            }
            break;
        case 10:
            /* Xác nhận lại bằng AT+QIACT? để chắc chắn PDP đã active và module đã được cấp IP */
            simStepTick=HAL_GetTick();
            GPRS_Ask("AT+QIACT?\r\n");
            break;
        case 11:
            if (simConvSawOk)
            {
                if (simConvQiactActiveValidIp)
                {
                    simPdpState = (uint16_t)SIM_PDP_STATE_ACTIVE_IP_OK;
                    return 2;
                }
                simPdpState = simConvQiactActiveNoIp
                            ? (uint16_t)SIM_PDP_STATE_ACTIVE_NO_IP
                            : (uint16_t)SIM_PDP_STATE_INACTIVE;
                Stepto(14);
            }
            else if (simConvSawError || simConvSawCmeError || ((HAL_GetTick() - simStepTick) >= 5000u))
            {
                simPdpState = (uint16_t)SIM_PDP_STATE_ERROR;
                Stepto(12);
            }
            break;
        case 12:
            /* Lấy mã lỗi PDP ngay bằng AT+QIGETERROR */
            simStepTick=HAL_GetTick();
            GPRS_Ask("AT+QIGETERROR\r\n");
            break;
        case 13:
            if (simConvSawOk || simConvSawError || simConvSawCmeError || ((HAL_GetTick() - simStepTick) >= 3000u))
            {
                Stepto(14);
            }
            break;
        case 14:
            simStepTick=HAL_GetTick();
            GPRS_Ask("AT+QIDEACT=1\r\n");
            break;
        case 15:
            if (simConvSawOk || simConvSawError || simConvSawCmeError || ((HAL_GetTick() - simStepTick) >= SIM_QIDEACT_TIMEOUT_MS))
            {
                if (++simErrorRetry >= 3u)
                {
                    simErrorRetry = 0u;
                    Sim1_CountToStepTo(COUNT_SIM_PWON, 0);
                    return 0;
                }
                return -1;
            }
            break;
		default:
			Stepto(0);
			break;
	}
	return 0;
}


int Sim_ConnectServer(void)				// 4
{
    simStatus=Sim_Connecting_Status;
	switch (simStep)
	{
        case 0:
            /* Bước 0: Kiểm tra AT+QIACT? xác nhận PDP đã kích hoạt & có IP hợp lệ trước khi mở TCP */
            simQiopenPending = 0u;
            simStepTick      = HAL_GetTick();
            GPRS_Ask("AT+QIACT?\r\n");
            break;

        case 1:
            if (simConvSawOk)
            {
                if (simConvQiactActiveValidIp)
                {
                    simPdpState = (uint16_t)SIM_PDP_STATE_ACTIVE_IP_OK;
                    Stepto(2);
                }
                else
                {
                    simPdpState = simConvQiactActiveNoIp
                                ? (uint16_t)SIM_PDP_STATE_ACTIVE_NO_IP
                                : (uint16_t)SIM_PDP_STATE_INACTIVE;
                    Sim1_CountToStepTo(COUNT_SIM_SETUP, 6);
                    return 0;
                }
            }
            else if (simConvSawError || simConvSawCmeError)
            {
                simPdpState = (uint16_t)SIM_PDP_STATE_ERROR;
                Stepto(4);
            }
            else if ((HAL_GetTick() - simStepTick) >= 5000u)
            {
                Sim_RecordTimeout("QIACT?TO");
                Sim1_CountToStepTo(COUNT_SIM_SETUP, 6);
                return 0;
            }
            break;

        case 2:
        {
            /* Bước 2: Mở kết nối TCP Transparent Mode (<access_mode>=2) tới SIM_SERVER_HOST:SERVER_PORT */
            char strConnection[100];
            memset(strConnection, 0, sizeof(strConnection));
            snprintf(strConnection, sizeof(strConnection),
                     "AT+QIOPEN=1,0,\"TCP\",\"%s\",%d,0,2\r\n",
                     SIM_SERVER_HOST, (int)SERVER_PORT);
            simQiopenPending   = 0u;
            GPRS_Ask(strConnection); /* chuyển simStep -> 3 */
            simQiopenPending   = 1u;
            simQiopenStartTick = HAL_GetTick();
            simTcpWaitSec      = 0u;
        }
        break;

        case 3:
        {
            /* Bước 3: Chờ phản hồi QIOPEN non-blocking tối đa 150 giây (không gửi thêm lệnh AT) */
            uint32_t elapsed_ms = HAL_GetTick() - simQiopenStartTick;
            uint32_t elapsed_s  = elapsed_ms / 1000u;
            simTcpWaitSec       = (elapsed_s > 150u) ? 150u : (uint16_t)elapsed_s;

            if (simConvSawConnect)
            {
                /* Đã nhận dòng chính xác CONNECT -> module vào Transparent Mode */
                simQiopenPending     = 0u;
                simTransparentMode   = 1u;
                simConnectFailStreak = 0u;
                Sim_ResetConversation();
                return 2;
            }
            else if (simConvSawError ||
                     simConvSawCmeError ||
                     simConvSawConnectFail ||
                     simConvSawClosed ||
                     simConvSawNoCarrier ||
                     simConvQiopenUrcFail)
            {
                /* QIOPEN báo lỗi -> gửi ngay AT+QIGETERROR trước khi cleanup hoặc retry */
                simQiopenPending   = 0u;
                simTransparentMode = 0u;
                simTcpRetryTotal++;
                simConnectFailStreak++;
                Stepto(4);
            }
            else if (elapsed_ms >= SIM_QIOPEN_TIMEOUT_MS)
            {
                /* Quá 150s chưa có phản hồi */
                simQiopenPending   = 0u;
                simTransparentMode = 0u;
                simTcpWaitSec      = 150u;
                simTcpRetryTotal++;
                simConnectFailStreak++;
                Sim_RecordTimeout("TO150S");
                Stepto(4);
            }
        }
        break;

        case 4:
            /* Bước 4: Gửi ngay AT+QIGETERROR để lấy mã lỗi TCP trước khi đóng socket / retry */
            simQiopenPending   = 0u;
            simTransparentMode = 0u;
            simStepTick        = HAL_GetTick();
            GPRS_Ask("AT+QIGETERROR\r\n");
            break;

        case 5:
            if (simConvSawOk || simConvSawError || simConvSawCmeError || ((HAL_GetTick() - simStepTick) >= 3000u))
            {
                Stepto(6);
            }
            break;

        case 6:
            /* Bước 6: Đóng connectID 0 để dọn sạch socket trước khi thử lại */
            simStepTick = HAL_GetTick();
            GPRS_Ask("AT+QICLOSE=0\r\n");
            break;

        case 7:
            if (simConvSawOk || simConvSawError || simConvSawCmeError || ((HAL_GetTick() - simStepTick) >= SIM_QICLOSE_TIMEOUT_MS))
            {
                simStepTick = HAL_GetTick();
                Stepto(8);
            }
            break;

        case 8:
            /* Bước 8: Chờ 3s non-blocking trước khi retry */
            if ((HAL_GetTick() - simStepTick) >= 3000u)
            {
                if (simConnectFailStreak >= 3u)
                {
                    simConnectFailStreak = 0u;
                    Sim1_CountToStepTo(COUNT_SIM_DISCONNECT, 0);
                    return 0;
                }
                Stepto(0);
            }
            break;

		default:
			Stepto(0);
			break;
	}
	return 0;
}


int Sim_Disconnect(void)
{
    simStatus=Sim_Disconnected_Status;
    simQiopenPending=0u;
	switch (simStep)
	{
		case 0:
            if (!simTransparentMode)
            {
                /* Đã ở AT Command Mode -> bỏ qua +++ để không chèn +++ vào bộ đệm lệnh AT */
                Stepto(5);
                break;
            }
            simStepTick = HAL_GetTick();
            NextStep();
            break;
		case 1:
            /* Guard time >= 1.5s im lặng trước +++ */
			if ((HAL_GetTick() - simStepTick) >= SIM_ESCAPE_GUARD_MS)
			{
				GPRS_Ask("+++"); /* chuyển simStep -> 2 */
				simStepTick = HAL_GetTick();
			}
			break;
		case 2:
            /* Guard time >= 1.5s im lặng sau +++ */
			if ((HAL_GetTick() - simStepTick) >= SIM_ESCAPE_GUARD_MS)
			{
				simTransparentMode = 0u;
				NextStep();
			}
			break;
        case 3:
            /* Đồng bộ lại trình phân tích lệnh AT */
            simStepTick = HAL_GetTick();
            GPRS_Ask("\r\nAT\r\n");
            break;
        case 4:
            if (simConvSawOk || simConvSawError || ((HAL_GetTick() - simStepTick) >= 2000u))
            {
                NextStep();
            }
            break;
		case 5:
			simStepTick = HAL_GetTick();
			GPRS_Ask("AT+QICLOSE=0\r\n");
			break;
		case 6:
			if (simConvSawOk || simConvSawError || simConvSawCmeError || ((HAL_GetTick() - simStepTick) >= SIM_QICLOSE_TIMEOUT_MS))
			{
                NextStep();
			}
			break;
        case 7:
            simStepTick = HAL_GetTick();
            GPRS_Ask("AT+QIDEACT=1\r\n");
            break;
        case 8:
            if (simConvSawOk || simConvSawError || simConvSawCmeError || ((HAL_GetTick() - simStepTick) >= SIM_QIDEACT_TIMEOUT_MS))
            {
                simPdpState = (uint16_t)SIM_PDP_STATE_INACTIVE;
                NextStep();
            }
            break;
        case 9:
            Sim1_CountToStepTo(COUNT_SIM_SETUP, 0);
            return 1;
		default:
			Stepto(0);
			break;
	}
	return 0;
}


int Sim_MqttEstablish(void)
{
    switch(simStep)
    {
        case 0:
            NextStep();
            break;
        case 1:
            if(Wait(2))
                NextStep();
            break;
        case 2:
            Sim_ResetConversation();
            Client_ConnectBroker(&c_gprs);
            NextStep();
            break;
        case 3:
            if(Sim_CheckMsgMqtt(LWMQTT_CONNACK_PACKET)==CYRET_SUCCESS)
            {
    			NextStep();
            }
            else if(Wait(10))
            {
                Sim1_CountToStepTo(COUNT_SIM_DISCONNECT,0);
                return 1;
            }
            break;
       case 4:// mqtt subsribe
            Sim_ResetConversation();
            Client_SubTopic_Boat(&c_gprs);
            NextStep();
            break;
        case 5:
            if(Sim_CheckMsgMqtt(LWMQTT_SUBACK_PACKET)==CYRET_SUCCESS)
            {
                NextStep();
            }
            else if(Wait(10))// no respond server
            {
                Sim1_CountToStepTo(COUNT_SIM_DISCONNECT,0);
                return 1;
            }
            break;
        case 6:
        	Sim_ResetConversation();
        	Client_SubTopic_FirmwareUpdate(&c_gprs);
			NextStep();
        	break;
        case 7:
        	if(Sim_CheckMsgMqtt(LWMQTT_SUBACK_PACKET)==CYRET_SUCCESS)
			{
				// SimWait2_Reset();// xóa thời gian timer 2 đi
				// SimWait3_Reset();// xóa thời gian timer 2 đi
				Sim_ResetConversation();
				Sim_RequireSendImmediate();// yêu cầu sim gửi ngay lập tức lần đầu kết nối
				return 2;
			}
			else if(Wait(10))// no respond server
			{
				Sim1_CountToStepTo(COUNT_SIM_DISCONNECT,0);
				return 1;
			}
			break;
        	break;
        default:
            NextStep();
    }
    return 0;
}

void Sim_MqttDecodeMsg(void)
{
    if(simCount==COUNT_MQTT_ESTABLISH || simCount==COUNT_MQTT_COMUNICATION)
    {
        if(IsOnMessageMqtt())
        {
            Mqtt_DecodePacket(&c_gprs);
            Sim_ResetConversation();
        }
    }
}

int Sim_MqttComunication(void)
{
    if(IsFindNewID())// tìm thấy ID mới ->disconnect đế sub lại
    {
        Sim1_CountToStepTo(COUNT_SIM_DISCONNECT,0);
        return 1;
    }
    simStatus=Sim_Connected_Status;
    Client_PublishBoat_ResponseRemote(&c_gprs);
    Client_PublishFirm_ResponseRemote(&c_gprs);

    // gửi dữ liệu giám sát theo điều kiện chạy/dừng
    switch(simStep)
    {
        case 0:
            NextStep();
            break;
        case 1:
            if (vcu_state==VCU_STATE_CAN || vcu_state==VCU_STATE_PHYSICAL) {
                if (simCycleSend!=CYCLE_SEND_FAST) 
                    simCycleSend=CYCLE_SEND_FAST;
            } else {
                if (simCycleSend!=CYCLE_SEND)
                    simCycleSend=CYCLE_SEND;
            }
            if (simCycleSend < 2u) {
                simCycleSend = 2u;
            } else if (simCycleSend > 120u) {
                simCycleSend = 10u;
            }
            if(Wait(simCycleSend)||simRequireSendImmediate)
            {
                msgType=SIM_MESSAGE_TYPE_PING;
                if(simRequireSendImmediate)
                {
                    simRequireSendImmediate=0;
                    simCycleSend=2;
                }
                SIM_HaveAck = 0;
                gprs_MsgMqtt.type = LWMQTT_NO_PACKET;
                if (Client_Ping_Boat(&c_gprs))
                {
                    NextStep();
                }
            } else {
                msgType=SIM_MESSAGE_TYPE_EVENT;
                SIM_HaveAck = 0;
                gprs_MsgMqtt.type = LWMQTT_NO_PACKET;
                if (Client_PublishBoat_Event(&c_gprs))// gửi sự kiện
                    NextStep();
            }
            break;
        case 2:
            if(SIM_HaveAck || (Sim_CheckMsgMqtt(LWMQTT_PUBACK_PACKET)==CYRET_SUCCESS))
            {
                SIM_HaveAck = 0;
                gprs_MsgMqtt.type = LWMQTT_NO_PACKET;
                return -1;
            }
            else if(Wait(6))// đợi 6s cho mạng 4G
            {
                // không có phản hồi từ phía server ,tiếp tục gửi thêm 1 lần nữa
                SIM_HaveAck = 0;
                gprs_MsgMqtt.type = LWMQTT_NO_PACKET;
            	if (msgType == SIM_MESSAGE_TYPE_PING) {
                    if (Client_Ping_Boat(&c_gprs))
                        NextStep();
                    else
                        return -1;
                } else if (msgType == SIM_MESSAGE_TYPE_EVENT) {
                    if (Client_PublishBoat_Event(&c_gprs))// gửi sự kiện
                        NextStep();
                    else
                        return -1;
                }
            }
            break;
        case 3:
            if(SIM_HaveAck || (Sim_CheckMsgMqtt(LWMQTT_PUBACK_PACKET)==CYRET_SUCCESS))
            {
                SIM_HaveAck = 0;
                gprs_MsgMqtt.type = LWMQTT_NO_PACKET;
                return -1;
            }
            else if(Wait(6))
            {
                Sim1_CountToStepTo(COUNT_SIM_DISCONNECT,0);
                return 1;
            }
            break;
            default:
                NextStep();
    }
    return 0;
}

int Sim_Sleep(void)
{
    simStatus=Sim_Sleep_Status;
    sim_signal_quanlity=200;// chạy chế độ mạng lan , dừng sim
    switch(simStep)
    {
        case 0:
            PWRKEY_Off();
            if(Wait(1))
                NextStep();
            break;
        case 1:
            PWRKEY_On();// Reset
            if(Wait(1))
                NextStep();
            break;
        case 2:
            PWRKEY_Off();
            if(Wait(5))
				NextStep();
            break;
        case 3:
            if(Network_CheckInterfaceStatus(INTERFACE_GPRS)==INTERFACE_NEED_RUN)
            {
                Sim1_CountToStepTo(COUNT_SIM_PWON,0);// restart modul sim
                return 1;
            }
            else
            {

            }
            break;
    }
    return 0;
}
void Sim1_CheckConnectServer(void)
{
    static uint32 timeOutConnectServer=0;
    if(IsSecondChange())
    {
        if(simCount!=COUNT_MQTT_COMUNICATION)
        {
            /* Không để watchdog kết nối reset module khi QIOPEN hoặc QIACT đang chờ phản hồi hợp lệ (tối đa 150s) */
            if (simQiopenPending || simPdpActivating)
            {
                return;
            }
            if(++timeOutConnectServer>=300u)
            {
                timeOutConnectServer=0;
                if (simTransparentMode)
                {
                    /* Đang ở Transparent Mode -> thoát qua +++ tại COUNT_SIM_DISCONNECT, không gửi AT trực tiếp */
                    Sim1_CountToStepTo(COUNT_SIM_DISCONNECT,0);
                }
                else
                {
                    Sim1_CountToStepTo(COUNT_SIM_PWON,0);
                }
                return ;
            }
        }
        else
        {
            timeOutConnectServer=0;
        }
    }
}

/* ==================== Getters phục vụ Modbus FC04 Debug ==================== */
uint16_t Sim_GetDebugTcpError(void)
{
    return simTcpErrorCode;
}

uint16_t Sim_GetDebugTcpWaitSec(void)
{
    return simTcpWaitSec;
}

uint16_t Sim_GetDebugTcpRetryTotal(void)
{
    return simTcpRetryTotal;
}

uint16_t Sim_GetDebugPdpState(void)
{
    return simPdpState;
}

uint16_t Sim_GetDebugUartRxCount(void)
{
    return simUartRxTotalBytes;
}

uint16_t Sim_GetDebugLastAtResp(void)
{
    return simLastAtResp;
}

uint16_t Sim_GetDebugLastErrResp(void)
{
    return simLastErrResp;
}

uint16_t Sim_GetDebugLastCmeError(void)
{
    return simLastCmeError;
}

uint16_t Sim_GetDebugLastAtWord(uint8_t word_idx)
{
    if (word_idx >= 4u)
    {
        return 0u;
    }
    uint8_t hi = (uint8_t)simLastAtStr[word_idx * 2u];
    uint8_t lo = (uint8_t)simLastAtStr[(word_idx * 2u) + 1u];
    return (uint16_t)(((uint16_t)hi << 8) | (uint16_t)lo);
}

void Sim_SwitchModeSecurity(void)
{
    simModeSecurity=!simModeSecurity;
}

void Sim_WakeUp(void)
{
    if(simCount!=COUNT_SIM_SLEEP)
    {
        if(Network_CheckInterfaceStatus(INTERFACE_GPRS)==INTERFACE_NEED_SLEEP)
        {
            Sim1_CountToStepTo(COUNT_SIM_SLEEP,0);

        }
    }
}

uint8_t Sim_GetModeSecurity(void)
{
    return simModeSecurity;
}
uint8_t IsSimConnectedServer(void)
{
    return (simCount==COUNT_MQTT_COMUNICATION);
}

void Sim_RequireSendImmediate(void)
{
    simRequireSendImmediate=1;
}


/* [] END OF FILE */
