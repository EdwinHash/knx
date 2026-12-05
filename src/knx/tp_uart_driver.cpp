#include "tp_uart_driver.h"

#if defined(USE_TP) && defined(TP_TRANSCEIVER_TPUART)

/* chip commands -------------------------------------------------------------*/
// services Host -> Controller :
// internal commands
#define U_RESET_REQ				0x01
#define U_STATE_REQ				0x02
#define U_BUSMON_REQ 			0x05	    // U_ACTIVATE_BUSMON
#define U_PRODUCT_ID_REQ        0x20
#define U_ACTIVATE_BUSY    		0x21	    // U_SET_BUSY_REQ  0x03
#define U_RESET_BUSY       		0x22	    // U_QUIT_BUSY_REQ 0x04
#define U_MXRSTCNT        		0x24	    // Set repetition service
#define U_ACTIVATE_CRC      	0x25
#define U_SET_ADDRESS           0x28
#define U_ACK_REQ              	0x10        // + Nack, Busy, Addressed
#define U_ACK_REQ_ADDR          1U << 0
#define U_ACK_REQ_BUSY          1U << 1
#define U_ACK_REQ_NACK          1U << 2
// knx data transmit commands
#define U_L_DATA_START_CONT_REQ 0x80
#define U_L_DATA_END_REQ        0x40
#define U_POLLING_STATE         0xE0

// services to host controller
// DLL services (device is transparent)
#define L_DATA_STANDARD_IND     0x90
#define L_DATA_EXTENDED_IND     0x10
#define L_DATA_MASK			    0xD3
#define L_POLL_DATA_IND		    0xF0
// acknowledge services
#define L_ACKN_IND              0x00
#define L_ACKN_MASK             0x33
#define L_ACKN_ACK_IND          0xCC
#define L_ACKN_NACK_IND	        0x0C
#define L_ACKN_BUSY_IND 	    0xC0
#define L_DATA_CON 			    0x0B
#define L_DATA_CON_MASK 	    0x7F
#define L_DATA_CON_SUCCESS      0x80	    //SUCCESS
// control services
#define U_RESET_IND             0x03
#define U_STATE_IND 		    0x07		//U_STATE_MASK
// U_STATE_IND masks
#define U_STATE_IND_SC          0x80        //slave collision
#define U_STATE_IND_RE          0x40        //receive error
#define U_STATE_IND_TE          0x20        //transmit error
#define U_STATE_IND_PE          0x10        //protocol error
#define U_STATE_IND_TW          0x08        //temperature warning

#define U_PRODUCT_ID            0x40        //ignore revision number
#define U_PRODUCT_ID_MASK       0xE0

// Timeouts
#define TPUART_LB_TIMEOUT           pdMS_TO_TICKS(5)        // actually less than 1ms
#define TPUART_RESET_IND_TIMEOUT    pdMS_TO_TICKS(10)       // in fact it is 5.42ms or less than 200ms in case of power on
#define TPUART_EOP_TIMEOUT          pdMS_TO_TICKS(5)        // "lazy" EOP timeout
#define TPUART_CMD_TRANSMIT_TIMEOUT pdMS_TO_TICKS(3)        // command transmission timeout (until TC event)
#define L_DATA_CON_TIMEOUT          pdMS_TO_TICKS(500)
#define STATE_REQ_TIMEOUT			pdMS_TO_TICKS(10000)    // status query interval if there is no activity

#define TPUART_STATUS_REQ_INTERVAL  360U

bool TpUartDriver::reset()
{
    TpRxMsg_t msg;
    BaseType_t result;

    if (!_initialized)
    {
        _platform.setupUart(&_uartCtx);
        _initialized = true;
    }
    
    _connected  = false;
    _monitoring = false;
    _busy = false;
 
    
    command(U_RESET_REQ);

    result = xQueueReceive(_hTpRxQueue, &msg, TPUART_LB_TIMEOUT);

    if((result != pdTRUE) || (msg.event != LineBrake))
        return false;

    result = xQueueReceive(_hTpRxQueue, &msg, TPUART_RESET_IND_TIMEOUT);

    if((result != pdTRUE) || (msg.event != ByteReceived) || (msg.rxByte != U_RESET_IND))
        return false;

    knxLogTrace<KNX_LOG_LL>("[rx] -> U_RESET_IND\n");
    _connected = true;
    requestConfig();

    return true;
}

TpUartDriver::TpUartDriver(DeviceObject& devObj, NetworkLayerEntity& netLayerEntity,
        Platform& platform, ITpDataLinkLayerCallbacks& cb, TpCommUartCtx_t& context)
    : TpDataLinkLayer(devObj, netLayerEntity, platform, cb), _platform(platform), _uartCtx(context)
{
}

// ждем начала фрейма, драйвер может запросить состояние соединения...
// драйвер должен синхронизироваться и передать первый байт фрейма
// служебные сообщения драйвер должен обработать сам.
TpEvent TpUartDriver::ReceiveByte(uint8_t* rxByte, TickType_t timeout)
{
    TpRxMsg_t msg;
    while (xQueueReceive(_hTpRxQueue, &msg, timeout) == pdTRUE)
    {
        switch (msg.event)
        {
            case ByteReceived:
                if (rxByte != nullptr)
                    *rxByte = msg.rxByte;
                return ByteReceived;
            case RxError:
                return RxError;
            case EndOfPacket:
                return EndOfPacket;
            case LineBrake:
                connectionLost();
                return RxError;
            case TxComplete:
                break;
        }
    }

    if (timeout == STATE_REQ_TIMEOUT)
        requestState();
    return EndOfPacket;
}

void TpUartDriver::command(uint8_t cmd)
{
    writeChip(&cmd, 1);
}

void TpUartDriver::command(uint8_t cmd, uint8_t val1)
{
    const uint8_t buffer[] {cmd, val1};
    writeChip(buffer, sizeof(buffer));
}

void TpUartDriver::command(uint8_t cmd, uint8_t val1, uint8_t val2)
{
    const uint8_t buffer[] {cmd, val1, val2};
    writeChip(buffer, sizeof(buffer));
}

void TpUartDriver::command(uint8_t cmd, uint8_t val1, uint8_t val2, uint8_t val3)
{
    const uint8_t buffer[] {cmd, val1, val2, val3};
    writeChip(buffer, sizeof(buffer));
}

void TpUartDriver::requestConfig()
{
    TpRxMsg_t msg;

    // Set Individual address. This allows to activate address evaluation by the TP-UART
    uint16_t indAddr = _deviceObject.individualAddress();

    if (indAddr != 0xFFFF && indAddr != 0x0000)
    {
        command(U_SET_ADDRESS, highByte(indAddr), lowByte(indAddr));
        // waiting for a command transmission
        if((xQueueReceive(_hTpRxQueue, &msg, TPUART_CMD_TRANSMIT_TIMEOUT) == pdTRUE) && msg.event == TxComplete)
        	knxLogTrace<KNX_LOG_LL>("[TP] -> Individual address set: %d.%d.%d\n", (highByte(indAddr) >> 4),
        	                               highByte(indAddr) & 0x0F, lowByte(indAddr));
    }
    else
        return;

    uint8_t value = 0U;
    Property *prop = _deviceObject.property(PID_MAX_RETRY_COUNT);
    prop->read(value);

    if (value)
    {
        value = ((value & 0x70) << 1) | (value & 0x07);     // adjust for TP-UART
        command(U_MXRSTCNT, value);
        // waiting for a command transmission
        if((xQueueReceive(_hTpRxQueue, &msg, TPUART_CMD_TRANSMIT_TIMEOUT) == pdTRUE) && msg.event == TxComplete)
            knxLogTrace<KNX_LOG_LL>("[TP] -> Maximum repetition set: Busy = %d, Nack = %d\n",
                                           (value & 0xF0) >> 5, value & 0x0F);
    }
}

void TpUartDriver::initialize()
{
    if (_initialized)
        return;

    _initialized = false;

    uint8_t saveCheckAttempts = 20U;    // Test the bus state for up to 1 second.

    // After bus power-up or restoration, wait until SAVE goes high.
    while (saveCheckAttempts-- && !_platform.getTpChipSave())
        vTaskDelay(pdMS_TO_TICKS(50));

    if (!_platform.getTpChipSave())
    {
        // The MCU is powered from another source, not from the bus.
        _initialized = false;
        return;
    }

    _platform.setupUart(&_uartCtx);
    _initialized = true;
}

void TpUartDriver::startEopTimer()
{
    _platform.startEopTimer(_uartCtx.UARTx);
}

void TpUartDriver::stop(bool state)
{
    if (state)
    {
        _platform.closeUart(KNX_TP_UART);
        _initialized = false;
        _connected = false;
    }
}

void TpUartDriver::attachRxQueue(QueueHandle_t queue)
{
    _uartCtx.hRxQueue = queue;
}

void TpUartDriver::writeChip(const uint8_t* data, uint16_t length)
{
    if (data != nullptr && length != 0)
        _platform.writeUart(_uartCtx.UARTx, data, length);
}

#endif
