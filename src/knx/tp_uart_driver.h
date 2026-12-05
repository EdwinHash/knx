#pragma once

#include "tp_data_link_layer.h"
#include "platform.h"

#if defined(USE_TP) && defined(TP_TRANSCEIVER_TPUART)

/** Siemens TP-UART chip driver and TP data link specialization. */
class TpUartDriver final : public TpDataLinkLayer
{
public:
    TpUartDriver(DeviceObject& devObj, NetworkLayerEntity& netLayerEntity,
                 Platform& platform, ITpDataLinkLayerCallbacks& cb, TpCommUartCtx_t& uartCtx);
    uint16_t MaxApdulenght() const override
        { return 55U; }
    bool reset() override;
    TpEvent ReceiveByte(uint8_t* rxByte, TickType_t timeout) override;

private:
    bool isConnected() const override
        { return _connected; }
        
    void command(uint8_t cmd);
    void command(uint8_t cmd, uint8_t val1);
    void command(uint8_t cmd, uint8_t val1, uint8_t val2);
    void command(uint8_t cmd, uint8_t val1, uint8_t val2, uint8_t val3);

    void initialize() override;
    void connectionLost() override
        { _connected = false; }
    void requestConfig();
    void startEopTimer() override;
    void attachRxQueue(QueueHandle_t queue) override;
    void stop(bool state) override;

    void writeChip(const uint8_t* data, uint16_t length) override;

    Platform& _platform;
    TpCommUartCtx_t& _uartCtx;
    volatile bool _initialized = false;
    volatile bool _connected = false;
};

#endif
