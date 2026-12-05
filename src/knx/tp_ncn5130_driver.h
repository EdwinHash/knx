#pragma once

#include "tp_data_link_layer.h"

#if defined(USE_TP) && defined(TP_TRANSCEIVER_NCN5130)

/** ON Semiconductor NCN5130 chip driver and TP data link specialization. */
class TpNcn5130Driver final : public TpDataLinkLayer
{
public:
    TpNcn5130Driver(DeviceObject& devObj, NetworkLayerEntity& netLayerEntity,
                    Platform& platform, ITpDataLinkLayerCallbacks& cb, TpCommUartCtx_t& context);
    uint16_t MaxApdulenght() const override { return 254U; }

private:
    void command(uint8_t cmd) override;
    void command(uint8_t cmd, uint8_t val1) override;
    void command(uint8_t cmd, uint8_t val1, uint8_t val2) override;
    void command(uint8_t cmd, uint8_t val1, uint8_t val2, uint8_t val3) override;

    void initialize() override;
    void startEopTimer() override;
    void stop(bool state) override;
    void attachRxQueue(QueueHandle_t queue) override;
    void writeChip(const uint8_t* data, uint16_t length) override;

    Platform& _platform;
    TpCommUartCtx_t& _context;
};

#endif
