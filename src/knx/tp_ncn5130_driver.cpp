#include "tp_ncn5130_driver.h"

#if defined(USE_TP) && defined(TP_TRANSCEIVER_NCN5130)

TpNcn5130Driver::TpNcn5130Driver(DeviceObject& devObj, NetworkLayerEntity& netLayerEntity,
        Platform& platform, ITpDataLinkLayerCallbacks& cb, TpCommUartCtx_t& context)
    : TpDataLinkLayer(devObj, netLayerEntity, platform, cb), _platform(platform), _context(context)
{
}

void TpNcn5130Driver::command(uint8_t cmd)
{
    writeChip(&cmd, 1);
}

void TpNcn5130Driver::command(uint8_t cmd, uint8_t val1)
{
    const uint8_t buffer[] {cmd, val1};
    writeChip(buffer, sizeof(buffer));
}

void TpNcn5130Driver::command(uint8_t cmd, uint8_t val1, uint8_t val2)
{
    const uint8_t buffer[] {cmd, val1, val2};
    writeChip(buffer, sizeof(buffer));
}

void TpNcn5130Driver::command(uint8_t cmd, uint8_t val1, uint8_t val2, uint8_t val3)
{
    const uint8_t buffer[] {cmd, val1, val2, val3};
    writeChip(buffer, sizeof(buffer));
}

void TpNcn5130Driver::initialize()
{
    setConnected(false);

    uint8_t saveCheckAttempts = 20U;
    while (saveCheckAttempts-- && !_platform.getTpChipSave())
        vTaskDelay(pdMS_TO_TICKS(50));

    if (!_platform.getTpChipSave())
    {
        setInitializationState(false);
        return;
    }

    _platform.setupUart(&_context);
    setInitializationState(true);
}

void TpNcn5130Driver::startEopTimer()
{
    _platform.startEopTimer(_context.UARTx);
}

void TpNcn5130Driver::stop(bool state)
{
    if (state && !_stopped)
        _platform.writeUart(U_STOP_MODE_REQ);
    else if (!state && _stopped)
        _platform.writeUart(U_EXIT_STOP_MODE_REQ);
}

void TpNcn5130Driver::attachRxQueue(QueueHandle_t queue)
{
    _context.hRxQueue = queue;
}

void TpNcn5130Driver::writeChip(const uint8_t* data, uint16_t length)
{
    if (data != nullptr && length != 0)
        _platform.writeUart(KNX_TP_UART, data, length);
}

#endif
