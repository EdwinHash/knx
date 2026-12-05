#pragma once

#include "platform_config.h"

#ifdef USE_TP

#include "data_link_layer.h"
#include "tp_frame.h"
#include <stdint.h>

// TP event types
typedef enum {
    ByteReceived = 0,       // a byte has been received from the bus
    RxError,                // an error has occurred during reception
    EndOfPacket,            // the end of a packet has been reached
} TpEvent;

// RX loop states
typedef enum {
    RX_IDLE,				// the system waits for a new control command
    RX_FRAME,				// all bytes are treated as a frame part
    RX_WAIT_EOP,
} RxLoopState;

// TX loop states
typedef enum {
    TX_IDLE,               // Idle, no transmission
    TX_FRAME,              // Frame is loading to TP-UART
    TX_WAIT_CON,           // Telegram transmitted, waiting ACK/NACK
} TxLoopState;

void printFrame(TpFrame* tpframe);

class ITpDataLinkLayerCallbacks
{
    public:
        virtual ~ITpDataLinkLayerCallbacks() = default;
        virtual TPAckType isAckRequired(uint16_t address, bool isGrpAddr) = 0;
};

class TpDataLinkLayer : public DataLinkLayer
{
    friend class TpUartDriver;
        using DataLinkLayer::_deviceObject;
        using DataLinkLayer::_platform;

    public:
        TpDataLinkLayer(DeviceObject& devObj, NetworkLayerEntity& netLayerEntity,
                        Platform& platform, ITpDataLinkLayerCallbacks& cb);
		virtual ~TpDataLinkLayer();
        void rtosInitialize() final;

        void enabled(bool value) final;
        bool enabled() const final;
        DptMedium mediumType() const final { return DptMedium::KNX_TP1; }
        virtual uint16_t MaxApdulenght() const = 0;

        void monitor();
        virtual void stop(bool state);
        void requestBusy(bool state);
        void forceAck(bool state);
        void setFrameRepetition(uint8_t nack, uint8_t busy) __attribute__((error("Use property instead!")));    // FixMe:
        bool isMonitoring();
        bool isBusy();
        uint32_t getRxInvalidFrameCounter();
        uint32_t getRxProcessdFrameCounter();
        uint32_t getRxIgnoredFrameCounter();
        uint32_t getRxUnknownControlCounter();
        uint32_t getTxFrameCounter();
        uint32_t getTxProcessedFrameCounter();

    private:
        [[noreturn]] void RxLoop();
        [[noreturn]] void TxLoop();
        QueueHandle_t _hTpRxQueue = nullptr;    // bus RX queue

        volatile bool _monitoring  = false;
        volatile bool _busy        = false;

        volatile RxLoopState _rxLoopState;
        volatile TxLoopState _txLoopState;

        TpFrame* _txFrame = nullptr;
        TpFrame* _rxFrame = nullptr;

        // Statistic counters
        volatile uint32_t _rxProcessedFrameCounter = 0;
        volatile uint32_t _rxInvalidFrameCounter = 0;
        volatile uint32_t _rxIgnoredFrameCounter = 0;
        volatile uint32_t _rxUnkownControlCounter = 0;
        volatile uint32_t _txFrameCounter = 0;
        volatile uint32_t _txProcessdFrameCounter = 0;

        volatile bool _forceAck = false;
        uint8_t _stateRequestCount = 0;     // Counts unresponsive state requests

        virtual void initialize() = 0;
        virtual void startEopTimer() = 0;   // драйвер должен сообщить о 
        virtual bool reset() = 0;
        virtual void connectionLost() = 0;
        void requestState();
        virtual TpEvent ReceiveByte(uint8_t* rxByte, TickType_t timeout) = 0;

        inline void processRxFrameByte(uint8_t byte);
        void processRxFrameComplete();
        void processRxFrameReceived();
        void processTxFrameComplete(bool success);
        void processStateIndication(uint8_t indication);
        bool sendFrame(CemiFrame& frame);

    protected:
        virtual bool isConnected() const = 0;
        void clearTxQueue();
        void clearRxQueue();
        void clearTpRxQueue();
        void resetStats();

        virtual void attachRxQueue(QueueHandle_t queue) = 0;
        
        virtual void writeChip(const uint8_t* data, uint16_t length) = 0;

    private:
        ITpDataLinkLayerCallbacks&  _cb;
};

using TpDataLinkLayerFactory = TpDataLinkLayer* (*)(DeviceObject&, NetworkLayerEntity&,
        Platform&, ITpDataLinkLayerCallbacks&, void*);

#endif /* USE_TP */
