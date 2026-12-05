
#include "platform.h"
#include <cstdint>

#ifdef USE_TP

//#pragma GCC optimize("O3")

#include "tp_data_link_layer.h"
#include "address_table_object.h"
#include "bits.h"
#include "cemi_frame.h"
#include "device_object.h"
#include "logger.h"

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


// Timeouts
#define TPUART_EOP_TIMEOUT          pdMS_TO_TICKS(5)        // "lazy" EOP timeout
#define TPUART_CMD_TRANSMIT_TIMEOUT pdMS_TO_TICKS(3)        // command transmission timeout (until TC event)
#define L_DATA_CON_TIMEOUT          pdMS_TO_TICKS(500)
#define STATE_REQ_TIMEOUT			pdMS_TO_TICKS(10000)    // status query interval if there is no activity

#define TPUART_STATUS_REQ_INTERVAL  360U

void printFrame(TpFrame* tpframe)
{
    knxLogDebug<KNX_LOG_FRAME>("%s -> %s [%c%c%c%c%c%c%c%c] ",
    		 tpframe->humanSource().c_str(), tpframe->humanDestination().c_str(),
    		(tpframe->flags() & TP_FRAME_FLAG_INVALID)  ? 'I' : '_',	// Invalid
    		(tpframe->flags() & TP_FRAME_FLAG_EXTENDED) ? 'E' : '_',	// Extended
			(tpframe->flags() & TP_FRAME_FLAG_REPEATED) ? 'R' : '_',	// Repeat
			(tpframe->flags() & TP_FRAME_FLAG_ECHO)     ? 'T' : '_',	// Send by me
			(tpframe->flags() & TP_FRAME_FLAG_ADDRESSED)? 'D' : '_',	// Recv for me
			(tpframe->flags() & TP_FRAME_FLAG_ACK_NACK) ? 'N' : '_',	// ACK + NACK
			(tpframe->flags() & TP_FRAME_FLAG_ACK_BUSY) ? 'B' : '_',	// ACK + BUSY
			(tpframe->flags() & TP_FRAME_FLAG_ACK)      ? 'A' : '_');	// ACK
    knxLogHexDebug<KNX_LOG_FRAME>("( ", tpframe->data(), tpframe->size(), false);
    knxLogDebug<KNX_LOG_FRAME>(")");
}

/*----------------------------------------------------------------------------*/
TpDataLinkLayer::TpDataLinkLayer(DeviceObject& devObj,
        NetworkLayerEntity& netLayerEntity,
        Platform& platform,
        ITpDataLinkLayerCallbacks& cb)
    : DataLinkLayer(devObj, netLayerEntity, platform), _cb(cb)
{
	// TODO: Разместить буфер в области памяти, определяемой в platform_config.h
    _rxFrame = new TpFrame(254U + APDU_LPDU_DIFF);
}

TpDataLinkLayer::~TpDataLinkLayer()
{
    vQueueDelete(_hTpRxQueue);
    delete _rxFrame;
}

void TpDataLinkLayer::rtosInitialize()
{
	DataLinkLayer::rtosInitialize();
	_hTpRxQueue = xQueueCreate(16, sizeof(TpRxMsg_t));
	// Attach the TP RX queue to the port context so incoming bus data can be delivered to the data link layer.
    attachRxQueue(_hTpRxQueue);
}

/* DataLink Layer RX Loop */
[[noreturn]] void TpDataLinkLayer::RxLoop()
{
	uint8_t rxByte;

    /* Infinite loop */
    while (1)
    {
        if(!isConnected())
        {
            // Синхронизация с чипом (через драйвер), повторяем если не удалось.
            if(!reset())
            {
                // retry reset every 5 seconds
                ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5000));
                continue;    /* Infinite loop */
            }

            _rxLoopState = RX_IDLE;
            _txLoopState = TX_IDLE;

            clearTxQueue();
            clearRxQueue();
            clearTpRxQueue();
            resetStats();
        }

        // Processes incoming bytes one after another (if available)
        switch (_rxLoopState)
        {
        	case RX_IDLE:
                // starts frame transmission if a new is available
        		if (_txLoopState == TX_IDLE && uxQueueMessagesWaiting(_hTxQueue))
        		    xTaskNotifyGive(_hTxTask);  // unblock TX task
                
                // Ждем контрольный байт фрейма
                TpEvent event = ReceiveByte(&rxByte, portMAX_DELAY);
                switch (event)
                {
                    case ByteReceived:
                        // проверим контрольный байт и начинаем принимать фрейм если это L_DATA_IND
                        if ((rxByte & L_DATA_MASK) == L_DATA_STANDARD_IND || (rxByte & L_DATA_MASK) == L_DATA_EXTENDED_IND)
                        {
                            _rxFrame->reset();
                            _rxFrame->addByte(rxByte);
                            _rxLoopState = RX_FRAME;
                            // startEopTimer();
                            knxLogDebug<KNX_LOG_FRAME_EXT>("[rx] -> L_DATA_IND\n");
                        }
                        else if (rxByte == L_POLL_DATA_IND)
                        {
                            knxLogDebug<KNX_LOG_FRAME_EXT>("[rx] -> L_POLL_DATA_IND\n");
                        }
                        else
                        {
                            _rxUnkownControlCounter = +1U;
                            _rxLoopState = RX_WAIT_EOP;
                            // startEopTimer();
                            knxLogDebug<KNX_LOG_FRAME_EXT>("[rx] -> Unexpected CTRL: 0x%02X\n", rxByte);
                        }
                        continue;   /* Infinite loop */

                    case RxError:
                    	_rxLoopState = RX_WAIT_EOP;
                    	// startEopTimer();
                        continue;   /* Infinite loop */
                    case EndOfPacket:
                        continue;   /* Infinite loop */
                }   

            case RX_FRAME:
                uint8_t rxByte;
                if (ReceiveByte(&rxByte, TPUART_EOP_TIMEOUT) == ByteReceived)
                    processRxFrameByte(rxByte);
                else
                    _rxLoopState = RX_WAIT_EOP;

            case RX_WAIT_EOP:


                // ====================
                switch (msg.event)
                {
                    // control byte or single byte frame
                	case ByteReceived:
                    	if ((msg.rxByte & L_DATA_MASK) == L_DATA_STANDARD_IND || (msg.rxByte & L_DATA_MASK) == L_DATA_EXTENDED_IND)
                    	{
                    	
                    	}

                        else if ((msg.rxByte & U_STATE_IND) == U_STATE_IND)
                        	processStateIndication(msg.rxByte);

                        else if (msg.rxByte == U_RESET_IND)
                        {
                            _rxUnkownControlCounter =+ 1U;
                            _rxLoopState = RX_WAIT_EOP;
                            startEopTimer();
                            knxLogError<KNX_LOG_FRAME_EXT>("[rx] -> Unexpected U_RESET_IND\n");
                        }
                        else if ((msg.rxByte & L_ACKN_MASK) == L_ACKN_IND)
                        {
                            // Acknowledge services are only transmitted to the host in bus monitor mode.
                            _rxUnkownControlCounter =+ 1U;
                            _rxLoopState = RX_WAIT_EOP;
                            startEopTimer();
                            knxLogError<KNX_LOG_FRAME_EXT>("[rx] -> Unexpected L_ACKN_IND\n");
                        }
                        else if (msg.rxByte == L_POLL_DATA_IND)
                        {
                        	knxLogDebug<KNX_LOG_FRAME_EXT>("[rx] -> L_POLL_DATA_IND\n");
                        }
                        else
                        {
                            _rxUnkownControlCounter =+ 1U;
                            _rxLoopState = RX_WAIT_EOP;
                            startEopTimer();
                            knxLogDebug<KNX_LOG_FRAME_EXT>("[rx] -> Unexpected CTRL: 0x%02X\n", msg.rxByte);
                        }
                        continue;

                    case RxError:
                    	_rxLoopState = RX_WAIT_EOP;
                    	startEopTimer();
                        continue;
                    case LineBrake:
                        connectionLost();
                        continue;
                    case EndOfPacket:
                        continue;
                    case TxComplete:
                        continue;   // do nothing
                }
                break;

            case RX_FRAME:
                do {
                    if(xQueueReceive(_hTpRxQueue, &msg, TPUART_EOP_TIMEOUT) != pdTRUE)
                    { // Normally it should be EndOfPacket event
                    	_rxLoopState = RX_IDLE;
                        break;  // do{...}
                    }

                    switch (msg.event)
                    {
                        case ByteReceived:
                        	processRxFrameByte(msg.rxByte);
                            break;
                        case RxError:
                            _rxLoopState = RX_WAIT_EOP;
                            break;
                        case LineBrake:
                            connectionLost();
                            _rxLoopState = RX_IDLE;
                            break;
                        case EndOfPacket:
                            // we are not supposed to get EOP now, the telegram is incomplete
                            _rxLoopState = RX_IDLE;
                        	knxLogError<KNX_LOG_FRAME_EXT>("[rx] -> EOP inside the frame\n");
                            break;
                        case TxComplete:
                            break;
                    }
                } while (_rxLoopState == RX_FRAME);
                continue;   /* Infinite loop */

            case RX_WAIT_EOP:
                if(xQueueReceive(_hTpRxQueue, &msg, TPUART_EOP_TIMEOUT) != pdTRUE)
                { // Normally it should be EndOfPacket event
            		_rxLoopState = RX_IDLE;
                    continue;   /* Infinite loop */
                }

                switch (msg.event)
                {
                    case ByteReceived:
                        if (_txLoopState == TX_WAIT_CON && (msg.rxByte & L_DATA_CON_MASK) == L_DATA_CON)
                        	processTxFrameComplete(msg.rxByte & L_DATA_CON_SUCCESS);
                        continue;   // ignoring any other bytes
                    case RxError:
                        continue;
                    case LineBrake:
                        connectionLost();
                        continue;
                    case EndOfPacket:
                        _rxLoopState = RX_IDLE;
                        continue;
                    case TxComplete:
                        continue;
                }
                break;
        }
    } /* Infinite loop */
}

/* DataLink Layer TX Loop */
[[noreturn]] void TpDataLinkLayer::TxLoop()
{
    uint8_t txBuffer[(MaxApdulenght() + APDU_LPDU_DIFF) * 2] {};
    TickType_t txLoopTimeout = portMAX_DELAY;

    /* Infinite loop */
    while (1)
    {
        // block the task until there is a frame to send
        uint32_t result = ulTaskNotifyTake(pdTRUE, txLoopTimeout);

        if(!isConnected())
        {
            txLoopTimeout = portMAX_DELAY;
            continue;   /* Infinite loop */
        }

        if(result == pdFALSE)
        {
            if (_txLoopState == TX_IDLE)
            {
                txLoopTimeout = portMAX_DELAY;
                continue;	/* Infinite loop */
            }

            // normally it shouldn't happen
            processTxFrameComplete(false);
            _txLoopState = TX_IDLE;
            txLoopTimeout = portMAX_DELAY;
        }

        if (_rxLoopState != RX_IDLE || _txLoopState !=TX_IDLE)
            continue;   /* Infinite loop */

        if(xQueueReceive(_hTxQueue, &_txFrame, 0U) != pdTRUE)
            continue;   /* Infinite loop */

        uint8_t* txFrameData = _txFrame->data();
        uint16_t txFrameLength = _txFrame->fullSize();

        // only L_Data-Frame is accepted
        if ((txFrameData[0] & 0x53) != 0x10)
        {
            delete _txFrame;
            _txFrame = nullptr;
            txLoopTimeout = portMAX_DELAY;
            continue;   /* Infinite loop */
        }

        // fill the buffer...
        for (uint16_t byteCnt = 0; byteCnt < txFrameLength; byteCnt++)
        {
            if (byteCnt != txFrameLength - 1)
                txBuffer[byteCnt * 2] = U_L_DATA_START_CONT_REQ | (uint8_t) byteCnt;
            else
                txBuffer[byteCnt * 2] = U_L_DATA_END_REQ | (uint8_t) byteCnt;

            txBuffer[byteCnt * 2 + 1] = txFrameData[byteCnt];
        }

        // ...and start transmission
        _txLoopState  = TX_FRAME;
        txLoopTimeout = L_DATA_CON_TIMEOUT;
        writeChip(txBuffer, txFrameLength * 2);
        knxLogDebug<KNX_LOG_FRAME_EXT>("[TX] -> TX_FRAME\n");
    }
}

void TpDataLinkLayer::processRxFrameByte(uint8_t byte)
{
    if (!_monitoring)
    {
        // Accept the byte
        _rxFrame->addByte(byte);

        // We've just had the destination address type and payload length
        if (_rxFrame->size() == 7)
        {
            // BAU must check whether the frame is addressed and whether ack is required.
            TPAckType ack = _cb.isAckRequired(_rxFrame->destination(), _rxFrame->isGroupAddress());

            if (_forceAck || ack)
            {
                _rxFrame->addFlags(TP_FRAME_FLAG_ADDRESSED);

                // it could be an echo of the frame being transmitted
                if (_txLoopState == TX_IDLE)
                {
                    // set ACK flag ...
                    _rxFrame->addFlags(TP_FRAME_FLAG_ACK);
                    // ... and ACK
                    command(U_ACK_REQ | ack);
                }
            }
        }

        // if the frame is fully accepted
        if (_rxFrame->isFull())
            processRxFrameComplete();
    }
    else // if the bus monitor is active
    {
        /*
         * Acknowledge services are only transmitted to the host in bus monitor mode.
         * The short acknowledgment frame format consists of 15 bit times idle time followed by a single
         * character which is used to acknowledge an L_Data.req frame.
         */
        if(_rxFrame->isFull())
        {
            if(byte & L_ACKN_ACK_IND)
                _rxFrame->addFlags(TP_FRAME_FLAG_ACK);
            else if(byte & L_ACKN_BUSY_IND)
                _rxFrame->addFlags(TP_FRAME_FLAG_ACK_BUSY);
            else if(byte & L_ACKN_NACK_IND)
                _rxFrame->addFlags(TP_FRAME_FLAG_ACK_NACK);
            else
                _rxFrame->addFlags(TP_FRAME_FLAG_INVALID);

            processRxFrameComplete();
        }
        else
            _rxFrame->addByte(byte);
    }
}

/*
 * Processes _rxFrame and checks whether it is complete and valid (checksum).
 */
void TpDataLinkLayer::processRxFrameComplete()
{
    // If the frame is empty
    if (!_rxFrame->size())
        return;

    // the frame is complete and valid
    if (_rxFrame->isValid())
    {
        // if there is a tx frame it could be its echo
        if (_txFrame != nullptr)
        {
            // ignore repeat bit of the control byte when comparing
            if (!((_rxFrame->data(0) ^ _txFrame->data(0)) & ~0x20) && _rxFrame->destination() == _txFrame->destination() && _rxFrame->source() == _txFrame->source())
            {
                // The L_DATA.confirm service is transmitted to the host if an acknowledge was received or if the last
            	// repetition is transmitted and no acknowledge was received.
            	_rxFrame->addFlags(TP_FRAME_FLAG_ECHO);
                _txLoopState = TX_WAIT_CON;
            }
        }

        if (_rxFrame->flags() & TP_FRAME_FLAG_ADDRESSED)
            _rxProcessedFrameCounter =+ 1U;
        else
        	_rxIgnoredFrameCounter =+ 1U;   // ignore not addressed frame
    }
    else
    {
        _rxFrame->addFlags(TP_FRAME_FLAG_INVALID);
        _rxInvalidFrameCounter =+ 1U;
    }

    // some information
    if (_monitoring)
    {
    	knxLogTrace<KNX_LOG_FRAME>("Monitor:  ");
        printFrame(_rxFrame);
        knxLogTrace<KNX_LOG_FRAME>("\n");
    }
    else if (_rxFrame->flags() & TP_FRAME_FLAG_INVALID)
    {
    	knxLogTrace<KNX_LOG_FRAME>("\x1b[31m");	//ANSI_COLOR_RED
        printFrame(_rxFrame);
        knxLogTrace<KNX_LOG_FRAME>("\x1b[0m");	//ANSI_RESET_ALL
        knxLogTrace<KNX_LOG_FRAME>("\n");
    }
    else if (_rxFrame->flags() & TP_FRAME_FLAG_ADDRESSED)
    {
        knxLogDebug<KNX_LOG_FRAME>("Inbound:  ");
        printFrame(_rxFrame);
        knxLogDebug<KNX_LOG_FRAME>("\n");

        // process addressed inbounds frame
        if (!(_rxFrame->flags() & TP_FRAME_FLAG_ECHO))
            processRxFrameReceived();
    }

    _rxLoopState = RX_WAIT_EOP;
}

void TpDataLinkLayer::requestState()
{
	// check only when idle
    if (!(_rxLoopState == RX_IDLE || _txLoopState == TX_IDLE))
		return;

    // Question status on - if monitoring inactive
    if (!_monitoring)
    {
        // If the chip does not respond, re-synchronise.
        if(_stateRequestCount < 5)
        {
            _stateRequestCount++;
            command(U_STATE_REQ);
        }
        else
            connectionLost();
    }
}

void TpDataLinkLayer::forceAck(bool state)
{
    _forceAck = true;
}

void TpDataLinkLayer::enabled(bool value)
{
    if (!isConnected() && value)
    {
        initialize();
        xTaskNotifyGive(_hRxTask);  // unblock RxLoop
    }

    // FIXME: вызов stop находится в цикле BAU,
    // нужно определить, в какой задаче осуществляется управление
    if(!value)
    {
        stop(!value);
    }
}

void TpDataLinkLayer::stop(bool state)
{
    (void)state;
}

/* If the host controller is temporarily not able to receive telegrams from the bus (e.g. due to no code
 * execution during flash erase), the TP-UART should reject frames from the bus with BUSY acknowledges.
 * The service activates the BUSY mode in the TP-UART for a fix period of 700 ms (+/-10ms). This means
 * that all addressed telegrams (TP-UART has internally the "addressed" bit set) are acknowledged with Busy.
 * All received telegrams are sent byte by byte from the TP-UART to the host as before. If the host confirms
 * a frame with the U_Ackinfo service (ACK, NACK or BUSY) the BusyMode will be deactivated. After reset
 * the BusyMode will be also deactivated.
 *
 * Note: physical addressed frames which do not correspond with the TP-UART address will never be acknowledged
 * with BUSY!
 */
void TpDataLinkLayer::requestBusy(bool state)
{
    if(!isConnected() || _monitoring)
        return;

    if (state && !_busy)
        command(U_ACTIVATE_BUSY);   // FixMe: Provide for _busy reset after 700 ms
    else if (!state && _busy)
        command(U_RESET_BUSY);

    _busy = state;
}

void TpDataLinkLayer::monitor()
{
    if (!isConnected() || _monitoring)
        return;

    // println("busmonitor");
    _monitoring = true;
    command(U_BUSMON_REQ);
    resetStats();
}

void TpDataLinkLayer::processStateIndication(uint8_t indication)
{
    // reset request counter
    _stateRequestCount = 0;

    if(indication & (U_STATE_IND_SC | U_STATE_IND_RE | U_STATE_IND_TE | U_STATE_IND_PE | U_STATE_IND_TW))
	{
	    if (indication & U_STATE_IND_SC)       	//slave collision
	    	knxLogDebug<KNX_LOG_LL>("[TP] -> slave collision\n");
	    if (indication & U_STATE_IND_RE)       	//receive error  (Checksum, Parity or Biterror)
	    	knxLogDebug<KNX_LOG_LL>("[TP] -> receive error\n");
	    if (indication & U_STATE_IND_TE)        //transmit error (send 0 receive 1)
	    	knxLogDebug<KNX_LOG_LL>("[TP] -> transmit error\n");
	    if (indication & U_STATE_IND_PE)        //protocol error (e.g. illegal control byte)
	    	knxLogDebug<KNX_LOG_LL>("[TP] -> protocol error\n");
	    if (indication & U_STATE_IND_TW)        //temperature warning
	    	knxLogDebug<KNX_LOG_LL>("[TP] -> chip temperature warning\n");
	}
}

void TpDataLinkLayer::processRxFrameReceived()
{
    uint8_t* cemiData = _rxFrame->cemiData();

	if (cemiData == nullptr)
        return;

	cemiData[0] = L_data_ind;

    if(xQueueSendToBack(_hRxQueue, &cemiData, 0U) != pdPASS)
        delete[] cemiData;

}

void TpDataLinkLayer::processTxFrameComplete(bool success)
{
	assert(_txFrame);	//_txFrame must be valid

	uint8_t* cemiData = _txFrame->cemiData();
	delete _txFrame;
	_txFrame = nullptr;

	if (cemiData == nullptr)
        return;

    cemiData[0] = L_data_con;								// CEMI message code for confirmation
    cemiData[CEMI_HEADER_SIZE + cemiData[1]] = (cemiData[CEMI_HEADER_SIZE + cemiData[1]] & ~ConfirmError)
    		| (success ? ConfirmNoError : ConfirmError);	// Sets flag of the CEMI control field

    if(xQueueSendToBack(_hRxQueue, &cemiData, 0U) != pdPASS)
        delete[] cemiData;

    _txLoopState = TX_IDLE;
    _txProcessdFrameCounter =+ 1U;
}


bool TpDataLinkLayer::sendFrame(CemiFrame& cemiFrame)
{
	_txFrameCounter =+ 1U;

    if ((!isConnected()) || _monitoring || (cemiFrame.apdu().length() > MaxApdulenght()))
    {
    	cemiFrame.confirm(ConfirmError);
        dataConReceived(cemiFrame);
        return false;
    }

    TpFrame* tpFrame = new TpFrame(cemiFrame);

    if (tpFrame == nullptr || tpFrame->data() == nullptr)
    {
    	cemiFrame.confirm(ConfirmError);
        dataConReceived(cemiFrame);
        return false;
    }

    // put message into the tx queue
    if(xQueueSendToBack(_hTxQueue, &tpFrame, 0U) != pdPASS)
    { // tx queue is full
    	delete tpFrame;
        cemiFrame.confirm(ConfirmError);
        dataConReceived(cemiFrame);
        return false;
    }

    xTaskNotifyGive(_hTxTask);  // inform TX task about the new frame

    return true;
}

inline void TpDataLinkLayer::clearTpRxQueue()
{
    xQueueReset(_hTpRxQueue);
}

void TpDataLinkLayer::clearTxQueue()
{
    if(_txFrame)
    {
        delete _txFrame;
        _txFrame = nullptr;
    }

    while(xQueueReceive(_hTxQueue, &_txFrame, 0U) == pdTRUE)
    {
        delete _txFrame;
        _txFrame = nullptr;
    }

}

void TpDataLinkLayer::clearRxQueue()
{
	uint8_t* cemiData;

	while(xQueueReceive(_hRxQueue, &cemiData, 0U) == pdTRUE)
    	delete[] cemiData;
}

/* Statistics */
void TpDataLinkLayer::resetStats()
{
    _rxProcessedFrameCounter = 0;
    _rxIgnoredFrameCounter = 0;
    _rxInvalidFrameCounter = 0;
    _rxInvalidFrameCounter = 0;
    _rxUnkownControlCounter = 0;
    _txFrameCounter = 0;
    _txProcessdFrameCounter = 0;
}

/* Returns the number of frames that could not be processed */
inline uint32_t TpDataLinkLayer::getRxInvalidFrameCounter()
{
    return _rxInvalidFrameCounter;
}

/* Returns the number of frames that are valid and intended for the device */
inline uint32_t TpDataLinkLayer::getRxProcessdFrameCounter()
{
    return _rxProcessedFrameCounter;
}

/* Returns the number of frames that are valid but not intended for the device */
inline uint32_t TpDataLinkLayer::getRxIgnoredFrameCounter()
{
    return _rxIgnoredFrameCounter;
}

/* Returns the number of control bytes counted that were not recognized */
inline uint32_t TpDataLinkLayer::getRxUnknownControlCounter()
{
    return _rxUnkownControlCounter;
}

/* Returns the number of frames sent */
inline uint32_t TpDataLinkLayer::getTxFrameCounter()
{
    return _txFrameCounter;
}

/* Returns the number of frames sent */
inline uint32_t TpDataLinkLayer::getTxProcessedFrameCounter()
{
    return _txProcessdFrameCounter;
}

inline bool TpDataLinkLayer::isBusy()
{
    return _busy;
}

inline bool TpDataLinkLayer::isMonitoring()
{
    return _monitoring;
}

#endif /* USE_TP */ 
