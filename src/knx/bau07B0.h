#pragma once

#include "config.h"
#if MASK_VERSION == 0x07B0

#include "bau_systemB_device.h"
#include "tp_data_link_layer.h"
#include "cemi_server.h"
#include "cemi_server_object.h"

class Bau07B0 : public BauSystemBDevice, public ITpDataLinkLayerCallbacks, public DataLinkLayerCallbacks
{
    public:
        Bau07B0(Platform& platform, TpDataLinkLayerFactory tpLayerFactory, void* tpContext);
        ~Bau07B0() override;
        virtual void rtosInitialize();
        void loop() override;
        bool enabled() override;
        void enabled(bool value) override;

        TpDataLinkLayer* getDataLinkLayer();
    protected:
        InterfaceObject* getInterfaceObject(uint8_t idx);
        InterfaceObject* getInterfaceObject(ObjectType objectType, uint16_t objectInstance);

        // For TP1 only
        TPAckType isAckRequired(uint16_t address, bool isGrpAddr) override;
        bool isTxQueueFull() override;

    private:
        TpDataLinkLayer* _dlLayer = nullptr;
#ifdef USE_CEMI_SERVER
        CemiServer _cemiServer;
        CemiServerObject _cemiServerObject;
#endif
};
#endif
