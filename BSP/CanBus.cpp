/**
 * @file CanBus.cpp
 * @author lxlx (1729649497@qq.com)
 * @brief 
 * @version 0.1
 * @date 2026-09-28
 * 
 * @copyright Copyright (c) 2026
 * 
 */

#include "Canbus.hpp"
#include "main.h"
#include "fdcan.h"
#include <cstdint>

// Ozone: inspect CAN traffic before device matching. No logging in the ISR.
struct CanRxStats {
    uint32_t count, last_ms, max_gap_ms, bad_frame_count;
};

struct CanDebug {
    uint32_t rx_fifo0_count, rx_fifo1_count, last_std_id;
    CanRxStats id_201, id_202, id_203, id_204, id_205;
    uint32_t tx_queue_full, tx_hal_fail, tx_200_queued, tx_1ff_queued, bus_off_count;
};
volatile CanDebug can1_debug{};
volatile CanDebug can2_debug{};
volatile CanDebug can3_debug{};

namespace {

volatile CanDebug *debugFor(FDCAN_HandleTypeDef *bus){
    if(bus == &hfdcan1) return &can1_debug;
    if(bus == &hfdcan2) return &can2_debug;
    if(bus == &hfdcan3) return &can3_debug;
    return nullptr;
}

void recordCanRx(volatile CanDebug &debug, uint32_t fifo, const FDCAN_RxHeaderTypeDef &header){
    auto &count = fifo == FDCAN_RX_FIFO1 ? debug.rx_fifo1_count : debug.rx_fifo0_count;
    count = count + 1U;
    if(header.IdType != FDCAN_STANDARD_ID) return;
    debug.last_std_id = header.Identifier;
    volatile CanRxStats *entry;
    switch(header.Identifier){
        case 0x201U: entry = &debug.id_201; break;
        case 0x202U: entry = &debug.id_202; break;
        case 0x203U: entry = &debug.id_203; break;
        case 0x204U: entry = &debug.id_204; break;
        case 0x205U: entry = &debug.id_205; break;
        default: return;
    }
    auto &stats = *entry;
    if(header.RxFrameType != FDCAN_DATA_FRAME || header.DataLength != FDCAN_DLC_BYTES_8){
        stats.bad_frame_count = stats.bad_frame_count + 1U;
        return;
    }
    const uint32_t now = HAL_GetTick();
    const uint32_t gap = now - stats.last_ms;
    if(stats.count != 0U && gap > stats.max_gap_ms) stats.max_gap_ms = gap;
    stats.last_ms = now;
    stats.count = stats.count + 1U;
}

uint8_t dlcToByte(uint32_t dlc){
    switch (dlc) {
        case FDCAN_DLC_BYTES_0 : return 0;        
        case FDCAN_DLC_BYTES_1 : return 1;
        case FDCAN_DLC_BYTES_2 : return 2;
        case FDCAN_DLC_BYTES_3 : return 3;
        case FDCAN_DLC_BYTES_4 : return 4;
        case FDCAN_DLC_BYTES_5 : return 5;
        case FDCAN_DLC_BYTES_6 : return 6;
        case FDCAN_DLC_BYTES_7 : return 7;        
        case FDCAN_DLC_BYTES_8 : 
        default : return 8;
    }
}

int8_t busIndexFromHandle(FDCAN_HandleTypeDef *hfdcan){
    if(hfdcan == &hfdcan1) return 0;
    if(hfdcan == &hfdcan2) return 1;
    if(hfdcan == &hfdcan3) return 2;
    return -1;
}

}

CanBus* CanBus::map_[FDCAN_BUS_CNT] = {nullptr, nullptr, nullptr};

void canFilterInit(FDCAN_HandleTypeDef *hcan, uint32_t idType,
                   uint32_t id, uint32_t maskId, uint32_t fifo, uint32_t filterIndex){
    FDCAN_FilterTypeDef sFilterConfig = {0};
    
    sFilterConfig.FilterConfig = fifo;
    sFilterConfig.FilterID1 = id;
    sFilterConfig.FilterID2 = maskId;
    sFilterConfig.FilterIndex = filterIndex;
    sFilterConfig.FilterType = FDCAN_FILTER_MASK;
    sFilterConfig.IdType = idType;
    sFilterConfig.IsCalibrationMsg = 0;
    sFilterConfig.RxBufferIndex = 0; 

    if(HAL_FDCAN_ConfigFilter(hcan, &sFilterConfig) != HAL_OK){
        Error_Handler();
    }
    
    if(HAL_FDCAN_ConfigGlobalFilter(hcan, FDCAN_REJECT, FDCAN_REJECT, 
                                 FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE)
                                 != HAL_OK){
        Error_Handler();
    }

}

void bspCanInit(FDCAN_HandleTypeDef *hcan){
    if(HAL_FDCAN_ActivateNotification(hcan, 
                                      FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
                                      FDCAN_IT_RX_FIFO1_NEW_MESSAGE |
                                      FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE |
                                      FDCAN_IT_TX_FIFO_EMPTY,
                                      0) != HAL_OK){
        Error_Handler();
    }


    if(HAL_FDCAN_Start(hcan) != HAL_OK){
        Error_Handler();
    }

}

CanBus *CanBus::instanceByIndex(uint8_t idx){
    if(idx >= FDCAN_BUS_CNT) return nullptr;
    return map_[idx];
}

CanBus::CanError CanBus::init(void){
    const int8_t idx = busIndexFromHandle(&impl_);
    if(idx < 0){
        return CanError::ERROR;
    }
    map_[idx] = this;
    for(uint8_t i = 0; i < kMaxDevice; ++i){
        device_[i] = nullptr;
    }
    
    return CanError::OK;
}

CanBus::CanError CanBus::registerDevice(CanDevice *device){
    if(device == nullptr) return CanError::ERROR;

    for(uint8_t i = 0; i < kMaxDevice; ++i){
        if(device_[i] == device){
            return CanError::OK;
        }
    }

    for(uint8_t i = 0; i < kMaxDevice; ++i){
        if(device_[i] == nullptr){
            device_[i] = device;
            return CanError::OK;
        }
    }

    return CanError::DEVICEFULL;

}

CanBus::CanError CanBus::addCanMsg(const ClassicPack &pack){
    CanError result = CanError::OK;
    
    if(tx_queue_.TryPush(pack) != Algorithm::QueueError::OK){
        if(auto *debug = debugFor(&impl_)) debug->tx_queue_full = debug->tx_queue_full + 1U;
        return result = CanError::ERROR;
    }

    txService();
    return result;
}

void CanBus::processRxInterrupt(uint32_t fifo){
    FDCAN_RxHeaderTypeDef rx_header = {0};
    uint8_t data[8] = {0};

    while(HAL_FDCAN_GetRxFifoFillLevel(&impl_, fifo) > 0U){
        if(HAL_FDCAN_GetRxMessage(&impl_, fifo, &rx_header, data) != HAL_OK){
            break;
        }

        if(auto *debug = debugFor(&impl_)) recordCanRx(*debug, fifo, rx_header);
        const uint8_t len = dlcToByte(rx_header.DataLength);
        for(uint8_t i = 0; i < kMaxDevice; ++i){
            if(device_[i] == nullptr) continue;

            if(device_[i]->matchRx(rx_header)){
                device_[i]->markRx();
                device_[i]->onRx(data, len);
            }
        }
    }

}

void CanBus::txService(){
    if(tx_lock_.exchange(1, std::memory_order_acq_rel) != 0){
        tx_pend_.store(1, std::memory_order_release);
        return;
    }
    do{
        tx_pend_.store(0, std::memory_order_release);

        while (HAL_FDCAN_GetTxFifoFreeLevel(&impl_) > 0U) {
            CanBus::ClassicPack pakcet = {0};
            if(tx_queue_.TryPop(pakcet) != Algorithm::QueueError::OK){
                break;
            }

            FDCAN_TxHeaderTypeDef tx_header = {0};
            tx_header.Identifier = pakcet.id;
            tx_header.IdType = (pakcet.type == Type::EXTENDED) ? FDCAN_EXTENDED_ID
                                                                 : FDCAN_STANDARD_ID;
            tx_header.TxFrameType = FDCAN_DATA_FRAME;
            tx_header.DataLength = pakcet.dlc;
            tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
            tx_header.BitRateSwitch = FDCAN_BRS_OFF;
            tx_header.FDFormat = FDCAN_CLASSIC_CAN;
            tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
            tx_header.MessageMarker = 0;

            if(HAL_FDCAN_AddMessageToTxFifoQ(&impl_, &tx_header, pakcet.data) != HAL_OK){
                if(auto *debug = debugFor(&impl_)) debug->tx_hal_fail = debug->tx_hal_fail + 1U;
                tx_pend_.store(1, std::memory_order_release);
                break;
            }
            if(pakcet.type == Type::STANDARD && pakcet.id == 0x1FFU){
                if(auto *debug = debugFor(&impl_)) debug->tx_1ff_queued = debug->tx_1ff_queued + 1U;
            } else if(pakcet.type == Type::STANDARD && pakcet.id == 0x200U){
                if(auto *debug = debugFor(&impl_)) debug->tx_200_queued = debug->tx_200_queued + 1U;
            }
        }
    }while(tx_pend_.exchange(0, std::memory_order_acq_rel) != 0);

    tx_lock_.store(0, std::memory_order_release);
}

void CanBus::processTxInterrupt(){ txService(); }

/*----------------Callbacks------------------*/
extern "C" void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs){
    if((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0){
        return;
    }
    const int8_t idx = busIndexFromHandle(hfdcan);
    CanBus *bus = (idx >= 0) ? CanBus::instanceByIndex(static_cast<uint8_t>(idx)) : nullptr;
    if(bus != nullptr){
        bus->processRxInterrupt(FDCAN_RX_FIFO0);
    }

}

extern "C" void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs){
    if((RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) == 0){
        return;
    }
    const int8_t idx = busIndexFromHandle(hfdcan);
    CanBus *bus = (idx >= 0) ? CanBus::instanceByIndex(static_cast<uint8_t>(idx)) : nullptr;
    if(bus != nullptr){
        bus->processRxInterrupt(FDCAN_RX_FIFO1);
    }
}

extern "C" void HAL_FDCAN_TxFifoEmptyCallback(FDCAN_HandleTypeDef *hfdcan){
    const int8_t idx = busIndexFromHandle(hfdcan);
    CanBus *bus = (idx >= 0) ? CanBus::instanceByIndex(static_cast<uint8_t>(idx)) : nullptr;
    if(bus != nullptr){
        bus->txService();
    }
}

extern "C" void HAL_FDCAN_ErrorCallback(FDCAN_HandleTypeDef *hfdcan){
    (void)hfdcan;
    while(1){}
}

extern "C" void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan,
                                              uint32_t ErrorStatusITs)
{
    if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != 0U)
    {
        if(auto *debug = debugFor(hfdcan)) debug->bus_off_count = debug->bus_off_count + 1U;
        hfdcan->Instance->CCCR |=  FDCAN_CCCR_INIT;
        (void)hfdcan->Instance->CCCR;
        hfdcan->Instance->CCCR &= ~FDCAN_CCCR_INIT;
    }
}

