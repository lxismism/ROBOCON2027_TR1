/**
 * @file ws2812.cpp
 * @brief WS2812 / WS2812B 极简灯带驱动实现（TIM PWM + Normal DMA 整帧发送）
 */

#include "ws2812.hpp"
#include "memory_map.h"
#include <cstring>

namespace {

constexpr uint16_t kLeadingLowSlots = 4U;    // 5 us 前导低电平，避免首周期畸变
constexpr uint16_t kResetSlots = 240U;       // 300 us 尾部复位低电平（>280 us）
// 4 + 150*24 + 240 = 3844，向上对齐到 16 个 uint16_t（32 字节 Cache Line 对齐）
constexpr size_t kFrameBufSlots = ((kLeadingLowSlots + Ws2812::MAX_COUNT * 24U + kResetSlots + 15U) / 16U) * 16U;

// 位于 RAM_D2（.dma_buffer，32 字节对齐）：3 * 3856 * 2 = 23136 B（RAM_D2 共 32 KB）
DMA_BUFFER_ATTR uint16_t s_dma_pool[Ws2812::MAX_INSTANCES][kFrameBufSlots];
Ws2812* s_instances[Ws2812::MAX_INSTANCES] = {nullptr};

HAL_TIM_ActiveChannel channelToActive(uint32_t channel)
{
    switch (channel) {
        case TIM_CHANNEL_1: return HAL_TIM_ACTIVE_CHANNEL_1;
        case TIM_CHANNEL_2: return HAL_TIM_ACTIVE_CHANNEL_2;
        case TIM_CHANNEL_3: return HAL_TIM_ACTIVE_CHANNEL_3;
        case TIM_CHANNEL_4: return HAL_TIM_ACTIVE_CHANNEL_4;
        default: return HAL_TIM_ACTIVE_CHANNEL_CLEARED;
    }
}

uint32_t channelToDmaCc(uint32_t channel)
{
    switch (channel) {
        case TIM_CHANNEL_1: return TIM_DMA_CC1;
        case TIM_CHANNEL_2: return TIM_DMA_CC2;
        case TIM_CHANNEL_3: return TIM_DMA_CC3;
        case TIM_CHANNEL_4: return TIM_DMA_CC4;
        default: return 0U;
    }
}

uint16_t channelToDmaId(uint32_t channel)
{
    switch (channel) {
        case TIM_CHANNEL_1: return TIM_DMA_ID_CC1;
        case TIM_CHANNEL_2: return TIM_DMA_ID_CC2;
        case TIM_CHANNEL_3: return TIM_DMA_ID_CC3;
        case TIM_CHANNEL_4: return TIM_DMA_ID_CC4;
        default: return 0U;
    }
}

// 停计数并将 CCR=0、CNT=0 立即刷入影子寄存器；不关 CCxE/MOE，保持空闲推挽主动拉低
void forceIdleLow(TIM_HandleTypeDef* htim, uint32_t channel)
{
    htim->Instance->CR1 &= ~TIM_CR1_CEN;
    __HAL_TIM_SET_COMPARE(htim, channel, 0U);
    __HAL_TIM_SET_COUNTER(htim, 0U);
    htim->Instance->EGR = TIM_EGR_UG;
    htim->Instance->SR = 0U;
}

void hsvToRgb(uint16_t hue, uint8_t sat, uint8_t val, uint8_t& r, uint8_t& g, uint8_t& b)
{
    if (val == 0U) { r = g = b = 0U; return; }
    if (sat == 0U) { r = g = b = val; return; }

    const uint16_t h = static_cast<uint16_t>(hue % 360U);
    const uint8_t region = static_cast<uint8_t>(h / 60U);
    const uint16_t rem = static_cast<uint16_t>(h % 60U);
    const uint8_t p = static_cast<uint8_t>((static_cast<uint32_t>(val) * (255U - sat)) / 255U);
    const uint8_t q = static_cast<uint8_t>((static_cast<uint32_t>(val) * (255U - (static_cast<uint32_t>(sat) * rem) / 60U)) / 255U);
    const uint8_t t = static_cast<uint8_t>((static_cast<uint32_t>(val) * (255U - (static_cast<uint32_t>(sat) * (60U - rem)) / 60U)) / 255U);

    switch (region) {
        case 0U: r = val; g = t;   b = p;   break;
        case 1U: r = q;   g = val; b = p;   break;
        case 2U: r = p;   g = val; b = t;   break;
        case 3U: r = p;   g = q;   b = val; break;
        case 4U: r = t;   g = p;   b = val; break;
        default: r = val; g = p;   b = q;   break;
    }
}

} // namespace

Ws2812::Ws2812(TIM_HandleTypeDef* htim, uint32_t channel, uint16_t count)
    : htim_(htim),
      channel_(channel),
      count_(count > MAX_COUNT ? MAX_COUNT : count)
{
    clear();
}

void Ws2812::init()
{
    active_channel_ = channelToActive(channel_);
    if (htim_ == nullptr || active_channel_ == HAL_TIM_ACTIVE_CHANNEL_CLEARED) {
        return;
    }

    const uint32_t period = __HAL_TIM_GET_AUTORELOAD(htim_) + 1U;
    t0h_ = static_cast<uint16_t>((period * 25U + 50U) / 100U);  // 0.31 us @ 800 kHz（兼容新老 WS2812B/V5）
    t1h_ = static_cast<uint16_t>((period * 64U + 50U) / 100U);  // 0.80 us @ 800 kHz
    if (t0h_ == 0U || t1h_ <= t0h_) {
        return;
    }

    if (dma_buf_ == nullptr) {
        for (size_t i = 0U; i < MAX_INSTANCES; ++i) {
            if (s_instances[i] == nullptr) {
                s_instances[i] = this;
                dma_buf_ = s_dma_pool[i];
                break;
            }
        }
        if (dma_buf_ == nullptr) {
            return;
        }
    }

    __HAL_TIM_ENABLE_OCxPRELOAD(htim_, channel_);
    forceIdleLow(htim_, channel_);
    // 上电常开通道输出与主输出（TIM15 的 BDTR.MOE），避免帧间退回高阻弱下拉及反复开关 MOE 引入毛刺
    TIM_CCxChannelCmd(htim_->Instance, channel_, TIM_CCx_ENABLE);
    if (IS_TIM_BREAK_INSTANCE(htim_->Instance)) {
        __HAL_TIM_MOE_ENABLE(htim_);
    }

    // STM32H723 的 RAM_D2（SRAM1/SRAM2）时钟复位默认关闭，访问 s_dma_pool 前需使能。
#if defined(__HAL_RCC_D2SRAM1_CLK_ENABLE)
    __HAL_RCC_D2SRAM1_CLK_ENABLE();
#endif
#if defined(__HAL_RCC_D2SRAM2_CLK_ENABLE)
    __HAL_RCC_D2SRAM2_CLK_ENABLE();
#endif
    __DSB();
}

void Ws2812::setColor(uint16_t idx, uint8_t r, uint8_t g, uint8_t b)
{
    if (idx >= count_) {
        return;
    }
    pixels_[idx * 3U + 0U] = g;
    pixels_[idx * 3U + 1U] = r;
    pixels_[idx * 3U + 2U] = b;
}

void Ws2812::setColorHsv(uint16_t idx, uint16_t hue, uint8_t sat, uint8_t val)
{
    if (idx >= count_) {
        return;
    }
    uint8_t r = 0U, g = 0U, b = 0U;
    hsvToRgb(hue, sat, val, r, g, b);
    setColor(idx, r, g, b);
}

void Ws2812::setAll(uint8_t r, uint8_t g, uint8_t b)
{
    for (uint16_t i = 0U; i < count_; ++i) {
        setColor(i, r, g, b);
    }
}

void Ws2812::setRainbow(uint16_t start_hue, uint8_t val, uint8_t sat, uint16_t period_leds)
{
    if (count_ == 0U) {
        return;
    }
    const uint16_t period = (period_leds == 0U) ? count_ : period_leds;
    for (uint16_t i = 0U; i < count_; ++i) {
        const uint16_t hue = static_cast<uint16_t>(
            (start_hue + (static_cast<uint32_t>(i) * 360U) / period) % 360U);
        setColorHsv(i, hue, sat, val);
    }
}

void Ws2812::clear()
{
    std::memset(pixels_, 0, static_cast<size_t>(count_) * 3U);
}

bool Ws2812::show()
{
    if (dma_buf_ == nullptr || count_ == 0U || busy_) {
        return false;
    }

    // 1. 填前导低电平 + GRB 位流 + 尾部复位低电平
    uint16_t* p = dma_buf_;
    for (uint16_t i = 0U; i < kLeadingLowSlots; ++i) {
        *p++ = 0U;
    }
    const size_t total_bytes = static_cast<size_t>(count_) * 3U;
    for (size_t i = 0U; i < total_bytes; ++i) {
        const uint8_t byte = pixels_[i];
        for (uint8_t mask = 0x80U; mask != 0U; mask >>= 1U) {
            *p++ = (byte & mask) ? t1h_ : t0h_;
        }
    }
    std::memset(p, 0, static_cast<size_t>(kResetSlots) * sizeof(uint16_t));

    const uint16_t frame_len = static_cast<uint16_t>(kLeadingLowSlots + total_bytes * 8U + kResetSlots);
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U) {
        const size_t clean_bytes = ((static_cast<size_t>(frame_len) * sizeof(uint16_t)) + 31U) & ~static_cast<size_t>(31U);
        SCB_CleanDCache_by_Addr(reinterpret_cast<uint32_t*>(dma_buf_), static_cast<int32_t>(clean_bytes));
    }

    // 2. 启动单次 Normal DMA 发送（保持 CCxE/MOE 常开，从 CNT=0 干净起跑）
    forceIdleLow(htim_, channel_);
    busy_ = true;
    __DMB();

    if (HAL_TIM_PWM_Start_DMA(htim_, channel_, reinterpret_cast<const uint32_t*>(dma_buf_), frame_len) != HAL_OK) {
        onComplete();
        return false;
    }
    return true;
}

void Ws2812::onComplete()
{
    if (!busy_) {
        return;
    }

    const uint32_t dma_cc = channelToDmaCc(channel_);
    if (dma_cc != 0U) {
        __HAL_TIM_DISABLE_DMA(htim_, dma_cc);
    }

    DMA_HandleTypeDef* hdma = htim_->hdma[channelToDmaId(channel_)];
    if (hdma != nullptr && hdma->State == HAL_DMA_STATE_BUSY) {
        (void)HAL_DMA_Abort_IT(hdma);
    }

    forceIdleLow(htim_, channel_);
    TIM_CHANNEL_STATE_SET(htim_, channel_, HAL_TIM_CHANNEL_STATE_READY);
    __DMB();
    busy_ = false;
}

Ws2812* Ws2812::findInstance(const TIM_HandleTypeDef* htim,
                             HAL_TIM_ActiveChannel active_channel)
{
    for (size_t i = 0U; i < MAX_INSTANCES; ++i) {
        Ws2812* inst = s_instances[i];
        if (inst != nullptr && inst->htim_ == htim && inst->active_channel_ == active_channel) {
            return inst;
        }
    }
    return nullptr;
}

extern "C" void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef* htim)
{
    if (Ws2812* inst = Ws2812::findInstance(htim, htim->Channel)) {
        inst->onComplete();
    }
}

extern "C" void HAL_TIM_ErrorCallback(TIM_HandleTypeDef* htim)
{
    if (Ws2812* inst = Ws2812::findInstance(htim, htim->Channel)) {
        inst->onComplete();
    }
}
