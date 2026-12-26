/**
 * @file ws2812.hpp
 * @brief WS2812 / WS2812B 极简灯带驱动（TIM PWM + Normal DMA 整帧发送）
 * @note  不关中断、每帧仅 1 次 DMA 完成中断；DMA 缓冲自动放在 RAM_D2（.dma_buffer）。
 *        配合 16-bit 定时器（TIM1/3/4/8/12/15/16/17）及 HalfWord Normal DMA 使用。
 */

#pragma once

#include "stm32h7xx_hal.h"
#include <cstddef>
#include <cstdint>

class Ws2812 {
public:
    static constexpr uint16_t MAX_COUNT = 150U;    // 单条灯带最大支持灯珠数
    static constexpr size_t MAX_INSTANCES = 3U;    // 工程最大同时支持的灯带实例数

    /**
     * @brief 构造 WS2812 灯带对象（仅保存配置并清空像素缓冲，不操作硬件寄存器）
     * @param htim    已由 CubeMX 配置为 800 kHz PWM + Normal DMA 的定时器句柄（如 &htim15、&htim3）
     * @param channel PWM 输出通道（如 TIM_CHANNEL_1 ~ TIM_CHANNEL_4）
     * @param count   实际灯珠数量（范围 1 ~ MAX_COUNT，超过 MAX_COUNT 会自动截断为 MAX_COUNT）
     * @note  请定义为全局或 static 对象，不要定义在 FreeRTOS 任务局部栈上；上电后需调用一次 init()
     */
    Ws2812(TIM_HandleTypeDef* htim, uint32_t channel, uint16_t count);
    Ws2812(const Ws2812&) = delete;
    Ws2812& operator=(const Ws2812&) = delete;

    /**
     * @brief 初始化硬件绑定与 DMA 资源（开机调用一次即可，本工程已在 comServiceInit() 中自动调用）
     * @note  内部会读取 TIM ARR 计算 0/1 码占空比、申请 RAM_D2 帧缓冲、开启 OC 预装载并使能 D2 SRAM 时钟；
     *        必须在 MX_TIMx_Init() 之后调用
     */
    void init();

    /**
     * @brief 用 RGB 设置单颗灯珠颜色（仅修改内存缓冲，需再调用 show() 才会刷新到灯带）
     * @param idx 灯珠编号（0 ~ count()-1，0 为靠近 DIN 信号输入端的第一颗；越界自动忽略）
     * @param r   红色分量（0 ~ 255，0=灭，255=最亮）
     * @param g   绿色分量（0 ~ 255，0=灭，255=最亮）
     * @param b   蓝色分量（0 ~ 255，0=灭，255=最亮）
     */
    void setColor(uint16_t idx, uint8_t r, uint8_t g, uint8_t b);

    /**
     * @brief 用 HSV（色相/饱和度/亮度）设置单颗灯珠颜色（仅修改内存缓冲，需再调用 show() 生效）
     * @param idx 灯珠编号（0 ~ count()-1；越界自动忽略）
     * @param hue 色相角（0 ~ 359 度：0红/60黄/120绿/180青/240蓝/300紫；超过 359 自动取模环绕）
     * @param sat 饱和度（0 ~ 255：255 最鲜艳，0 褪色为纯白/灰）
     * @param val 明度/亮度（0 ~ 255：0 全灭，255 最亮；板载 5V 直供建议 24 ~ 64）
     */
    void setColorHsv(uint16_t idx, uint16_t hue, uint8_t sat, uint8_t val);

    /**
     * @brief 将整条灯带全部设为同一个 RGB 颜色（仅修改内存缓冲，需再调用 show() 生效）
     * @param r 红色分量（0 ~ 255）
     * @param g 绿色分量（0 ~ 255）
     * @param b 蓝色分量（0 ~ 255）
     */
    void setAll(uint8_t r, uint8_t g, uint8_t b);

    /**
     * @brief 将整条灯带渲染成连续彩虹渐变（仅修改内存缓冲，需再调用 show() 生效）
     * @param start_hue   第 0 颗灯的起始色相角（0 ~ 359 度；每帧递增该值即可形成流动效果）
     * @param val         整体亮度（0 ~ 255；板载 5V 直供建议 24 ~ 64）
     * @param sat         饱和度（0 ~ 255，默认 255 最鲜艳）
     * @param period_leds 彩虹完整绕一圈（360°）跨越的灯珠数；填 0（默认）表示按本条灯带自身颗数铺满一圈；
     *                    两条不同长度的灯带传入相同数值可保持一致的色彩疏密
     */
    void setRainbow(uint16_t start_hue, uint8_t val, uint8_t sat = 255U, uint16_t period_leds = 0U);

    /**
     * @brief 清空整条灯带的像素缓冲为全黑（0, 0, 0），需再调用 show() 才会真正熄灭灯带
     */
    void clear();

    /**
     * @brief 将当前像素缓冲编码为完整 PWM 帧并启动 Normal DMA 非阻塞发送（含 2.5 us 前导低电平与 300 us 复位低电平）
     * @return true  成功启动本次 DMA 发送（发送完成前 isBusy() 返回 true）
     * @return false 未成功发送（未调用 init()、灯珠数为 0、上一帧尚未发完 busy_==true，或 HAL 启动失败）
     */
    bool show();

    /**
     * @brief 查询当前是否正在进行 DMA 发送
     * @return true 正在发送上一帧；false 空闲，可以安全写入颜色并调用 show()
     */
    bool isBusy() const { return busy_; }

    /**
     * @brief 获取当前灯带实际配置的灯珠数量（即构造时经 MAX_COUNT 限幅后的颗数）
     * @return 灯珠颗数（0 ~ MAX_COUNT）
     */
    uint16_t count() const { return count_; }

    /** @brief 供 HAL TIM DMA 完成/错误回调调用，停止 DMA 并清零 busy_（业务层无需调用） */
    void onComplete();

    /** @brief 供 HAL 回调按定时器句柄与激活通道反查对应的 Ws2812 实例（业务层无需调用） */
    static Ws2812* findInstance(const TIM_HandleTypeDef* htim,
                                HAL_TIM_ActiveChannel active_channel);

private:
    TIM_HandleTypeDef* htim_{nullptr};
    uint32_t channel_{0U};
    HAL_TIM_ActiveChannel active_channel_{HAL_TIM_ACTIVE_CHANNEL_CLEARED};
    uint16_t count_{0U};
    uint16_t t0h_{0U};
    uint16_t t1h_{0U};
    uint16_t* dma_buf_{nullptr};
    volatile bool busy_{false};
    uint8_t pixels_[MAX_COUNT * 3U]{};  // GRB 像素缓冲
};
