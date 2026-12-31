"""运行 python tests/chassis/test_control.py，需支持 C++17 的 g++。"""
from pathlib import Path
import subprocess
from uuid import uuid4

ROOT = Path(__file__).resolve().parents[2]
MOTOR = Path("Module/motor/MotorBase")
PID = Path("Algorithm/controller/pid_controller")
MIT = Path("Algorithm/controller/mit_controller")

CAN = r"""#pragma once
#include <cstdint>
// 模拟 CAN 反馈时间，不连接硬件。
inline uint32_t tick{};
inline uint32_t HAL_GetTick(){ return tick; }
struct CanBus {};
struct FDCAN_RxHeaderTypeDef { uint32_t IdType, Identifier; };
constexpr uint32_t FDCAN_EXTENDED_ID = 1;
struct CanDevice {
    uint32_t id_, last{};
    bool is_extid_;
    CanDevice(CanBus*, uint32_t id, bool ext, uint32_t, bool): id_(id), is_extid_(ext) {}
    bool isOffline() const { return tick - last > 10; }
    virtual bool buildTx(uint8_t*){ return false; }
    virtual void onRx(const uint8_t*, uint8_t){}
    virtual bool matchRx(const FDCAN_RxHeaderTypeDef&) const{ return false; }
};
inline unsigned irq_mask = 0;
inline unsigned __get_PRIMASK(){ return irq_mask; }
inline void __disable_irq(){ irq_mask = 1; }
inline void __set_PRIMASK(unsigned mask){ irq_mask = mask; }
"""

CLOCK = r"""#pragma once
#include <cstdint>
struct TestClock { uint32_t CYCCNT{}; };
inline TestClock clock_source;
inline TestClock *DWT = &clock_source;
inline float DWT_GetDeltaT(uint32_t *){ return 0.001f; }
"""

GPIO = r"""#pragma once
#include <cstdint>
struct GPIO_TypeDef {};
constexpr uint8_t GPIO_PIN_RESET = 0;
constexpr uint8_t GPIO_PIN_SET = 1;
inline uint8_t HAL_GPIO_ReadPin(GPIO_TypeDef*, uint16_t){ return GPIO_PIN_SET; }
"""

TEST = r"""#include "speed_plan.hpp"
#include "odometry.hpp"
#include "hermite_path.hpp"
#include "MotorBase.hpp"
#include "vescMotor.hpp"
#include <cassert>
#include <cstdio>

static motion::Geometry straight(float){
    return {1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 4.0f};
}

static void testVescTx(){
    VESCMotor drive(nullptr, 103);
    uint8_t data[8]{};
    auto send = [&](float dps){
        drive.setDegSpeed(dps);
        drive.computeOutput();
        assert(drive.buildTx(data));
        return (uint32_t(data[0]) << 24) | (uint32_t(data[1]) << 16) |
               (uint32_t(data[2]) << 8) | data[3];
    };
    drive.last = tick;
    assert(send(60) == 210);
    assert(send(-60) == uint32_t(-210));
    assert(send(0) == 0);
    // main 分支行为：VESC 离线时不发送 CAN 帧，恢复在线后立刻恢复发送
    tick = 11;
    assert(drive.isOffline());
    assert(!drive.buildTx(data));
    drive.last = tick;
    assert(send(60) == 210);
}

static void testSteering(){
    MotorBase motor;
    motor.deg_with_speed_init(1, 0, 0, 20000, 0, 0, 0, 15, 0, 0, 2800, 0, 0, 1, 2800);
    motor.setDegWithSpeed(90, 2800);
    motor.computeOutput();
    assert(motor.getDegPid().Ref > 0 && motor.getDegPid().Ref < .01f);
}

static void testHermiteAnalytic(){
    // 近似四分之一圆弧 R=1m: (0,0)->(1,1)，切线 (k,0)->(0,k)，k ≈ 4*(sqrt(2)-1)/3 * 1.57
    HermitePath path{};
    const HermitePath::Point pts[2] = {{0.0f, 0.0f}, {1.0f, 1.0f}};
    const HermitePath::Direction dirs[2] = {{1.57f, 0.0f}, {0.0f, 1.57f}};
    path.setPath(pts, dirs, 2U);
    assert(path.isValid());
    assert(path.getTotalLength() > 1.50f && path.getTotalLength() < 1.65f);

    // 验证解析切线单位模长、连续无跳变，以及左拐曲率 > 0
    auto prev = path.sample(0.0f);
    for(int i = 1; i <= 150; ++i){
        const float s = path.getTotalLength() * (i / 150.0f);
        const auto cur = path.sample(s);
        const float norm = std::hypot(cur.tx, cur.ty);
        assert(std::abs(norm - 1.0f) < 1e-4f);
        assert(cur.kappa > 0.4f && cur.kappa < 1.6f);
        // 相邻 ~1cm 采样切线夹角必须连续微变（无 2cm 折线阶跃）
        const float dtheta = std::abs(std::atan2(prev.tx * cur.ty - prev.ty * cur.tx,
                                                 prev.tx * cur.tx + prev.ty * cur.ty));
        assert(dtheta < 0.025f);
        prev = cur;
    }

    // 验证连续正交投影（毫米级单调连续，不再每 2cm 阶梯跳变）
    float last_proj = -1.0f;
    for(int mm = 0; mm <= 50; ++mm){
        const auto p = path.sample(0.30f + mm * 0.001f);
        const float proj = path.project(p.x - 0.03f * p.ty, p.y + 0.03f * p.tx);
        assert(proj > last_proj);
        assert(std::abs(proj - (0.30f + mm * 0.001f)) < 0.003f);
        last_proj = proj;
    }

    // 兼容旧 8 系数三次 setCoef
    float legacy_coef[HermitePath::kMaxSegNum][8]{};
    legacy_coef[0][2] = 2.0f; // x(u) = 2u
    legacy_coef[0][6] = 0.0f; // y(u) = 0
    HermitePath legacy{};
    legacy.setCoef(legacy_coef, 1U);
    assert(legacy.isValid());
    assert(std::abs(legacy.getTotalLength() - 2.0f) < 1e-3f);
    const auto mid = legacy.sample(1.0f);
    assert(std::abs(mid.x - 1.0f) < 1e-3f && std::abs(mid.tx - 1.0f) < 1e-4f && std::abs(mid.kappa) < 1e-4f);

    // 端点零切线退化保护：返回有限单位切线与有限曲率
    HermitePath degen{};
    const HermitePath::Point dpts[2] = {{0.0f, 0.0f}, {2.0f, 0.0f}};
    const HermitePath::Direction ddirs[2] = {{0.0f, 0.0f}, {2.0f, 0.0f}};
    degen.setPath(dpts, ddirs, 2U);
    assert(degen.isValid());
    const auto s0 = degen.sample(0.0f);
    assert(std::isfinite(s0.tx) && std::isfinite(s0.ty) && std::isfinite(s0.kappa));
    assert(std::abs(std::hypot(s0.tx, s0.ty) - 1.0f) < 1e-4f);
}

static void testHermiteG2AndLocalProject(){
    // 蓝场 1_CHG1（7段 U 形折返）与 6_BALL（原三次最大节点跳变 2.29 m^-1）实表回归
    const HermitePath::Point chg1_pts[] = {
        {1.394f, 4.457f}, {1.657f, 2.187f}, {2.473f, 0.651f}, {5.726f, 0.513f},
        {9.067f, 0.559f}, {10.05f, 1.26f},  {9.106f, 2.035f}, {4.601f, 2.017f},
    };
    const HermitePath::Direction chg1_dirs[] = {
        {0.145f, -1.248f}, {0.302f, -1.065f}, {1.27f, -0.523f}, {1.814f, -0.025f},
        {1.25f, 0.05f},    {0.0f, 1.15f},     {-1.4f, 0.0f},    {-2.856f, 0.054f},
    };
    const HermitePath::Point ball_pts[] = {
        {4.792f, 1.975f}, {7.814f, 1.945f}, {9.305f, 1.947f}, {9.639f, 3.147f}, {9.75f, 5.0f},
    };
    const HermitePath::Direction ball_dirs[] = {
        {1.581f, 0.0f}, {1.619f, -0.298f}, {0.859f, 0.64f}, {0.15f, 0.845f}, {0.0f, 1.013f},
    };

    auto verify_g2_and_shape = [](const HermitePath::Point *pts, const HermitePath::Direction *dirs, uint8_t n){
        HermitePath g2{};
        g2.setPath(pts, dirs, n);
        assert(g2.isValid());

        // 严格验证每个内部节点左右曲率连续（±0.1mm 内无跳变）
        for(uint8_t i = 1U; i + 1U < n; ++i){
            const float js = g2.getPointS(i);
            const auto left = g2.sample(js - 1e-4f);
            const auto right = g2.sample(js + 1e-4f);
            assert(std::abs(left.kappa - right.kappa) < 0.01f);
            assert(left.tx * right.tx + left.ty * right.ty > 0.9999f);
        }

        // 对比原三次 Hermite 几何，验证保形偏移不超过 4 cm
        float cubic_coef[HermitePath::kMaxSegNum][8]{};
        for(uint8_t i = 0U; i + 1U < n; ++i){
            const auto &a = pts[i];
            const auto &m0 = dirs[i];
            const auto &b = pts[i + 1U];
            const auto &m1 = dirs[i + 1U];
            cubic_coef[i][0] =  2.0f * a.x + m0.x - 2.0f * b.x + m1.x;
            cubic_coef[i][1] = -3.0f * a.x - 2.0f * m0.x + 3.0f * b.x - m1.x;
            cubic_coef[i][2] = m0.x;
            cubic_coef[i][3] = a.x;
            cubic_coef[i][4] =  2.0f * a.y + m0.y - 2.0f * b.y + m1.y;
            cubic_coef[i][5] = -3.0f * a.y - 2.0f * m0.y + 3.0f * b.y - m1.y;
            cubic_coef[i][6] = m0.y;
            cubic_coef[i][7] = a.y;
        }
        HermitePath cubic{};
        cubic.setCoef(cubic_coef, static_cast<uint8_t>(n - 1U));
        float max_shift = 0.0f;
        for(int k = 0; k <= 200; ++k){
            const float s = g2.getTotalLength() * (k / 200.0f);
            const auto pg = g2.sample(s);
            const float sc = cubic.project(pg.x, pg.y);
            const auto pc = cubic.sample(sc);
            max_shift = std::max(max_shift, std::hypot(pg.x - pc.x, pg.y - pc.y));
        }
        assert(max_shift < 0.04f);
        return g2;
    };

    const HermitePath chg1 = verify_g2_and_shape(chg1_pts, chg1_dirs, 8U);
    (void)verify_g2_and_shape(ball_pts, ball_dirs, 5U);

    // 局部窗口投影防 U 形跨段误跳：当前在去程 s≈6m，即使查询点跳到回程 (6.0, 2.0)，局部投影也必须锁在窗口内
    const float global_jump_s = chg1.project(6.0f, 2.0f);
    assert(global_jump_s > 13.0f);
    const float local_s = chg1.project(6.0f, 2.0f, 6.0f);
    assert(local_s >= 5.7f && local_s <= 7.5f);

    // 正常跟轨时局部窗口投影仍保持毫米级连续精度
    float hint = 2.0f;
    for(int step = 0; step <= 40; ++step){
        const float target_s = 2.0f + step * 0.01f;
        const auto p = chg1.sample(target_s);
        const float proj = chg1.project(p.x - 0.04f * p.ty, p.y + 0.04f * p.tx, hint);
        assert(std::abs(proj - target_s) < 0.004f);
        hint = proj;
    }
}

static void testRandomStartDirection(){
    float dx = 0.0f, dy = 0.0f;
    // 1. 静止且位于预设起点：严格还原预设切向（方向与模长完全一致）
    motion::computeStartDirection(9.649f, 0.931f, 9.649f, 0.931f, 8.95f, 1.96f,
                                  -0.18f, 1.2f, 0.0f, 0.0f, dx, dy);
    assert(std::abs(dx - (-0.18f)) < 1e-4f && std::abs(dy - 1.2f) < 1e-4f);

    // 2. 静止且偏离预设起点 >= 0.8m：平滑转向弦向 P1-P0
    motion::computeStartDirection(10.649f, 0.931f, 9.649f, 0.931f, 8.95f, 1.96f,
                                  -0.18f, 1.2f, 0.0f, 0.0f, dx, dy);
    const float chx = 8.95f - 10.649f, chy = 1.96f - 0.931f;
    const float chn = std::hypot(chx, chy);
    const float dn = std::hypot(dx, dy);
    assert((dx * chx + dy * chy) / (dn * chn) > 0.999f);

    // 3. 动中前向起步（合速度 > 0.25 m/s 且在前方锥内）：优先沿当前速度方向
    motion::computeStartDirection(4.633f, 1.975f, 4.633f, 1.975f, 8.136f, 1.975f,
                                  3.5f, 0.0f, 0.5f, 0.5f, dx, dy);
    assert(std::abs(dx / std::hypot(dx, dy) - 0.70710678f) < 1e-3f);
    assert(std::abs(dy / std::hypot(dx, dy) - 0.70710678f) < 1e-3f);

    // 4. 反向速度或反向预设方向：拒绝倒车方向并夹紧在弦向 ±75° 前向锥内，杜绝首段回勾
    motion::computeStartDirection(0.0f, 0.0f, 0.0f, 0.0f, 2.0f, 0.0f,
                                  -1.0f, 0.2f, -0.8f, 0.0f, dx, dy);
    const float cos_ang = dx / std::hypot(dx, dy);
    assert(cos_ang >= 0.258f && cos_ang <= 0.260f && dy > 0.0f);
}

static void testRadarTimeout(){
    motion::Estimator est{};
    for(uint32_t ms = 0; ms <= 300; ++ms){
        est.predict(ms);
        if(ms <= 100 && ms % 50 == 0){
            est.radar(ms, ms, 0, 0, 0, 0);
        }
        assert(est.healthy(ms));
    }
    assert(!est.healthy(301));
    est.predict(301);
    assert(!est.ready);
    est.radar(301, 301, 0, 0, 0, 0);
    assert(est.healthy(301));
    est.predict(352);
    assert(!est.ready);

    // 长期 60 秒 20 Hz 雷达运行回归：防协方差符号错导致 22 秒发散成 NaN
    motion::Estimator long_est{};
    for(uint32_t ms = 0; ms <= 60000; ++ms){
        long_est.predict(ms);
        if(ms % 50 == 0){
            const float t = ms * 0.001f;
            const float x = 2.0f + 0.5f * std::sin(t);
            const float y = 1.0f + 0.5f * std::cos(t);
            long_est.radar(ms, ms + 1, x, y);
            assert(long_est.healthy(ms));
            const float det_e = long_est.east.pp * long_est.east.vv - long_est.east.pv * long_est.east.pv;
            const float det_n = long_est.north.pp * long_est.north.vv - long_est.north.pv * long_est.north.pv;
            assert(std::isfinite(long_est.east.p) && std::isfinite(long_est.north.p));
            assert(det_e > 0.0f && det_n > 0.0f);
            assert(long_est.east.pp < 0.01f && long_est.east.vv < 1.0f);
        }
    }
}

static void testPathYaw(){
    const motion::YawWindow yaw{0, 1.8f, -90, -180};
    assert(yaw.angle(0) == -90 && yaw.angle(1.8f) == -270);
    assert(std::abs(yaw.angle(.9f) + 180) < .001f);
    assert(yaw.slope(0) == 0 && yaw.slope(1.8f) == 0);
    float vx = 1.2f, vy = .2f;
    float v = motion::limitTranslation(vx, vy, 1, 0, .6f);
    assert(std::abs(v - .6f) < 1e-5f && vy == .2f);
    float ff = yaw.slope(.9f) * v / motion::kDegToRad;
    assert(std::abs(ff + 72.28916f) < .001f);
    assert(yaw.limitCorrection(.9f, v, ff, -180) < ff);
    assert(yaw.limitCorrection(.9f, v, ff, -180) > -78);
    assert(yaw.limitCorrection(1.8f, 0, 0, -25) == -25);
    vx = -.2f;
    assert(motion::limitTranslation(vx, vy, 1, 0, 0) == 0 && vx == -.2f);
    vx = vy = motion::kMaxChassisSpeed;
    v = motion::limitTranslation(vx, vy, 1, 0, motion::kMaxChassisSpeed);
    assert(std::hypot(vx, vy) <= motion::kMaxChassisSpeed + 1e-5f && v == vx);
    // 总限速饱和时必须优先保留横向纠偏，只压缩沿轨分量。
    vx = motion::kMaxChassisSpeed;
    vy = 0.8f;
    v = motion::limitTranslation(vx, vy, 1, 0, motion::kMaxChassisSpeed);
    assert(std::abs(vy - 0.8f) < 1e-5f);
    assert(std::abs(vx - std::sqrt(motion::kMaxChassisSpeed * motion::kMaxChassisSpeed - 0.64f)) < 1e-4f);
    assert(std::abs(v - vx) < 1e-5f);
    float rate = 0;
    for(int i = 0; i < 1000; ++i){
        float next = motion::limitYawRate(i < 400 ? -300 : 300, rate, .001f, 180, 720);
        assert(std::abs(next) <= 180 && std::abs(next - rate) < .721f);
        rate = next;
    }
    assert(rate == 180);

    // 窗口短于采样间距时，仍须约束节点之间的角速度和角加速度。
    for(auto curve : {yaw, motion::YawWindow{.203f, .035f, 0, 90}, motion::YawWindow{0, 0, 90, 0}}){
        motion::Plan plan{};
        plan.build(3, 0, 0, [&](float s){
            motion::Geometry g{1, 0, 0, curve.angle(s) * motion::kDegToRad, curve.slope(s), 2};
            curve.constrain(g, s, plan.ds, 180 * motion::kDegToRad, 720 * motion::kDegToRad);
            return g;
        });
        for(int i = 0; i < plan.count; ++i){
            float a = (plan.speed_sq[i+1] - plan.speed_sq[i]) / (2 * plan.ds);
            for(int j = 0; j < 50; ++j){
                float s = (i + j / 50.0f) * plan.ds;
                float speed = plan.limit(s), slope = curve.slope(s);
                float second = (curve.slope(s + .0001f) - curve.slope(s - .0001f)) / .0002f;
                assert(std::abs(slope * speed) < 3.142f);
                assert(std::abs(second * speed * speed + slope * a) < 12.59f);
            }
        }
    }
}

static void testHighSpeed3MpsTier(){
    // 验证从默认 1.5 m/s 首测档切换到 3.0 m/s 冲刺档时，空间包络与 1kHz 斜坡均可平滑加速并准时刹停
    const float saved_speed = motion::kMaxChassisSpeed;
    const float saved_wheel = motion::kMaxWheelSpeed;
    const float saved_accel = motion::kMaxAccel;
    const float saved_brake = motion::kBrakeAccel;

    struct Tier { float vmax, wmax, amax, bmax; };
    for(const Tier t : {Tier{1.5f, 2.5f, 2.6f, 1.6f}, Tier{3.0f, 4.2f, 4.5f, 2.8f}}){
        const float vmax = t.vmax, amax = t.amax, bmax = t.bmax;
        motion::kMaxChassisSpeed = vmax;
        motion::kMaxWheelSpeed = t.wmax;
        motion::kMaxAccel = amax;
        motion::kBrakeAccel = bmax;

        motion::Plan plan{};
        plan.build(4.5f, 0.0f, 0.0f, straight, 1.8f);
        float s = 0.0f, v = 0.0f, peak_v = 0.0f;
        for(int ms = 0; ms < 6000; ++ms){
            const float ref = plan.step(s, 0.001f);
            const float a = std::clamp((ref - v) / 0.06f, -bmax * 1.2f, amax * 1.2f);
            v = std::max(0.0f, v + 0.001f * a);
            s += 0.001f * v;
            peak_v = std::max(peak_v, v);
        }
        std::printf("tier=%.1f peak=%.3f stop_s=%.3f end_v=%.4f\n", vmax, peak_v, s, v);
        std::fflush(stdout);
        assert(peak_v > vmax * 0.92f && peak_v <= vmax + 0.02f);
        assert(s <= 4.52f && s >= 4.35f && v < 0.02f);
    }

    motion::kMaxChassisSpeed = saved_speed;
    motion::kMaxWheelSpeed = saved_wheel;
    motion::kMaxAccel = saved_accel;
    motion::kBrakeAccel = saved_brake;
}

int main(){
    testVescTx();
    testSteering();
    testHermiteAnalytic();
    testHermiteG2AndLocalProject();
    testRandomStartDirection();
    testRadarTimeout();
    testPathYaw();
    testHighSpeed3MpsTier();
    std::puts("ALL CHASSIS TESTS PASSED");
}
"""


def main():
    work = ROOT / "build" / f"control-{uuid4().hex}"
    work.mkdir(parents=True)
    try:
        for name, source in (
            ("Canbus.hpp", CAN),
            ("bsp_dwt.h", CLOCK),
            ("gpio.h", GPIO),
            ("stm32h7xx_hal.h", '#pragma once\n#include "Canbus.hpp"\n'),
            ("test.cpp", TEST),
        ):
            (work / name).write_text(source, encoding="utf-8")
        if not (work / "CanBus.hpp").exists():
            (work / "CanBus.hpp").write_text('#include "Canbus.hpp"\n', encoding="utf-8")

        includes = [
            work, "APP/chassis_task", MOTOR, "Module/motor/djiMotor", "Module/motor/vescMotor",
            "Module/gpio_device", "Module/topics", "Module/rm_pocket",
            PID, MIT, "Algorithm/planner", "Algorithm/math_utils",
        ]
        exe = work / "test.exe"
        subprocess.run([
            "g++", "-std=c++17", "-DTR1_STUDIO_SIM", "-Wall", "-Wextra", "-Werror",
            *(f"-I{path}" for path in includes),
            work / "test.cpp",
            MOTOR / "MotorBase.cpp", PID / "pid_controller.cpp",
            MIT / "mit_controller.cpp", "-o", exe,
        ], cwd=ROOT, check=True)
        subprocess.run([exe], cwd=work, check=True)
    finally:
        for name in ("Canbus.hpp", "CanBus.hpp", "bsp_dwt.h", "gpio.h", "stm32h7xx_hal.h", "test.cpp", "test.exe"):
            (work / name).unlink(missing_ok=True)
        work.rmdir()


if __name__ == "__main__":
    main()
