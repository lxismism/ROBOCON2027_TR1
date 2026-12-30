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
#include "chassis_solution.hpp"
#include "MotorBase.hpp"
#include "vescMotor.hpp"
#include <cassert>
#include <cstdio>

PhotoGate chassis_photogate1(nullptr, 0);
PhotoGate chassis_photogate2(nullptr, 0);
PhotoGate chassis_photogate3(nullptr, 0);
PhotoGate chassis_photogate4(nullptr, 0);
std::array<PhotoGate*, kWheelNum> chassis_photogates{
    &chassis_photogate1, &chassis_photogate2, &chassis_photogate3, &chassis_photogate4
};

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
    assert(send(60) == 210);
    tick = 11;
    assert(drive.isOffline());
    assert(send(-60) == uint32_t(-210));
    tick = 21;
    assert(send(0) == 0);
    drive.last = tick;
    assert(send(60) == 210);
}

static void testSteering(){
    MotorBase motor;
    motor.deg_with_speed_init(1, 0, 0, 20000, 0, 0, 0, 15, 0, 0, 2800, 0, 0, 1, 2800);
    irq_mask = 1;
    motor.setDegWithSpeed(90, 2800);
    motor.computeOutput();
    assert(irq_mask == 1);
    assert(motor.getDegPid().Ref > 0 && motor.getDegPid().Ref < .01f);
    irq_mask = 0;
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
}

static void testWheelHysteresisAndCoord(){
    C620Motor dir0(nullptr, 0x201, false, 0x200, false, 8.0f);
    C620Motor dir1(nullptr, 0x202, false, 0x200, false, 8.0f);
    C620Motor dir2(nullptr, 0x203, false, 0x200, false, 8.0f);
    C620Motor dir3(nullptr, 0x204, false, 0x200, false, 8.0f);
    VESCMotor drv0(nullptr, 101), drv1(nullptr, 102), drv2(nullptr, 103), drv3(nullptr, 104);

    SteerWheel sw{};
    sw.init(&dir0, &drv0, &chassis_photogate1, 0, {-75.0f, 105.0f});
    sw.updateWheelState();

    // ±95° 换向滞回：92° 不翻转，97° 翻转，回落到 90° 仍保持反向不抽搐，回落到 80° 才翻回正向
    Velocity_t cmd{92.0f, 1.0f};
    sw.updateDirection(cmd, true);
    assert(cmd.speed > 0.0f && std::abs(cmd.dir_deg - 92.0f) < 1e-3f);

    cmd = {97.0f, 1.0f};
    sw.updateDirection(cmd, true);
    assert(cmd.speed < 0.0f && std::abs(cmd.dir_deg - (-83.0f)) < 1e-3f);

    cmd = {90.0f, 1.0f};
    sw.updateDirection(cmd, true);
    assert(cmd.speed < 0.0f && std::abs(cmd.dir_deg - (-90.0f)) < 1e-3f);

    cmd = {80.0f, 1.0f};
    sw.updateDirection(cmd, true);
    assert(cmd.speed > 0.0f && std::abs(cmd.dir_deg - 80.0f) < 1e-3f);

    // 瞬心极低速保向：穿过零点反向时舵角保持不动，速度平滑变号
    cmd = {0.0f, 0.5f};
    sw.updateDirection(cmd, true);
    assert(std::abs(cmd.dir_deg) < 1e-3f);

    cmd = {180.0f, 0.015f};
    sw.updateDirection(cmd, true);
    assert(std::abs(cmd.dir_deg) < 1e-3f && cmd.speed < 0.0f);

    // 四轮统一余弦协调：大角度起步(Y向 90°)而四轮当前在 0° 时，四轮驱动先同步压到 0，绝不歪推
    SteerChassis chassis({&dir0, &dir1, &dir2, &dir3}, {&drv0, &drv1, &drv2, &drv3});
    pub_imu_data imu{};
    chassis.updateChassisState(imu);
    chassis.run({0.0f, 1.2f, 0.0f});
    assert(std::abs(drv0.getRefDegSpeed()) < 1e-2f);
    assert(std::abs(drv1.getRefDegSpeed()) < 1e-2f);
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
    const float saved_accel = motion::kMaxAccel;
    const float saved_brake = motion::kBrakeAccel;

    struct Tier { float vmax, amax, bmax; };
    for(const Tier t : {Tier{1.5f, 2.6f, 1.6f}, Tier{3.0f, 4.5f, 2.8f}}){
        const float vmax = t.vmax, amax = t.amax, bmax = t.bmax;
        motion::kMaxChassisSpeed = vmax;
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
    motion::kMaxAccel = saved_accel;
    motion::kBrakeAccel = saved_brake;
}

int main(){
    testVescTx();
    testSteering();
    testHermiteAnalytic();
    testWheelHysteresisAndCoord();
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
            work / "test.cpp", "APP/chassis_task/chassis_solution.cpp",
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
