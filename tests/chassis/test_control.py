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
    virtual bool buildTx(uint8_t*) = 0;
    virtual void onRx(const uint8_t*, uint8_t) = 0;
    virtual bool matchRx(const FDCAN_RxHeaderTypeDef&) const = 0;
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

TEST = r"""#include "speed_plan.hpp"
#include "odometry.hpp"
#include "MotorBase.hpp"
#include "vescMotor.hpp"
#include <cassert>
#include <cstdio>

static motion::Geometry straight(float){
    return {1, 0, 0, 0, 2};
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
    motor.setDegWithSpeed(90, 2800);
    motor.computeOutput();
    assert(motor.getDegPid().Ref > 0 && motor.getDegPid().Ref < .01f);

    motion::Slew slew{};
    for(float target : {45.f, -45.f, 45.f}){
        for(int i = 0; i < 600; ++i){
            const float previous = slew.rate;
            slew.advance(slew.position, target, .001f);
            assert(std::abs(slew.rate - previous) <= motion::kMaxSteerAccel / motion::kDegToRad * .001f + .001f);
            assert(std::abs(slew.rate) <= motion::kMaxSteerRate / motion::kDegToRad + .001f);
            motor.setDegTrajectory(slew.position, slew.rate);
            motor.computeOutput();
            assert(motor.getDegPid().Ref == slew.position);
            const float correction = std::abs(slew.position) < 1 ? 0 : 15 * slew.position;
            assert(std::abs(motor.getSpeedPid().Ref - (correction + slew.rate)) < .001f);
        }
        assert(std::abs(target - slew.position) < .01f);
    }
    irq_mask = 1;
    motor.setDegTrajectory(0, 0);
    motor.computeOutput();
    assert(irq_mask == 1 && motor.getSpeedPid().Ref == 0);
    irq_mask = 0;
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
            motion::Geometry g{1, 0, curve.angle(s) * motion::kDegToRad, curve.slope(s), 2};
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

int main(){
    testVescTx();
    testPathYaw();
    testRadarTimeout();
    testSteering();
    motion::Plan plan{};
    plan.build(5, 0, 0, straight);
    assert(plan.control(0, 0, 0) > 0);

    // 上一拍制动，下一拍测得车速偏低，jerk 约束仍要求减速。
    plan.last_accel = -motion::kBrakeAccel;
    const float speed = std::min(1.5f, motion::kMaxChassisSpeed);
    const float cmd = plan.control(2, speed, 0);
    std::printf("speed=%f accel=%f cmd=%f\n", speed, plan.last_accel, cmd);
    std::fflush(stdout);
    assert(plan.last_accel < 0 && cmd < speed);
    assert(std::abs(cmd - (speed + plan.last_accel * motion::kSpeedResponseTime)) < 1e-5f);
    assert(plan.control(4.9f, 2, 0) == 0);
    assert(plan.control(5, 0, 0) == 0);

    // 1 ms 执行、20 ms 重算，验证完整起步、制动和停车。
    plan.build(3.41f, 0, 0, straight);
    float s = 0, v = 0, ref = 0;
    for(int ms = 0; ms < 6000; ++ms){
        if(ms % 20 == 0) ref = plan.control(s, v, .05f);
        const float limit = plan.forwardLimit(s, v, .05f);
        float a = std::clamp((std::min(ref, limit) - v) / .08f, -2.5f, 3.5f);
        v += .001f * a;
        s += .001f * v;
    }
    std::printf("stop=%f v=%f\n", s, v);
    assert(std::abs(s - 3.41f) < .05f && v < .01f);
}
"""


def main():
    work = ROOT / "build" / f"control-{uuid4().hex}"
    work.mkdir(parents=True)
    try:
        for name, source in (("Canbus.hpp", CAN), ("bsp_dwt.h", CLOCK), ("test.cpp", TEST)):
            (work / name).write_text(source, encoding="utf-8")
        if not (work / "CanBus.hpp").exists():
            (work / "CanBus.hpp").write_text('#include "Canbus.hpp"\n', encoding="utf-8")

        includes = [work, "APP/chassis_task", MOTOR, "Module/motor/vescMotor", PID, MIT, "Algorithm/planner", "Algorithm/math_utils"]
        exe = work / "test.exe"
        subprocess.run([
            "g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
            *(f"-I{path}" for path in includes),
            work / "test.cpp", MOTOR / "MotorBase.cpp", PID / "pid_controller.cpp",
            MIT / "mit_controller.cpp", "-o", exe,
        ], cwd=ROOT, check=True)
        subprocess.run([exe], cwd=work, check=True)
    finally:
        for name in ("Canbus.hpp", "CanBus.hpp", "bsp_dwt.h", "test.cpp", "test.exe"):
            (work / name).unlink(missing_ok=True)
        work.rmdir()


if __name__ == "__main__":
    main()
