// Unit tests: measured-flow control in PressureController (fork).
// Drives the controller in FLOW mode against a simulated Velofuso vane pump + puck, with the
// flow meter modelled as a 20 Hz sampler one sample late. Host-side — pio test -e native -f
// test_meter_flow_loop.

#include <unity.h>

#include <algorithm>
#include <cmath>
#include <cstdio>

#define ESP_LOGI(tag, fmt, ...) ((void)0)

#include "PressureController/PressureController.cpp"
#include "SimpleKalmanFilter/SimpleKalmanFilter.cpp"

namespace {

// Pump model: Max's Oct-2026 Velofuso coefficients (full-drive curve and slip, bar -> ml/s).
constexpr float kFlowA = -0.00220f, kFlowB = 0.03818f, kFlowC = -1.3725f, kFlowD = 23.655f;
constexpr float kSlipA = 0.00220f, kSlipB = -0.03818f, kSlipC = 1.3725f, kSlipD = 6.325f;

float poly(float a, float b, float c, float d, float p) { return ((a * p + b) * p + c) * p + d; }
float fullDriveFlow(float p) { return std::max(0.0f, poly(kFlowA, kFlowB, kFlowC, kFlowD, p)); }
float slip(float p) { return std::max(0.0f, poly(kSlipA, kSlipB, kSlipC, kSlipD, p)); }
float pumpFlow(float duty, float p) { return std::max(0.0f, duty * (fullDriveFlow(p) + slip(p)) - slip(p)); }

// Max's pump on the open headspace (0.5 bar): 10 % 1.1, 22 % 2.9, 31 % 3.9, 48 % 10 ml/s; 38 % at 2.2 bar only 1.1.
float measuredPumpFlow(float duty, float p) {
    static const float x[] = {0.0f, 0.10f, 0.22f, 0.31f, 0.48f, 1.0f}, y[] = {0.0f, 1.1f, 2.9f, 3.9f, 10.0f, 24.0f};
    float q = y[5];
    for (int i = 1; i < 6; i++)
        if (duty <= x[i]) {
            q = y[i - 1] + (y[i] - y[i - 1]) * (duty - x[i - 1]) / (x[i] - x[i - 1]);
            break;
        }
    // what the pressure takes off, from the ramps of Extraction Start and the 9 bar stretches of the same shots
    static const float px[] = {0.0f, 0.5f, 2.2f, 2.9f, 4.2f, 5.3f, 9.0f, 15.0f}, py[] = {-1.6f, 0.0f, 5.4f, 7.3f, 9.5f, 10.9f, 14.2f, 19.0f};
    float loss = py[7];
    for (int i = 1; i < 8; i++)
        if (p <= px[i]) {
            loss = py[i - 1] + (py[i] - py[i - 1]) * (p - px[i - 1]) / (px[i] - px[i - 1]);
            break;
        }
    return std::max(0.0f, q - loss);
}

struct Rig {
    static constexpr float kDt = 1.0f / 60.0f; // DimmedPump control period on the Pro (60 Hz)
    static constexpr float kMeterPeriod = 0.05f; // meter board sends $F at 20 Hz

    float rawPressureSetpoint = 0.0f; // the phase's ceiling in FLOW mode
    float rawFlowSetpoint = 0.0f;
    float rawPressure = 0.0f;
    float controllerOutput = 0.0f; // 0..100 %
    int valveStatus = 1;
    PressureController controller;

    // plant
    float compliance = 1.4f;        // ml/bar
    float puckConductance = 1e6f;   // ml/s per bar; huge = open group
    float pumpLag = 0.10f;          // s, BLDC speed response
    float dutyEff = 0.0f;           // actual pump duty after the lag
    float pressure = 0.0f;          // bar
    float trueFlow = 0.0f;          // ml/s out of the pump
    float meterReading = 0.0f;      // what the controller sees
    float meterAccum = 0.0f;        // ml counted in the current 50 ms window
    float meterClock = 0.0f;
    bool meterValid = true;
    bool meterStuckAtZero = false; // meter keeps sending fresh lines but reads 0 (pulse wire off)
    bool sqrtPuck = false;         // puck flow ~ sqrt(P) instead of linear
    bool measuredPump = false;     // low-pressure pump curve read from shots 730 / 733 / 735 instead of the model
    float surge = 0.0f;            // ml/s: the water arrives in a surge that dies away in 0.05 s (one or two meter readings)
    float startDelay = 0.0f;       // s after t = 0 in which the pump delivers nothing (shot 730: 1.75 s)
    float t = 0.0f;
    float maxPressure = 0.0f;
    float maxFlow = 0.0f;

    Rig() : controller(kDt, &rawPressureSetpoint, &rawFlowSetpoint, &rawPressure, &controllerOutput, &valveStatus) {
        controller.setPumpFlowPolyCoeffs(kFlowA, kFlowB, kFlowC, kFlowD);
        controller.setPumpSlipPolyCoeffs(kSlipA, kSlipB, kSlipC, kSlipD);
        controller.enableMeasuredFlowControl(true);
    }

    void step(PressureController::ControlMode mode = PressureController::ControlMode::FLOW) {
        // plant from the last duty
        const float dutyCmd = controllerOutput / 100.0f;
        dutyEff += (dutyCmd - dutyEff) * (kDt / pumpLag);
        trueFlow = t < startDelay ? 0.0f : (measuredPump ? measuredPumpFlow(dutyEff, pressure) : pumpFlow(dutyEff, pressure));
        if (surge > 0.0f && t >= startDelay)
            trueFlow += surge * std::exp(-(t - startDelay) / 0.05f);
        const float puckFlow = sqrtPuck ? puckConductance * 3.0f * std::sqrt(std::max(0.0f, pressure)) : puckConductance * pressure;
        pressure += (trueFlow - puckFlow) / compliance * kDt;
        pressure = std::max(0.0f, pressure);
        rawPressure = pressure;
        // meter: counts volume over 50 ms, publishes once per window
        meterAccum += trueFlow * kDt;
        meterClock += kDt;
        if (meterClock >= kMeterPeriod - 1e-6f) {
            meterReading = meterAccum / meterClock;
            meterAccum = 0.0f;
            meterClock = 0.0f;
        }
        controller.setMeasuredFlow(meterStuckAtZero ? 0.0f : meterReading, meterValid);
        controller.update(mode, true, kDt, kDt);
        t += kDt;
        maxPressure = std::max(maxPressure, pressure);
        maxFlow = std::max(maxFlow, trueFlow);
    }

    void run(float seconds, PressureController::ControlMode mode = PressureController::ControlMode::FLOW) {
        const int n = static_cast<int>(seconds / kDt + 0.5f);
        for (int i = 0; i < n; i++)
            step(mode);
    }
};

} // namespace

// Open group: flow must settle on the target with no large overshoot.
void test_open_group_tracks_target() {
    Rig rig;
    rig.rawFlowSetpoint = 2.0f;
    rig.rawPressureSetpoint = 9.0f; // ceiling far away
    rig.run(4.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.10f, 2.0f, rig.trueFlow);
    TEST_ASSERT_TRUE_MESSAGE(rig.maxFlow < 2.0f * 1.6f, "flow overshoot above 60 %");
    // settles: average of the last second within 5 %
    float sum = 0.0f;
    int n = 0;
    for (int i = 0; i < 60; i++) {
        rig.step();
        sum += rig.trueFlow;
        n++;
    }
    TEST_ASSERT_FLOAT_WITHIN(0.10f, 2.0f, sum / n);
}

// Target step mid-phase (profile ramp): follows within a couple of seconds.
void test_follows_setpoint_change() {
    Rig rig;
    rig.rawFlowSetpoint = 1.0f;
    rig.rawPressureSetpoint = 9.0f;
    rig.run(3.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.10f, 1.0f, rig.trueFlow);
    rig.rawFlowSetpoint = 3.0f;
    rig.run(3.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.15f, 3.0f, rig.trueFlow);
    rig.rawFlowSetpoint = 0.5f;
    rig.run(3.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.10f, 0.5f, rig.trueFlow);
}

// Tight puck: pressure must be held at the ceiling, not stall below it and not run away above it.
void test_pressure_ceiling_is_held() {
    Rig rig;
    rig.puckConductance = 0.12f; // passes 1.08 ml/s at 9 bar, less than the 2 ml/s target
    rig.rawFlowSetpoint = 2.0f;
    rig.rawPressureSetpoint = 9.0f;
    rig.run(16.0f);
    char msg[96];
    snprintf(msg, sizeof(msg), "peak pressure %.2f bar", rig.maxPressure);
    TEST_ASSERT_TRUE_MESSAGE(rig.maxPressure < 9.8f, msg);
    snprintf(msg, sizeof(msg), "settled pressure %.2f bar (stock stalled ~2 bar low)", rig.pressure);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.25f, 9.0f, rig.pressure, msg);
    TEST_ASSERT_TRUE(rig.controller.isPressureLimiting());
    TEST_ASSERT_TRUE(rig.controller.getMeasuredFlow() < 1.5f); // the ceiling, not the 2 ml/s target, sets the flow
    TEST_ASSERT_FLOAT_WITHIN(0.15f, 0.12f * 9.0f, rig.trueFlow);
}

// Same, with the softer system (air in the headspace) stock assumes early in a shot.
void test_pressure_ceiling_soft_system() {
    Rig rig;
    rig.compliance = 6.0f;
    rig.puckConductance = 0.10f;
    rig.rawFlowSetpoint = 2.5f;
    rig.rawPressureSetpoint = 8.0f;
    rig.run(40.0f);
    TEST_ASSERT_TRUE(rig.maxPressure < 8.8f);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 8.0f, rig.pressure);
}

// Puck opens up after the ceiling held: flow returns to the target and pressure drops off the ceiling.
void test_releases_ceiling_when_puck_opens() {
    Rig rig;
    rig.puckConductance = 0.12f;
    rig.rawFlowSetpoint = 2.0f;
    rig.rawPressureSetpoint = 9.0f;
    rig.run(16.0f);
    TEST_ASSERT_TRUE(rig.controller.isPressureLimiting());
    rig.puckConductance = 0.6f; // channel / softening: 2 ml/s now passes at ~3.3 bar
    rig.run(8.0f);
    TEST_ASSERT_FALSE(rig.controller.isPressureLimiting());
    TEST_ASSERT_FLOAT_WITHIN(0.15f, 2.0f, rig.trueFlow);
    TEST_ASSERT_TRUE(rig.pressure < 5.0f);
}

// No ceiling (pressure setpoint 0) means no limiter at all.
// A flow phase whose profile gives no pressure gets the default ceiling (10 bar, meterlink.7): a target the puck
// cannot pass ends in a held 10 bar, not in the pump at 100 %.
void test_default_ceiling_without_pressure_setpoint() {
    Rig rig;
    rig.puckConductance = 0.12f;
    rig.rawFlowSetpoint = 2.0f;
    rig.rawPressureSetpoint = 0.0f;
    rig.run(20.0f);
    TEST_ASSERT_TRUE(rig.controller.isPressureLimiting());
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 10.0f, rig.pressure);
    TEST_ASSERT_TRUE_MESSAGE(rig.maxPressure < 11.0f, "default ceiling overshoot");
}

// The default ceiling must not touch a flush on an open group (15 ml/s at a few bar).
void test_default_ceiling_idle_on_flush() {
    Rig rig;
    rig.puckConductance = 4.0f; // ~3.75 bar at 15 ml/s
    rig.rawFlowSetpoint = 15.0f;
    rig.rawPressureSetpoint = 0.0f;
    rig.run(10.0f);
    TEST_ASSERT_FALSE(rig.controller.isPressureLimiting());
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 15.0f, rig.trueFlow);
}

// Fail-safe: stale meter data stops the pump at once; fresh data resumes the phase.
void test_fail_safe_without_measurement() {
    Rig rig;
    rig.rawFlowSetpoint = 2.0f;
    rig.rawPressureSetpoint = 9.0f;
    rig.run(3.0f);
    TEST_ASSERT_TRUE(rig.controllerOutput > 10.0f);
    rig.meterValid = false;
    rig.step();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, rig.controllerOutput);
    rig.run(1.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, rig.controllerOutput);
    rig.meterValid = true;
    rig.run(4.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.15f, 2.0f, rig.trueFlow);
}

// A phase asking for no flow (bloom) gives zero duty and leaves the loop reset.
void test_zero_target_is_zero_duty() {
    Rig rig;
    rig.rawFlowSetpoint = 2.0f;
    rig.rawPressureSetpoint = 9.0f;
    rig.run(2.0f);
    rig.rawFlowSetpoint = 0.0f;
    rig.step();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, rig.controllerOutput);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, rig.controller.getFlowLoopIntegral());
}

// The start duty pre-load shows up on the very first cycle (model-free head start).
void test_start_duty_preload() {
    Rig rig;
    FlowLoopGains g;
    g.startDuty = 0.25f;
    g.ff = 0.0f;
    rig.controller.setFlowLoopGains(g);
    rig.rawFlowSetpoint = 2.0f;
    rig.rawPressureSetpoint = 9.0f;
    rig.step();
    // first output = start duty + kp * (slewed setpoint ~ ramp*dt), i.e. essentially the start duty
    TEST_ASSERT_FLOAT_WITHIN(0.6f, 25.0f, rig.controllerOutput);
    rig.run(1.0f);
    TEST_ASSERT_TRUE(rig.controllerOutput > 25.0f); // and it climbs from there
}

// With feedforward enabled the first cycle uses the pump model; the loop still converges.
void test_feedforward_option() {
    Rig rig;
    FlowLoopGains g;
    g.ff = 1.0f;
    rig.controller.setFlowLoopGains(g);
    rig.rawFlowSetpoint = 2.0f;
    rig.rawPressureSetpoint = 9.0f;
    g.ramp = 0.0f; // no slew, so the first cycle sees the full target
    rig.controller.setFlowLoopGains(g);
    rig.step();
    // model duty at 0 bar for 2 ml/s: (2 + slip(0)) / (Q100(0) + slip(0)) = 8.325 / 29.98 = 27.8 %
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 27.8f + g.kp * 2.0f * 100.0f, rig.controllerOutput);
    rig.run(4.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.10f, 2.0f, rig.trueFlow);
}

// The flow target is slewed, so a step does not kick the pump: no overshoot beyond 10 %.
void test_setpoint_slew_limits_overshoot() {
    Rig rig;
    rig.rawFlowSetpoint = 1.0f;
    rig.rawPressureSetpoint = 9.0f;
    rig.run(3.0f);
    rig.maxFlow = 0.0f;
    rig.rawFlowSetpoint = 3.0f;
    rig.run(3.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.15f, 3.0f, rig.trueFlow);
    TEST_ASSERT_TRUE_MESSAGE(rig.maxFlow < 3.3f, "overshoot on a 1 -> 3 ml/s step");
    TEST_ASSERT_TRUE(rig.controller.getRampedFlowSetpoint() > 2.99f);
}


// Far below the ceiling the limiter must not touch the target: flow stays at target while pressure climbs.
void test_limiter_idle_far_from_ceiling() {
    Rig rig;
    rig.puckConductance = 0.12f;
    rig.rawFlowSetpoint = 2.0f;
    rig.rawPressureSetpoint = 9.0f;
    rig.run(3.0f); // pressure is a few bar by now, far from 9
    TEST_ASSERT_TRUE(rig.pressure > 1.0f && rig.pressure < 7.5f);
    TEST_ASSERT_FALSE(rig.controller.isPressureLimiting());
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 2.0f, rig.controller.getEffectiveFlowTarget());
    // the inner loop trails the target a little while pressure (and so slip) keeps rising; no limiter involved
    TEST_ASSERT_FLOAT_WITHIN(0.4f, 2.0f, rig.trueFlow);
}

// Ceiling lowered mid-shot (9 -> 3 bar): the pump must stop delivering at once, the puck drains the
// pressure down to the new ceiling, and it lands there without undershooting. On a vane pump "stop
// delivering" is any duty below the slip hold duty, so this checks the pump's flow rather than its duty;
// the undershoot check catches an integral parked deep in the slip band (what dropped shot 292).
void test_ceiling_lowered_mid_shot() {
    Rig rig;
    rig.puckConductance = 0.12f;
    rig.rawFlowSetpoint = 2.0f;
    rig.rawPressureSetpoint = 9.0f;
    rig.run(16.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 9.0f, rig.pressure);
    rig.rawPressureSetpoint = 3.0f;
    rig.run(0.5f);
    TEST_ASSERT_TRUE_MESSAGE(rig.trueFlow < 0.05f, "pump should deliver nothing right after the ceiling drops");
    // the puck drains the system (tau = C/g = 11.7 s here); the pump adds next to nothing
    float pPrev = rig.pressure;
    for (int i = 0; i < 8; i++) {
        rig.run(1.0f);
        TEST_ASSERT_TRUE(rig.trueFlow < 0.25f);
        TEST_ASSERT_TRUE(rig.pressure < pPrev);
        pPrev = rig.pressure;
    }
    TEST_ASSERT_TRUE(rig.pressure < 5.0f);
    float lo = 99.0f;
    for (int i = 0; i < 60 * 30; i++) {
        rig.step();
        lo = std::min(lo, rig.pressure);
    }
    char msg[64];
    snprintf(msg, sizeof(msg), "undershoot to %.2f bar under a 3 bar ceiling", lo);
    TEST_ASSERT_TRUE_MESSAGE(lo > 2.8f, msg);
    TEST_ASSERT_FLOAT_WITHIN(0.15f, 3.0f, rig.pressure);
    TEST_ASSERT_TRUE(rig.controller.isPressureLimiting());
}

// Meter stuck at 0 while lines keep coming: the flow PI drives the pump up, the ceiling PI still holds
// pressure. On the soft system (C = 1.4 ml/bar) with the default gains this costs one overshoot of about
// 1.5-2 bar, still well under the 12.5 bar hard cutoff, bled off by the ceiling PI's integral (lim ki) over
// ~20 s; on a stiff system there is none.
void test_stuck_meter_backstop() {
    for (float c : {1.4f, 0.25f}) {
        Rig rig;
        rig.compliance = c;
        rig.puckConductance = 0.05f;
        rig.meterStuckAtZero = true;
        rig.rawFlowSetpoint = 2.0f;
        rig.rawPressureSetpoint = 9.0f;
        rig.run(25.0f);
        char msg[64];
        snprintf(msg, sizeof(msg), "C %.2f: peak %.2f bar with a stuck meter", c, rig.maxPressure);
        TEST_ASSERT_TRUE_MESSAGE(rig.maxPressure < (c > 1.0f ? 11.0f : 9.3f), msg);
        TEST_ASSERT_FLOAT_WITHIN(0.3f, 9.0f, rig.pressure);
    }
}

// Choked puck (almost nothing passes): pressure must park at the ceiling, no runaway, no stall.
void test_choked_puck() {
    Rig rig;
    rig.puckConductance = 0.01f;
    rig.rawFlowSetpoint = 2.0f;
    rig.rawPressureSetpoint = 9.0f;
    rig.run(15.0f);
    TEST_ASSERT_TRUE(rig.maxPressure < 9.6f);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 9.0f, rig.pressure);
    TEST_ASSERT_TRUE(rig.trueFlow < 0.3f);
}

// Flow phase starting with the system already above its ceiling: no pumping until pressure is back under it.
void test_start_above_ceiling() {
    Rig rig;
    rig.puckConductance = 0.05f;
    rig.pressure = 6.0f;
    rig.rawPressure = 6.0f;
    rig.rawFlowSetpoint = 2.0f;
    rig.rawPressureSetpoint = 3.0f;
    for (int i = 0; i < 13; i++) {
        rig.run(0.5f);
        TEST_ASSERT_TRUE(rig.trueFlow < 0.05f); // duty below the slip hold duty: the pump delivers nothing
    }
    TEST_ASSERT_TRUE(rig.pressure < 6.0f * std::exp(-6.5f / 28.0f) + 0.2f); // draining through the puck alone
}

// Shot 292: a pressure phase holds 9 bar, then a 2 ml/s flow phase with a 9 bar ceiling follows on a
// puck that passes less than 2 ml/s at 9 bar. The old limiter let pressure fall to 5-6 bar here, because
// its backstop drove the flow integrator far below the duty that only covers the pump's slip. With the
// override PI the hand-over is bumpless and the pressure stays on the ceiling.
void test_flow_phase_after_pressure_phase_holds_ceiling() {
    Rig rig;
    rig.compliance = 0.25f; // purged, stiff system
    rig.sqrtPuck = true;
    rig.puckConductance = 0.15f; // 1.35 ml/s at 9 bar
    // the pressure phase has been holding 9 bar: its duty covers slip plus the puck (61.8 %)
    rig.pressure = rig.rawPressure = 9.0f;
    rig.controllerOutput = 100.0f * (slip(9.0f) + 0.15f * 3.0f * 3.0f) / (fullDriveFlow(9.0f) + slip(9.0f));
    rig.dutyEff = rig.controllerOutput / 100.0f;
    rig.meterReading = 0.15f * 3.0f * 3.0f;
    rig.controller.initSetpointFilter(9.0f);
    rig.rawPressureSetpoint = 9.0f;
    rig.run(1.0f, PressureController::ControlMode::POWER); // settle the pressure filter, pump held as is
    rig.controllerOutput = 100.0f * rig.dutyEff;
    rig.rawFlowSetpoint = 2.0f;
    float lo = 99.0f, hi = 0.0f;
    for (int i = 0; i < 60 * 20; i++) {
        rig.step();
        lo = std::min(lo, rig.pressure);
        if (i > 60 * 10)
            hi = std::max(hi, rig.pressure);
    }
    char msg[80];
    snprintf(msg, sizeof(msg), "pressure fell to %.2f bar after the hand-over", lo);
    TEST_ASSERT_TRUE_MESSAGE(lo > 8.4f, msg);
    TEST_ASSERT_TRUE(hi < 9.2f);
    TEST_ASSERT_FLOAT_WITHIN(0.15f, 9.0f, rig.pressure);
    TEST_ASSERT_TRUE(rig.controller.isPressureLimiting());
}

// FLOW -> POWER -> FLOW: the second phase re-arms (start duty pre-load, slew from the running flow).
void test_mode_round_trip_rearms() {
    Rig rig;
    rig.rawFlowSetpoint = 2.0f;
    rig.rawPressureSetpoint = 9.0f;
    rig.run(3.0f);
    TEST_ASSERT_TRUE(rig.controller.getFlowLoopIntegral() > 0.0f);
    rig.controller.resetFlowLoop(); // what DimmedPump::loop does on the FLOW -> POWER edge
    rig.controllerOutput = 0.0f;
    rig.run(2.0f, PressureController::ControlMode::POWER);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, rig.controller.getFlowLoopIntegral());
    rig.step();
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 20.0f, rig.controllerOutput); // pre-load again
    rig.run(4.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.15f, 2.0f, rig.trueFlow);
}

// Puck in sqrt(P) (closer to a real puck) with the stiff system: same ceiling behaviour.
void test_sqrt_puck_ceiling() {
    Rig rig;
    rig.sqrtPuck = true;
    rig.puckConductance = 0.12f;
    rig.rawFlowSetpoint = 2.0f;
    rig.rawPressureSetpoint = 9.0f;
    rig.run(20.0f);
    TEST_ASSERT_TRUE(rig.maxPressure < 9.5f);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 9.0f, rig.pressure);
}

// Pure PRESSURE mode is untouched by the fork: identical output with the flow loop enabled or not.
void test_pressure_mode_unchanged() {
    Rig withLink;
    Rig stock;
    stock.controller.enableMeasuredFlowControl(false);
    for (Rig *r : {&withLink, &stock}) {
        r->puckConductance = 0.15f;
        r->rawFlowSetpoint = 0.0f;
        r->rawPressureSetpoint = 9.0f;
    }
    for (int i = 0; i < 60 * 8; i++) {
        withLink.step(PressureController::ControlMode::PRESSURE);
        stock.step(PressureController::ControlMode::PRESSURE);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, stock.controllerOutput, withLink.controllerOutput);
    }
}

// Telemetry: with a live meter the exported pump flow follows the measurement, not the model.
void test_exported_flow_is_measured() {
    Rig rig;
    rig.rawFlowSetpoint = 2.0f;
    rig.rawPressureSetpoint = 9.0f;
    rig.run(4.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.15f, rig.meterReading, rig.controller.getPumpFlowRate());
}

// Pump dead zone: with gains.deadZone set, the loop never sends a pump power between 0 and the dead zone
// (the band where the Velofuso does not turn), and still tracks the target and holds a pressure ceiling.
void test_dead_zone_never_parks_the_pump_in_it() {
    for (float ceiling : {0.0f, 9.0f}) {
        Rig rig;
        FlowLoopGains g;
        g.deadZone = 0.25f;
        rig.controller.setFlowLoopGains(g);
        rig.puckConductance = ceiling > 0.0f ? 0.12f : 1e6f; // tight puck under a ceiling, else open group
        rig.rawFlowSetpoint = 2.0f;
        rig.rawPressureSetpoint = ceiling;
        for (int i = 0; i < 60 * 20; i++) {
            rig.step();
            char msg[80];
            snprintf(msg, sizeof(msg), "pump power %.2f %% inside the 25 %% dead zone", rig.controllerOutput);
            TEST_ASSERT_TRUE_MESSAGE(rig.controllerOutput == 0.0f || rig.controllerOutput >= 25.0f - 1e-3f, msg);
        }
        if (ceiling > 0.0f) {
            TEST_ASSERT_FLOAT_WITHIN(0.25f, 9.0f, rig.pressure);
        } else {
            TEST_ASSERT_FLOAT_WITHIN(0.10f, 2.0f, rig.trueFlow);
        }
    }
}

// Low-power band (meterlink.10): half gain below the knee still tracks a low target, never enters the dead zone,
// and can still drive the pump to 100 % (u runs past 1 with the knee).
void test_knee_tracks_and_reaches_full_power() {
    Rig rig;
    FlowLoopGains g;
    g.deadZone = 0.10f;
    g.knee = 0.25f;
    g.kneeGain = 0.5f;
    rig.controller.setFlowLoopGains(g);
    rig.puckConductance = 1e6f; // open group
    rig.rawFlowSetpoint = 2.0f;
    rig.rawPressureSetpoint = 0.0f;
    for (int i = 0; i < 60 * 8; i++) {
        rig.step();
        TEST_ASSERT_TRUE(rig.controllerOutput == 0.0f || rig.controllerOutput >= 10.0f - 1e-3f);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.10f, 2.0f, rig.trueFlow);
    rig.rawFlowSetpoint = 60.0f; // more than the pump can give: the loop must end at full power
    rig.run(8.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 100.0f, rig.controllerOutput);
}

// A start duty below the dead zone starts at its edge, and the flow loop off (no target) is still 0 %.
// (The rig pump delivers nothing below 21 % at 0 bar, so a 20 % dead zone is a correct setting for it.)
void test_dead_zone_start_and_off() {
    Rig rig;
    FlowLoopGains g;
    g.startDuty = 0.10f;
    g.deadZone = 0.20f;
    rig.controller.setFlowLoopGains(g);
    rig.rawFlowSetpoint = 2.0f;
    rig.rawPressureSetpoint = 9.0f;
    rig.step();
    TEST_ASSERT_TRUE(rig.controllerOutput >= 20.0f && rig.controllerOutput < 22.0f);
    rig.run(4.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.10f, 2.0f, rig.trueFlow);
    rig.rawFlowSetpoint = 0.0f;
    rig.step();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, rig.controllerOutput);
}

// No stall (meterlink.4): with a dead zone set, a flow target below what the pump gives at its slowest speed runs the
// pump at that speed. Before, the loop switched the pump off and on around the target (the pulses of flush 301).
// The rig pump starts delivering at 21 % on an open group, so a 25 % dead zone gives ~1.2 ml/s at the slowest speed.
void test_dead_zone_no_stall_below_min_flow() {
    Rig rig;
    FlowLoopGains g;
    g.deadZone = 0.25f;
    rig.controller.setFlowLoopGains(g);
    rig.rawFlowSetpoint = 0.5f; // below the slowest-speed flow
    rig.rawPressureSetpoint = 0.0f;
    rig.run(1.0f);
    float lo = 1e9f, hi = -1e9f, fmin = 1e9f, fmax = -1e9f;
    for (int i = 0; i < 60 * 8; i++) {
        rig.step();
        lo = std::min(lo, rig.controllerOutput);
        hi = std::max(hi, rig.controllerOutput);
        fmin = std::min(fmin, rig.trueFlow);
        fmax = std::max(fmax, rig.trueFlow);
    }
    char msg[96];
    snprintf(msg, sizeof(msg), "pump power %.2f..%.2f %%, flow %.2f..%.2f ml/s", lo, hi, fmin, fmax);
    TEST_ASSERT_TRUE_MESSAGE(lo >= 25.0f - 1e-3f, msg);          // never off
    TEST_ASSERT_TRUE_MESSAGE(hi <= 25.0f + 0.5f, msg);           // parked at the slowest speed
    TEST_ASSERT_TRUE_MESSAGE(fmax - fmin < 0.05f, msg);          // steady flow, no pulses
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.1f, 1.17f, rig.trueFlow, msg);
    // A target the pump can reach is tracked as before.
    rig.rawFlowSetpoint = 2.0f;
    rig.run(4.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.10f, 2.0f, rig.trueFlow);
    // Zero target still means off.
    rig.rawFlowSetpoint = 0.0f;
    rig.step();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, rig.controllerOutput);
}

// The pressure ceiling may still stop the pump when even its slowest speed pushes the pressure past the ceiling
// (here 25 % holds ~0.8 bar against the puck, the ceiling is 0.5 bar).
void test_dead_zone_ceiling_still_stops_the_pump() {
    Rig rig;
    FlowLoopGains g;
    g.deadZone = 0.25f;
    rig.controller.setFlowLoopGains(g);
    rig.puckConductance = 0.1f;
    rig.rawFlowSetpoint = 0.5f;
    rig.rawPressureSetpoint = 0.5f;
    rig.run(3.0f);
    bool sawOff = false;
    float pmax = 0.0f;
    for (int i = 0; i < 60 * 10; i++) {
        rig.step();
        if (rig.controllerOutput == 0.0f)
            sawOff = true;
        TEST_ASSERT_TRUE(rig.controllerOutput == 0.0f || rig.controllerOutput >= 25.0f - 1e-3f);
        pmax = std::max(pmax, rig.pressure);
    }
    TEST_ASSERT_TRUE_MESSAGE(sawOff, "the ceiling never stopped the pump");
    char msg[64];
    snprintf(msg, sizeof(msg), "max pressure %.2f bar over a 0.5 bar ceiling", pmax);
    TEST_ASSERT_TRUE_MESSAGE(pmax < 0.75f, msg);
}

// The hard cutoff stops the pump with a dead zone too, and stays off for the rest of the phase (meterlink.7).
// A ceiling above the cutoff (14 bar) and a closed outlet get the pressure there.
void test_dead_zone_hard_cutoff() {
    Rig rig;
    FlowLoopGains g;
    g.deadZone = 0.25f;
    rig.controller.setFlowLoopGains(g);
    rig.puckConductance = 0.0f;
    rig.rawFlowSetpoint = 2.0f;
    rig.rawPressureSetpoint = 14.0f;
    bool sawOff = false;
    int transitions = 0;
    bool lastOff = false;
    for (int i = 0; i < 60 * 30; i++) {
        rig.step();
        const bool off = rig.controllerOutput == 0.0f;
        if (rig.controller.getFilteredPressure() > 12.5f && off)
            sawOff = true;
        if (off != lastOff)
            transitions++;
        lastOff = off;
    }
    TEST_ASSERT_TRUE_MESSAGE(sawOff, "pump not stopped past the hard cutoff");
    char msg[64];
    snprintf(msg, sizeof(msg), "max pressure %.2f bar", rig.maxPressure);
    TEST_ASSERT_TRUE_MESSAGE(rig.maxPressure < 13.5f, msg);
    TEST_ASSERT_TRUE(rig.controller.isCutoffLatched());
    TEST_ASSERT_EQUAL_MESSAGE(1, transitions, "the cutoff must latch, not cycle");
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, rig.controllerOutput);
    // the next phase (zero flow resets the loop) runs again
    rig.rawFlowSetpoint = 0.0f;
    rig.step();
    TEST_ASSERT_FALSE(rig.controller.isCutoffLatched());
    rig.pressure = rig.rawPressure = 5.0f;
    rig.rawFlowSetpoint = 2.0f;
    rig.rawPressureSetpoint = 9.0f;
    rig.run(1.0f);
    TEST_ASSERT_TRUE(rig.controllerOutput > 0.0f);
}

// Re-arming under pressure (meter data back after a dropout, or a flow phase after a zero-flow phase at 9 bar)
// must not hand the pump to the ceiling PI while the pressure is well under the ceiling: meterlink.6 sagged to
// 5.5 bar and never recovered within 12 s in this scenario.
void test_rearm_under_pressure_recovers() {
    for (int scenario = 0; scenario < 2; scenario++) {
        Rig rig;
        rig.puckConductance = 0.12f;
        rig.rawFlowSetpoint = 2.0f;
        rig.rawPressureSetpoint = 9.0f;
        rig.run(16.0f);
        if (scenario == 0) { // 1 s without meter data
            rig.meterValid = false;
            rig.run(1.0f);
            rig.meterValid = true;
        } else { // 2 s zero-flow phase
            rig.rawFlowSetpoint = 0.0f;
            rig.run(2.0f);
            rig.rawFlowSetpoint = 2.0f;
        }
        const float pStart = rig.pressure;
        float pMin = 99.0f, backAt = -1.0f;
        for (int i = 0; i < 60 * 8; i++) {
            rig.step();
            pMin = std::min(pMin, rig.pressure);
            if (backAt < 0.0f && rig.pressure > 8.7f)
                backAt = i / 60.0f;
        }
        char msg[96];
        snprintf(msg, sizeof(msg), "scenario %d: restart at %.2f bar, min %.2f bar, back over 8.7 bar after %.1f s", scenario, pStart,
                 pMin, backAt);
        TEST_ASSERT_TRUE_MESSAGE(pMin > pStart - 1.0f, msg);
        TEST_ASSERT_TRUE_MESSAGE(backAt >= 0.0f && backAt < 5.0f, msg);
        TEST_ASSERT_TRUE_MESSAGE(rig.maxPressure < 9.5f, msg);
    }
}

// Gains that arrive during a flow phase are applied at the next reset, not mid-phase (meterlink.7): a dead-zone
// change re-maps the loop output and would otherwise jump the pump.
void test_gains_deferred_during_phase() {
    Rig rig;
    rig.rawFlowSetpoint = 2.0f;
    rig.rawPressureSetpoint = 9.0f;
    rig.run(4.0f);
    const float before = rig.controllerOutput;
    FlowLoopGains g;
    g.deadZone = 0.25f;
    rig.controller.setFlowLoopGains(g);
    rig.step();
    TEST_ASSERT_FLOAT_WITHIN(0.5f, before, rig.controllerOutput);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.25f, rig.controller.getFlowLoopGains().deadZone); // reported as requested
    rig.rawFlowSetpoint = 0.0f; // next phase resets the loop and takes the gains
    rig.step();
    rig.rawFlowSetpoint = 2.0f;
    rig.step();
    TEST_ASSERT_TRUE(rig.controllerOutput >= 25.0f); // dead zone 25 % in force
    // outside a phase they apply at once
    FlowLoopGains g2;
    g2.deadZone = 0.10f;
    rig.rawFlowSetpoint = 0.0f;
    rig.step();
    rig.controller.setFlowLoopGains(g2);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.10f, rig.controller.getFlowLoopGains().deadZone);
}

// Max's machine idles at 12.5 bar (trapped water expanding against the relief valve). A flush or a shot started
// from that state reads the cutoff pressure for the first few hundred ms, until the open valve has vented it. The
// cutoff must hold the pump off meanwhile but not latch: once the pressure is down the flush has to run.
void test_trapped_idle_pressure_does_not_latch_cutoff() {
    Rig rig;
    rig.puckConductance = 4.0f; // open group: ~3.75 bar at 15 ml/s
    rig.pressure = rig.rawPressure = 12.6f;
    rig.rawFlowSetpoint = 15.0f;
    rig.rawPressureSetpoint = 0.0f; // a flush profile: no ceiling of its own
    // the simulated rig vents the trapped pressure through the "puck" within a few cycles
    rig.step();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, rig.controllerOutput); // held off while over the cutoff
    rig.run(6.0f);
    TEST_ASSERT_FALSE(rig.controller.isCutoffLatched());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 15.0f, rig.trueFlow); // the flush runs
    // and once the phase has been below 12 bar, a pump-driven rise past 12.5 does latch
    rig.puckConductance = 0.0f; // outlet sealed
    rig.rawPressureSetpoint = 14.0f;
    rig.run(20.0f);
    TEST_ASSERT_TRUE(rig.controller.isCutoffLatched());
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, rig.controllerOutput);
}

// A cold start with the pressure already past the ceiling does not pump until it is back under it.
void test_cold_start_above_ceiling_waits() {
    Rig rig;
    rig.puckConductance = 0.02f;
    rig.pressure = rig.rawPressure = 3.0f;
    rig.rawFlowSetpoint = 0.4f;
    rig.rawPressureSetpoint = 2.0f;
    float maxDuty = 0.0f;
    for (int i = 0; i < 60 * 10; i++) {
        rig.step();
        if (rig.pressure > 2.3f)
            maxDuty = std::max(maxDuty, rig.controllerOutput);
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, maxDuty);
}

// Diagnostics getters used by the $D line.
// Shot 730, Fill Headspace: 6 ml/s asked, pump off before, no flow on the meter for 1.75 s. Max's gains.
static float fillPeak(float holdRate, float delay, float *powerAtFirstFlow = nullptr, float *settled = nullptr,
                      float trappedBar = 0.0f) {
    Rig rig;
    rig.pressure = trappedBar; // what the sensor reads when the shot starts, vented through the open valve
    FlowLoopGains g;
    g.kp = 0.025f;
    g.ki = 0.075f;
    g.startDuty = 0.20f;
    g.deadZone = 0.10f;
    rig.controller.setFlowLoopGains(g);
    rig.controller.setStartHoldRate(holdRate);
    rig.puckConductance = 6.0f; // headspace filling: 6 ml/s at 1 bar
    rig.startDelay = delay;
    rig.rawFlowSetpoint = 6.0f;
    rig.rawPressureSetpoint = 2.0f;
    rig.run(delay);
    if (powerAtFirstFlow)
        *powerAtFirstFlow = rig.controllerOutput;
    rig.run(6.0f);
    if (settled)
        *settled = rig.trueFlow;
    return rig.maxFlow;
}

void test_start_hold_shot_730() {
    float pOld = 0, pNew = 0, endNew = 0;
    const float peakOld = fillPeak(0.0f, 1.75f, &pOld);
    const float peakNew = fillPeak(0.05f, 1.75f, &pNew, &endNew);
    printf("shot 730 start: power when the water comes %.0f %% -> %.0f %%, peak flow %.1f -> %.1f ml/s, end %.2f\n", pOld, pNew,
           peakOld, peakNew, endNew);
    TEST_ASSERT_TRUE(pOld > 60.0f);              // what the machine did: wound up
    TEST_ASSERT_TRUE(pNew > 20.0f && pNew < 32.0f); // 20 % + 1.75 s at 5 %/s of the range above the dead zone
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 6.0f, endNew);
    TEST_ASSERT_TRUE(peakOld > 9.0f);
    TEST_ASSERT_TRUE(peakNew < 6.6f);
}

// Shot 733: the shot starts on trapped pressure. The hold must still come, once the pressure has vented.
void test_start_hold_after_trapped_pressure() {
    float pOld = 0, pNew = 0, endNew = 0;
    const float peakOld = fillPeak(0.0f, 1.0f, &pOld, nullptr, 7.0f);
    const float peakNew = fillPeak(0.05f, 1.0f, &pNew, &endNew, 7.0f);
    printf("trapped 7 bar, water after 1.0 s: power %.0f %% -> %.0f %%, peak flow %.1f -> %.1f ml/s, end %.2f\n", pOld, pNew, peakOld,
           peakNew, endNew);
    TEST_ASSERT_TRUE(pOld > 33.0f);
    TEST_ASSERT_TRUE(pNew < 27.0f);
    TEST_ASSERT_TRUE(peakNew < 6.6f);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 6.0f, endNew);
}

// Shot 735: the fill crept at 2.9-3.9 ml/s with the ceiling PI in charge at 0.5 bar under a 2 bar ceiling.
// Replays Fill Headspace (6 ml/s, 2 bar, until 1 bar) and Start Saturate (3 ml/s, 2 bar): the headspace takes 25 ml,
// then the puck closes over about 3 s and the 2 bar ceiling has to hold.
struct FillResult {
    float flowAt3s = 0.0f, fillSeconds = 0.0f, peakFlow = 0.0f, peakBar = 0.0f, endBar = 0.0f;
};
static FillResult replayFill(float freeGain, float surge) {
    Rig rig;
    FlowLoopGains g;
    g.kp = 0.05f;
    g.ki = 0.15f;
    g.startDuty = 0.20f;
    g.deadZone = 0.10f;
    g.knee = 0.25f;
    rig.controller.setFlowLoopGains(g);
    rig.controller.setCeilingFreeGain(freeGain);
    rig.measuredPump = true;
    rig.surge = surge;
    rig.startDelay = 0.8f;
    rig.rawFlowSetpoint = 6.0f;
    rig.rawPressureSetpoint = 2.0f;
    FillResult r;
    float volume = 0.0f, closing = 0.0f;
    bool saturate = false;
    printf("free gain %.1f surge %.0f:", freeGain, surge);
    for (int i = 0; i < 60 * 25; i++) {
        volume += rig.trueFlow * Rig::kDt;
        if (volume > 20.0f)
            closing += Rig::kDt;
        rig.puckConductance = 0.35f + 7.65f * std::exp(-closing / 1.0f);
        rig.step();
        if (i == 60 * 3)
            r.flowAt3s = rig.trueFlow;
        if (rig.t > rig.startDelay + 0.6f)
            r.peakFlow = std::max(r.peakFlow, rig.trueFlow);
        if (!saturate && rig.pressure >= 1.0f && volume > 20.0f) {
            saturate = true;
            r.fillSeconds = rig.t;
            rig.rawFlowSetpoint = 3.0f;
        }
        if (i % 30 == 29 && i < 60 * 15)
            printf(" %.0f/%.1f/%.1f%s", rig.controllerOutput, rig.trueFlow, rig.pressure, rig.controller.isPressureLimiting() ? "L" : "");
    }
    r.peakBar = rig.maxPressure;
    r.endBar = rig.pressure;
    printf("\nfree gain %.1f surge %.0f: %.1f ml/s at 3 s, fill %.1f s, peak %.1f ml/s, peak %.2f bar, end %.2f bar\n", freeGain, surge,
           r.flowAt3s, r.fillSeconds, r.peakFlow, r.peakBar, r.endBar);
    return r;
}

void test_fill_reaches_target_shot_735() {
    replayFill(0.0f, 0.0f);
    const FillResult was = replayFill(0.0f, 6.0f);
    replayFill(0.5f, 0.0f);
    const FillResult now = replayFill(0.5f, 6.0f);
    TEST_ASSERT_TRUE(was.flowAt3s < 4.0f); // what the machine did
    TEST_ASSERT_TRUE(now.flowAt3s > 5.0f);
    TEST_ASSERT_TRUE(now.peakFlow < 6.9f);
    TEST_ASSERT_TRUE(now.fillSeconds < was.fillSeconds - 1.5f);
    TEST_ASSERT_TRUE(now.peakBar < 2.6f);
    TEST_ASSERT_FLOAT_WITHIN(0.15f, 2.0f, now.endBar);
}

// Extraction Start (2 -> 9 bar in 5 s, 6 ml/s limit) after Start Saturate, then 9 bar held: shots 730 / 733 / 735 / 738.
struct RampResult {
    float minPower = 100.0f, minBar = 99.0f, barAt2s = 0.0f, barAt5s = 0.0f, peakBar = 0.0f, endBar = 0.0f;
    float exitBar = 0.0f, exitTime = 0.0f, maxFlow = 0.0f; // Extraction Start ends after 10 ml, at 4 ml/s or after 5 s
};
static RampResult replayRamp(float tau, float puck, float targetTo = 9.0f, float rampSeconds = 5.0f, float before = 2.0f, bool print = false,
                             float rampFrom = 0.0f) {
    Rig rig;
    FlowLoopGains g;
    g.kp = 0.05f;
    g.ki = 0.15f;
    g.deadZone = 0.10f;
    g.knee = 0.25f;
    rig.controller.setFlowLoopGains(g);
    rig.controller.setHandoverTau(tau);
    rig.controller.setGains(0.05f, 3.5f, 0.05f); // Max's BLDC pressure gains and pump model
    rig.controller.setPumpFlowPolyCoeffs(0.0f, 0.122f, -2.7966f, 26.1908f);
    rig.controller.setPumpSlipPolyCoeffs(0.0f, -0.122f, 2.7966f, 0.3062f);
    rig.measuredPump = true;
    rig.sqrtPuck = true;
    rig.puckConductance = puck / 3.0f; // ml/s per sqrt(bar)
    rig.rawFlowSetpoint = 3.0f;
    rig.rawPressureSetpoint = before;
    rig.run(12.0f);
    RampResult r;
    const float from = rampFrom > 0.0f ? rampFrom : before; // the target can start under the ceiling of the phase before
    float volume = 0.0f;
    rig.rawFlowSetpoint = 6.0f;
    rig.maxPressure = 0.0f;
    if (print)
        printf("tau %.0f puck %.2f, before %.0f%%/%.1f:", tau, puck, rig.controllerOutput, rig.pressure);
    for (int i = 0; i < 60 * 20; i++) {
        const float x = rampSeconds > 0.0f ? std::min(1.0f, i / (60.0f * rampSeconds)) : 1.0f;
        rig.rawPressureSetpoint = from + (targetTo - from) * x;
        rig.step(PressureController::ControlMode::PRESSURE);
        volume += rig.trueFlow * Rig::kDt;
        if (r.exitTime == 0.0f) {
            r.maxFlow = std::max(r.maxFlow, rig.trueFlow);
            if (volume >= 10.0f || rig.meterReading >= 4.0f || i >= 60 * 5) {
                r.exitTime = i / 60.0f;
                r.exitBar = rig.pressure;
            }
        }
        if (i < 60 * 3) {
            r.minPower = std::min(r.minPower, rig.controllerOutput);
            r.minBar = std::min(r.minBar, rig.pressure);
        }
        if (i == 60 * 2)
            r.barAt2s = rig.pressure;
        if (i == 60 * 5)
            r.barAt5s = rig.pressure;
        if (print && i % 15 == 14 && i < 60 * 8)
            printf(" %.0f/%.1f", rig.controllerOutput, rig.pressure);
    }
    r.peakBar = rig.maxPressure;
    r.endBar = rig.pressure;
    printf("%stau %.0f puck %.2f to %.0f bar in %.0f s: min power %.0f %%, min %.2f bar, 2 s %.2f, 5 s %.2f, peak %.2f, end %.2f; phase ends at %.1f s with %.2f bar, flow up to %.1f\n",
           print ? "\n" : "", tau, puck, targetTo, rampSeconds, r.minPower, r.minBar, r.barAt2s, r.barAt5s, r.peakBar, r.endBar, r.exitTime,
           r.exitBar, r.maxFlow);
    return r;
}

void test_pressure_phase_takes_over_running_power() {
    const RampResult was = replayRamp(0.0f, 0.6f, 9.0f, 5.0f, 2.0f, true), now = replayRamp(3.0f, 0.6f, 9.0f, 5.0f, 2.0f, true);
    TEST_ASSERT_TRUE(was.minPower < 1.0f); // what the machine did: 0 %, 5.0-5.5 bar when the phase ended
    TEST_ASSERT_FLOAT_WITHIN(0.6f, 5.3f, was.exitBar);
    TEST_ASSERT_TRUE(now.minPower > 30.0f);
    TEST_ASSERT_TRUE(now.minBar > 1.9f);
    TEST_ASSERT_TRUE(now.barAt2s > was.barAt2s + 0.7f);
    // Each target is reached at least as well as before, and never overshot by more than 0.3 bar. (The stock loop alone
    // stays well below its target on an open puck; with the power taken over it gets into the range of its integral.)
    auto check = [](const RampResult &a, const RampResult &b, float to) {
        TEST_ASSERT_TRUE(b.peakBar < std::max(a.peakBar, to) + 0.3f);
        TEST_ASSERT_TRUE(std::fabs(b.endBar - to) < std::fabs(a.endBar - to) + 0.1f);
    };
    for (float puck : {0.1f, 0.3f, 0.45f, 0.6f, 0.9f}) // choked to coarse
        check(replayRamp(0.0f, puck), replayRamp(3.0f, puck), 9.0f);
    for (float to : {2.0f, 3.0f, 6.0f}) // constant target straight after the flow phase
        check(replayRamp(0.0f, 0.6f, to, 0.0f), replayRamp(3.0f, 0.6f, to, 0.0f), to);
    // a flow phase near 9 bar followed by a lower pressure target: the power has to go down as before
    const RampResult a = replayRamp(0.0f, 0.45f, 5.0f, 0.0f, 9.0f), b = replayRamp(3.0f, 0.45f, 5.0f, 0.0f, 9.0f);
    check(a, b, 5.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, a.barAt2s, b.barAt2s);
}

// Shot 742 (.30): Start Saturate ran at its 2 bar ceiling (2.1-2.2 bar), Stabilize Saturate (1.8 bar) was skipped, so
// Extraction Start ramped from 1.8 bar: 0.3-0.4 bar under the pressure. .30 threw the power away there (39 -> 8 %).
void test_pressure_phase_target_starts_below_pressure() {
    for (float ceiling : {2.1f, 2.2f, 2.3f})
        for (float puck : {0.3f, 0.45f, 0.6f}) {
            const RampResult was = replayRamp(0.0f, puck, 9.0f, 5.0f, ceiling, false, 1.8f);
            const RampResult now = replayRamp(3.0f, puck, 9.0f, 5.0f, ceiling, ceiling == 2.2f && puck == 0.45f, 1.8f);
            TEST_ASSERT_TRUE(now.minPower > 20.0f);
            TEST_ASSERT_TRUE(now.minBar > ceiling - 0.35f);
            TEST_ASSERT_TRUE(now.barAt2s > was.barAt2s + 0.5f);
            TEST_ASSERT_TRUE(now.peakBar < 9.3f);
        }
}

// Shots 757 / 769 (Linea Micra profile, pressure phases only): 6 s at 3 bar into the headspace, 3 s ramp to 9, 9 bar,
// then 6 s down to 6. The pressure stood at 6.1-6.3 bar because the integral only works from 6.3 bar.
struct PressureProfile {
    float at14s = 0.0f, at20s = 0.0f, reached = 0.0f, peak = 0.0f, fillPower = 0.0f, endBar = 0.0f;
};
static PressureProfile pressureProfile(float puck, bool meter = true, bool print = false) {
    Rig rig;
    rig.controller.setGains(0.05f, 3.5f, 0.05f);
    rig.controller.setPumpFlowPolyCoeffs(0.0f, 0.122f, -2.7966f, 26.1908f);
    rig.controller.setPumpSlipPolyCoeffs(0.0f, -0.122f, 2.7966f, 0.3062f);
    rig.measuredPump = true;
    rig.sqrtPuck = true;
    rig.meterValid = meter;
    PressureProfile r;
    float volume = 0.0f;
    for (int i = 0; i < 60 * 45; i++) {
        const float t = i / 60.0f;
        rig.rawPressureSetpoint = t < 6.0f    ? 3.0f
                                  : t < 9.0f  ? 3.0f + 2.0f * (t - 6.0f)
                                  : t < 30.0f ? 9.0f
                                              : std::max(6.0f, 9.0f - 0.5f * (t - 30.0f));
        // headspace: the first 28 ml pass at about 1 bar, then the puck closes over the next 20 ml
        const float shut = std::clamp((volume - 28.0f) / 20.0f, 0.0f, 1.0f);
        rig.puckConductance = (6.0f + (puck - 6.0f) * shut) / 3.0f;
        rig.step(PressureController::ControlMode::PRESSURE);
        volume += rig.trueFlow * Rig::kDt;
        if (i == 60 * 5)
            r.fillPower = rig.controllerOutput;
        if (i == 60 * 14)
            r.at14s = rig.pressure;
        if (i == 60 * 20)
            r.at20s = rig.pressure;
        if (r.reached == 0.0f && rig.pressure >= 8.8f)
            r.reached = t;
        if (print && i % 60 == 59)
            printf(" %d:%.1f/%.0f/%.1f", i / 60 + 1, rig.pressure, rig.controllerOutput, rig.trueFlow);
    }
    r.peak = rig.maxPressure;
    r.endBar = rig.pressure;
    printf("%spuck %.2f meter %d: 14 s %.2f, 20 s %.2f, 8.8 bar at %.1f s, peak %.2f, end %.2f, fill power %.0f %%\n",
           print ? "\n" : "", puck, meter, r.at14s, r.at20s, r.reached, r.peak, r.endBar, r.fillPower);
    return r;
}

void test_pressure_phase_does_not_stall() {
    for (float puck : {0.2f, 0.3f, 0.45f, 0.65f, 0.8f, 1.0f}) { // choked to coarse, ml/s per sqrt(bar)
        const PressureProfile was = pressureProfile(puck, false), now = pressureProfile(puck, true, puck == 0.65f);
        TEST_ASSERT_TRUE(now.at20s > 8.6f);
        TEST_ASSERT_TRUE(now.reached > 0.0f && (was.reached == 0.0f || now.reached <= was.reached + 0.1f));
        TEST_ASSERT_TRUE(now.peak < 9.4f);
        TEST_ASSERT_FLOAT_WITHIN(0.4f, 6.0f, now.endBar);
        TEST_ASSERT_FLOAT_WITHIN(1.0f, was.fillPower, now.fillPower); // no wind-up while the headspace fills
    }
    TEST_ASSERT_TRUE(pressureProfile(0.65f, false).at20s < 6.8f); // what shot 757 did; also: no meter, no change
}

void test_start_hold_keeps_rising() { // a pump that gives nothing at the start power still gets more
    float p4 = 0, p8 = 0;
    fillPeak(0.05f, 4.0f, &p4);
    fillPeak(0.05f, 8.0f, &p8);
    TEST_ASSERT_TRUE(p4 > 35.0f && p8 > p4 + 15.0f);
}

void test_start_hold_no_delay_same_as_before() { // water at once: the hold ends in the first meter window
    const float a = fillPeak(0.0f, 0.0f), b = fillPeak(0.05f, 0.0f);
    printf("no delay: peak %.2f (off) / %.2f (hold)\n", a, b);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, a, b);
}

void test_diagnostics_getters() {
    Rig rig;
    rig.rawFlowSetpoint = 2.0f;
    rig.rawPressureSetpoint = 9.0f;
    rig.run(4.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.0f, rig.controller.getEffectiveFlowTarget());
    // model flow at the running power and pressure matches the rig's pump (same coefficients)
    TEST_ASSERT_FLOAT_WITHIN(0.15f, pumpFlow(rig.controllerOutput / 100.0f, rig.controller.getFilteredPressure()),
                             rig.controller.getModelPumpFlow(rig.controllerOutput));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, rig.controller.getModelPumpFlow(0.0f));
    // stock pressure loop: the integral term is reported while it holds a pressure
    Rig p;
    p.puckConductance = 0.3f;
    p.rawPressureSetpoint = 6.0f;
    p.rawFlowSetpoint = 0.0f;
    p.run(10.0f, PressureController::ControlMode::PRESSURE);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 6.0f, p.controller.getFilteredSetpoint());
    TEST_ASSERT_TRUE(p.controller.getPressureITerm() > 0.0f);
}

void setUp() {}
void tearDown() {}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_start_hold_shot_730);
    RUN_TEST(test_start_hold_after_trapped_pressure);
    RUN_TEST(test_fill_reaches_target_shot_735);
    RUN_TEST(test_pressure_phase_takes_over_running_power);
    RUN_TEST(test_pressure_phase_target_starts_below_pressure);
    RUN_TEST(test_pressure_phase_does_not_stall);
    RUN_TEST(test_start_hold_keeps_rising);
    RUN_TEST(test_start_hold_no_delay_same_as_before);
    RUN_TEST(test_open_group_tracks_target);
    RUN_TEST(test_follows_setpoint_change);
    RUN_TEST(test_pressure_ceiling_is_held);
    RUN_TEST(test_pressure_ceiling_soft_system);
    RUN_TEST(test_releases_ceiling_when_puck_opens);
    RUN_TEST(test_default_ceiling_without_pressure_setpoint);
    RUN_TEST(test_default_ceiling_idle_on_flush);
    RUN_TEST(test_fail_safe_without_measurement);
    RUN_TEST(test_zero_target_is_zero_duty);
    RUN_TEST(test_start_duty_preload);
    RUN_TEST(test_feedforward_option);
    RUN_TEST(test_setpoint_slew_limits_overshoot);
    RUN_TEST(test_limiter_idle_far_from_ceiling);
    RUN_TEST(test_ceiling_lowered_mid_shot);
    RUN_TEST(test_stuck_meter_backstop);
    RUN_TEST(test_choked_puck);
    RUN_TEST(test_start_above_ceiling);
    RUN_TEST(test_flow_phase_after_pressure_phase_holds_ceiling);
    RUN_TEST(test_mode_round_trip_rearms);
    RUN_TEST(test_sqrt_puck_ceiling);
    RUN_TEST(test_pressure_mode_unchanged);
    RUN_TEST(test_exported_flow_is_measured);
    RUN_TEST(test_dead_zone_never_parks_the_pump_in_it);
    RUN_TEST(test_dead_zone_start_and_off);
    RUN_TEST(test_dead_zone_no_stall_below_min_flow);
    RUN_TEST(test_dead_zone_ceiling_still_stops_the_pump);
    RUN_TEST(test_dead_zone_hard_cutoff);
    RUN_TEST(test_rearm_under_pressure_recovers);
    RUN_TEST(test_gains_deferred_during_phase);
    RUN_TEST(test_cold_start_above_ceiling_waits);
    RUN_TEST(test_trapped_idle_pressure_does_not_latch_cutoff);
    RUN_TEST(test_diagnostics_getters);
    RUN_TEST(test_knee_tracks_and_reaches_full_power);
    return UNITY_END();
}
