// Unit tests: the fork's screen rotation (maxa4turbo.20), src/display/drivers/common/ScreenRotation.h.
// Host-side, STL only - pio test -e native -f test_screen_rotation.
//
// The tests do not reuse the formulas of the header. They model the mount: a board turned clockwise by one quarter
// turn shows its panel pixel (px, py) to the viewer at (n - 1 - py, px), k turns are that step k times. What the
// viewer then sees has to be the upright frame LVGL drew, and a finger on a point of that upright frame has to come
// back as that point.

#include <unity.h>

#include <cstdint>
#include <vector>

#include "display/drivers/common/ScreenRotation.h"

namespace {

constexpr int16_t N = 466; // the round AMOLED

struct Pt {
    int16_t x;
    int16_t y;
};

// Where the viewer sees a panel pixel after the board was turned clockwise `turns` quarter turns.
Pt seenAt(int turns, int16_t n, Pt panel) {
    Pt p = panel;
    for (int i = 0; i < turns; i++)
        p = Pt{static_cast<int16_t>(n - 1 - p.y), p.x};
    return p;
}

// The panel frame as the driver builds it: strips of `stripRows` rows, the last one shorter.
std::vector<uint16_t> panelFrame(uint8_t turns, int16_t n, const std::vector<uint16_t> &logical, int16_t stripRows) {
    std::vector<uint16_t> panel(static_cast<size_t>(n) * n, 0xDEAD);
    std::vector<uint16_t> strip(static_cast<size_t>(stripRows) * n);
    for (int16_t y0 = 0; y0 < n; y0 += stripRows) {
        const int16_t rows = static_cast<int16_t>(n - y0 < stripRows ? n - y0 : stripRows);
        screen_rotation::fillRows(turns, n, logical.data(), y0, rows, strip.data());
        for (size_t i = 0; i < static_cast<size_t>(rows) * n; i++)
            panel[static_cast<size_t>(y0) * n + i] = strip[i];
    }
    return panel;
}

// Two frames that together give every pixel its own number (one 16-bit pixel cannot hold 217,156 values).
std::vector<uint16_t> lowHalf(int16_t n) {
    std::vector<uint16_t> f(static_cast<size_t>(n) * n);
    for (size_t i = 0; i < f.size(); i++)
        f[i] = static_cast<uint16_t>(i & 0xFFFF);
    return f;
}
std::vector<uint16_t> highHalf(int16_t n) {
    std::vector<uint16_t> f(static_cast<size_t>(n) * n);
    for (size_t i = 0; i < f.size(); i++)
        f[i] = static_cast<uint16_t>(i >> 16);
    return f;
}

} // namespace

void test_normalize() {
    TEST_ASSERT_EQUAL_UINT8(0, screen_rotation::normalize(0));
    TEST_ASSERT_EQUAL_UINT8(1, screen_rotation::normalize(1));
    TEST_ASSERT_EQUAL_UINT8(3, screen_rotation::normalize(3));
    TEST_ASSERT_EQUAL_UINT8(0, screen_rotation::normalize(4));
    TEST_ASSERT_EQUAL_UINT8(1, screen_rotation::normalize(5));
    TEST_ASSERT_EQUAL_UINT8(3, screen_rotation::normalize(-1));
    TEST_ASSERT_EQUAL_UINT8(2, screen_rotation::normalize(-6));
}

// The USB-C port of the Waveshare 1.75" is at 9 o'clock as built: with stock GaggiMate the picture is upright with
// the plug on the left (the owner's video of Nov 24 2026). These are the names of the web UI options.
void test_usb_port_position_per_setting() {
    const Pt usb{0, static_cast<int16_t>(N / 2)}; // left edge, half way down
    Pt p = seenAt(0, N, usb);
    TEST_ASSERT_EQUAL_INT16(0, p.x); // as built: left
    p = seenAt(1, N, usb);
    TEST_ASSERT_EQUAL_INT16(0, p.y); // 1: top
    TEST_ASSERT_INT16_WITHIN(1, N / 2, p.x);
    p = seenAt(2, N, usb);
    TEST_ASSERT_EQUAL_INT16(N - 1, p.x); // 2: right
    p = seenAt(3, N, usb);
    TEST_ASSERT_EQUAL_INT16(N - 1, p.y); // 3: bottom
    TEST_ASSERT_INT16_WITHIN(1, N / 2, p.x);
}

void test_turn_0_sends_the_frame_as_it_is() {
    const auto lo = lowHalf(N);
    const auto panel = panelFrame(0, N, lo, 16);
    TEST_ASSERT_EQUAL_UINT16_ARRAY(lo.data(), panel.data(), lo.size());
}

// For every setting and every pixel: the viewer sees the upright frame.
void test_viewer_sees_the_upright_frame() {
    const auto lo = lowHalf(N);
    const auto hi = highHalf(N);
    for (uint8_t turns = 0; turns < 4; turns++) {
        const auto panelLo = panelFrame(turns, N, lo, 16);
        const auto panelHi = panelFrame(turns, N, hi, 16);
        std::vector<uint8_t> used(lo.size(), 0);
        size_t wrong = 0;
        for (int16_t py = 0; py < N; py++) {
            for (int16_t px = 0; px < N; px++) {
                const size_t at = static_cast<size_t>(py) * N + px;
                const size_t logicalIndex = (static_cast<size_t>(panelHi[at]) << 16) | panelLo[at];
                const Pt seen = seenAt(turns, N, Pt{px, py});
                if (logicalIndex != static_cast<size_t>(seen.y) * N + seen.x)
                    wrong++;
                if (logicalIndex < used.size())
                    used[logicalIndex]++;
            }
        }
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, wrong, "a panel pixel does not show the pixel the viewer should see there");
        size_t notOnce = 0;
        for (uint8_t u : used)
            if (u != 1)
                notOnce++;
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, notOnce, "a pixel of the frame is shown twice or not at all");
    }
}

// A small frame written out, so the direction can be read off.
void test_small_frame_written_out() {
    const std::vector<uint16_t> logical{1, 2, 3, 4, 5, 6, 7, 8, 9};

    // Option 3, USB port at the bottom: the board is turned 90 degrees counter-clockwise (the port goes from the
    // left to the bottom), so the panel gets the frame turned 90 degrees clockwise.
    // upright frame      what the panel must get
    //   1 2 3              7 4 1
    //   4 5 6              8 5 2
    //   7 8 9              9 6 3
    const uint16_t usbAtTheBottom[] = {7, 4, 1, 8, 5, 2, 9, 6, 3};
    TEST_ASSERT_EQUAL_UINT16_ARRAY(usbAtTheBottom, panelFrame(3, 3, logical, 2).data(), 9);

    // Option 2, USB port on the right: upside down.
    const uint16_t usbOnTheRight[] = {9, 8, 7, 6, 5, 4, 3, 2, 1};
    TEST_ASSERT_EQUAL_UINT16_ARRAY(usbOnTheRight, panelFrame(2, 3, logical, 2).data(), 9);

    // Option 1, USB port on top: board turned 90 degrees clockwise, panel gets the frame turned counter-clockwise.
    const uint16_t usbOnTop[] = {3, 6, 9, 2, 5, 8, 1, 4, 7};
    TEST_ASSERT_EQUAL_UINT16_ARRAY(usbOnTop, panelFrame(1, 3, logical, 2).data(), 9);
}

// The frame does not depend on how it is cut into strips (the driver uses 16 rows, or fewer if RAM is short).
void test_strip_height_does_not_change_the_frame() {
    const auto lo = lowHalf(N);
    for (uint8_t turns = 1; turns < 4; turns++) {
        const auto whole = panelFrame(turns, N, lo, N);
        for (int16_t stripRows : {16, 8, 4, 2}) {
            const auto cut = panelFrame(turns, N, lo, stripRows);
            TEST_ASSERT_EQUAL_UINT16_ARRAY(whole.data(), cut.data(), whole.size());
        }
    }
}

// A finger on a point of the upright frame lands on the panel point that shows it; the driver has to give LVGL the
// upright point back.
void test_touch_comes_back_as_the_point_under_the_finger() {
    for (uint8_t turns = 0; turns < 4; turns++) {
        size_t wrong = 0;
        for (int16_t py = 0; py < N; py += 3) {
            for (int16_t px = 0; px < N; px += 3) {
                const Pt finger = seenAt(turns, N, Pt{px, py}); // the upright point the viewer touches
                int16_t x = px;
                int16_t y = py;
                screen_rotation::touchToLogical(turns, N, x, y);
                if (x != finger.x || y != finger.y)
                    wrong++;
            }
        }
        TEST_ASSERT_EQUAL_UINT32(0, wrong);
    }
}

// The touch chip can report the edge value 466 (mirrored 0) or less than 0; the point has to stay on the screen.
void test_touch_outside_the_panel_is_clamped() {
    for (uint8_t turns = 0; turns < 4; turns++) {
        for (const Pt raw : {Pt{-3, 10}, Pt{466, 466}, Pt{500, -1}, Pt{0, 470}}) {
            int16_t x = raw.x;
            int16_t y = raw.y;
            screen_rotation::touchToLogical(turns, N, x, y);
            TEST_ASSERT_TRUE(x >= 0 && x < N);
            TEST_ASSERT_TRUE(y >= 0 && y < N);
        }
    }
}

// Four quarter turns are no turn: turning a frame four times by the 90 degree setting gives the frame back.
void test_four_quarter_turns_give_the_frame_back() {
    auto frame = lowHalf(N);
    const auto start = frame;
    for (int i = 0; i < 4; i++)
        frame = panelFrame(1, N, frame, 16);
    TEST_ASSERT_EQUAL_UINT16_ARRAY(start.data(), frame.data(), start.size());

    // and 90 followed by 270 too
    frame = panelFrame(3, N, panelFrame(1, N, start, 16), 16);
    TEST_ASSERT_EQUAL_UINT16_ARRAY(start.data(), frame.data(), start.size());
}

void setUp() {}
void tearDown() {}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_normalize);
    RUN_TEST(test_usb_port_position_per_setting);
    RUN_TEST(test_turn_0_sends_the_frame_as_it_is);
    RUN_TEST(test_viewer_sees_the_upright_frame);
    RUN_TEST(test_small_frame_written_out);
    RUN_TEST(test_strip_height_does_not_change_the_frame);
    RUN_TEST(test_touch_comes_back_as_the_point_under_the_finger);
    RUN_TEST(test_touch_outside_the_panel_is_clamped);
    RUN_TEST(test_four_quarter_turns_give_the_frame_back);
    return UNITY_END();
}
