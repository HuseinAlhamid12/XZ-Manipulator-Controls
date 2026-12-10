#include "test_util.h"

#include "xz_watchdog.h"

static xz_wdg_t make_wdg(uint32_t now_ms)
{
    xz_wdg_t w;
    XZ_CHECK_EQ(xz_wdg_init(&w, XZ_WDG_ALL_MASK, 100U, now_ms), XZ_OK);
    return w;
}

static void test_init_validation(void)
{
    xz_wdg_t w;
    XZ_CHECK_EQ(xz_wdg_init(NULL, XZ_WDG_ALL_MASK, 100U, 0U), XZ_ERR_NULL);
    XZ_CHECK_EQ(xz_wdg_init(&w, 0U, 100U, 0U), XZ_ERR_RANGE);
    XZ_CHECK_EQ(xz_wdg_init(&w, XZ_WDG_ALL_MASK | (UINT32_C(1) << 4U), 100U, 0U), XZ_ERR_RANGE);
    XZ_CHECK_EQ(xz_wdg_init(&w, XZ_WDG_ALL_MASK, 0U, 0U), XZ_ERR_RANGE);
    XZ_CHECK_EQ(xz_wdg_init(&w, XZ_WDG_ALL_MASK, 0x80000000U, 0U), XZ_ERR_RANGE);
    XZ_CHECK_EQ(xz_wdg_init(&w, XZ_WDG_ALL_MASK, 100U, 0U), XZ_OK);
    XZ_CHECK(!xz_wdg_starved(&w));
    XZ_CHECK(xz_wdg_starved(NULL));
    XZ_CHECK(!xz_wdg_should_kick(NULL, 0U));
}

static void test_kicks_only_when_all_four_bits_report(void)
{
    static const uint32_t bits[] = {XZ_WDG_BIT_SEQ, XZ_WDG_BIT_ENCODER, XZ_WDG_BIT_PLC,
                                    XZ_WDG_BIT_COMMS};
    /* Leave each subsystem out in turn: never a kick while one is silent. */
    for (size_t skip = 0U; skip < 4U; ++skip) {
        xz_wdg_t w = make_wdg(0U);
        for (size_t i = 0U; i < 4U; ++i) {
            if (i != skip) {
                xz_wdg_report(&w, bits[i]);
            }
        }
        XZ_CHECK(!xz_wdg_should_kick(&w, 10U));
        XZ_CHECK(!xz_wdg_starved(&w)); /* still inside the deadline */
        xz_wdg_report(&w, bits[skip]);
        XZ_CHECK(xz_wdg_should_kick(&w, 20U));
        XZ_CHECK_EQ(w.kicks, 1U);
    }
}

static void test_reports_accumulate_across_calls_and_ignore_unknown_bits(void)
{
    xz_wdg_t w = make_wdg(0U);
    xz_wdg_report(&w, XZ_WDG_BIT_SEQ);
    xz_wdg_report(&w, XZ_WDG_BIT_ENCODER | XZ_WDG_BIT_PLC);
    xz_wdg_report(&w, UINT32_C(0xFFFFFFF0)); /* unknown bits only */
    XZ_CHECK(!xz_wdg_should_kick(&w, 5U));
    xz_wdg_report(&w, XZ_WDG_BIT_COMMS);
    XZ_CHECK(xz_wdg_should_kick(&w, 6U));
    xz_wdg_report(NULL, XZ_WDG_ALL_MASK);
}

static void test_each_kick_requires_fresh_reports(void)
{
    xz_wdg_t w = make_wdg(0U);
    xz_wdg_report(&w, XZ_WDG_ALL_MASK);
    XZ_CHECK(xz_wdg_should_kick(&w, 10U));
    /* A stale report from the previous cycle must not authorize another kick. */
    XZ_CHECK(!xz_wdg_should_kick(&w, 11U));
    xz_wdg_report(&w, XZ_WDG_ALL_MASK);
    XZ_CHECK(xz_wdg_should_kick(&w, 12U));
    XZ_CHECK_EQ(w.kicks, 2U);
}

static void test_missed_deadline_stops_kicking_forever(void)
{
    xz_wdg_t w = make_wdg(0U);
    xz_wdg_report(&w, XZ_WDG_ALL_MASK);
    XZ_CHECK(xz_wdg_should_kick(&w, 99U)); /* one tick before the deadline: ok */

    /* Next cycle starts at 99; COMMS never reports. */
    xz_wdg_report(&w, XZ_WDG_BIT_SEQ | XZ_WDG_BIT_ENCODER | XZ_WDG_BIT_PLC);
    XZ_CHECK(!xz_wdg_should_kick(&w, 150U));
    XZ_CHECK(!xz_wdg_starved(&w));
    XZ_CHECK(!xz_wdg_should_kick(&w, 99U + 100U)); /* deadline reached with a bit missing */
    XZ_CHECK(xz_wdg_starved(&w));

    /* Even a perfect report cannot revive it: only a reset can. */
    xz_wdg_report(&w, XZ_WDG_ALL_MASK);
    XZ_CHECK(!xz_wdg_should_kick(&w, 400U));
    XZ_CHECK(!xz_wdg_should_kick(&w, 401U));
    XZ_CHECK(xz_wdg_starved(&w));
    XZ_CHECK_EQ(w.kicks, 1U);
}

static void test_complete_report_at_deadline_is_too_late(void)
{
    xz_wdg_t w = make_wdg(0U);
    xz_wdg_report(&w, XZ_WDG_ALL_MASK);
    XZ_CHECK(!xz_wdg_should_kick(&w, 100U)); /* deadline already reached */
    XZ_CHECK(xz_wdg_starved(&w));
}

static void test_wrap_safe_deadline(void)
{
    const uint32_t start = UINT32_MAX - 10U;
    xz_wdg_t w = make_wdg(start);
    xz_wdg_report(&w, XZ_WDG_ALL_MASK);
    XZ_CHECK(xz_wdg_should_kick(&w, 50U)); /* 61 ms elapsed across the wrap */
    xz_wdg_report(&w, XZ_WDG_ALL_MASK);
    XZ_CHECK(xz_wdg_should_kick(&w, 100U));
}

static void test_subset_required_mask(void)
{
    xz_wdg_t w;
    XZ_CHECK_EQ(xz_wdg_init(&w, XZ_WDG_BIT_SEQ | XZ_WDG_BIT_COMMS, 100U, 0U), XZ_OK);
    xz_wdg_report(&w, XZ_WDG_BIT_SEQ | XZ_WDG_BIT_ENCODER | XZ_WDG_BIT_PLC);
    XZ_CHECK(!xz_wdg_should_kick(&w, 10U));
    xz_wdg_report(&w, XZ_WDG_BIT_COMMS);
    XZ_CHECK(xz_wdg_should_kick(&w, 20U));
}

int main(void)
{
    XZ_RUN(test_init_validation);
    XZ_RUN(test_kicks_only_when_all_four_bits_report);
    XZ_RUN(test_reports_accumulate_across_calls_and_ignore_unknown_bits);
    XZ_RUN(test_each_kick_requires_fresh_reports);
    XZ_RUN(test_missed_deadline_stops_kicking_forever);
    XZ_RUN(test_complete_report_at_deadline_is_too_late);
    XZ_RUN(test_wrap_safe_deadline);
    XZ_RUN(test_subset_required_mask);
    return xz_test_finish("xz_watchdog");
}
